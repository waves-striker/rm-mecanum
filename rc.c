/**
  ******************************************************************************
  * @file    rc.c
  * @brief   DR16 遥控接收实现（DBUS，UART5 + 接收中断 + 空闲中断）
  *
  * 数据格式：18 字节一帧，14ms 一帧，100kbps，8 数据位，偶校验，1 停止位
  * 硬件：MC02 的 SBUS 接口（板载三极管反相）→ PD2 = UART5_RX
  ******************************************************************************
  */

#include "rc.h"
#include "main.h"

/* ============================================================================
 *  参数
 * ========================================================================== */

#define RC_FRAME_LEN      18u        /* DBUS 一帧 18 字节 */
#define RC_VALUE_MID      1024u      /* 摇杆中位 */
#define RC_VALUE_MIN_OK   300u       /* 合法范围（原始 364~1684，留点余量） */
#define RC_VALUE_MAX_OK   1700u
#define RC_DEADZONE       10         /* 中位死区，原始值 */
#define RC_SCALE          660.0f     /* 1024 ± 660 → -1 ~ +1 */
#define RC_OFFLINE_MS     50u        /* 50ms 没帧就判定离线 */

/* ============================================================================
 *  状态
 * ========================================================================== */

volatile uint16_t g_rc_ch[RC_CH_NUM];
volatile uint8_t  g_rc_sw[2];
volatile uint8_t  g_rc_online;
volatile uint32_t g_rc_frames;

static UART_HandleTypeDef s_uart5;

static uint8_t  s_buf[RC_FRAME_LEN];
static uint8_t  s_idx;
static volatile uint32_t s_last_tick;

/* ============================================================================
 *  内部函数
 * ========================================================================== */

static void RC_Parse(const uint8_t *d);

/* ============================================================================
 *  初始化
 * ========================================================================== */

void RC_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t i;

  /* 1. 时钟：GPIOD + UART5 */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_UART5_CLK_ENABLE();

  /* 2. PD2 = UART5_RX（AF8）；接收方向不需要 TX 引脚 */
  gpio.Pin       = GPIO_PIN_2;
  gpio.Mode      = GPIO_MODE_AF_PP;
  gpio.Pull      = GPIO_NOPULL;
  gpio.Speed     = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF8_UART5;
  HAL_GPIO_Init(GPIOD, &gpio);

  /* 3. UART5：100k，8 数据位，偶校验，1 停止位，只收 */
  s_uart5.Instance            = UART5;
  s_uart5.Init.BaudRate       = 100000;
  s_uart5.Init.WordLength     = UART_WORDLENGTH_8B;
  s_uart5.Init.StopBits       = UART_STOPBITS_1;
  s_uart5.Init.Parity         = UART_PARITY_EVEN;
  s_uart5.Init.Mode           = UART_MODE_RX;
  s_uart5.Init.HwFlowCtl      = UART_HWCONTROL_NONE;
  s_uart5.Init.OverSampling   = UART_OVERSAMPLING_16;
  s_uart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  s_uart5.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  s_uart5.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&s_uart5) != HAL_OK)
  {
    Error_Handler();
  }

  /* 4. 清状态 */
  s_idx       = 0u;
  g_rc_online = 0u;
  g_rc_frames = 0u;
  s_last_tick = HAL_GetTick();

  for (i = 0u; i < RC_CH_NUM; i++)
  {
    g_rc_ch[i] = RC_VALUE_MID;
  }
  g_rc_sw[0] = RC_SW_MID;
  g_rc_sw[1] = RC_SW_MID;

  /* 5. 清掉可能挂起的错误/空闲标志，再开中断 */
  UART5->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF |
               USART_ICR_ORECF | USART_ICR_IDLECF;
  (void)UART5->RDR;

  __HAL_UART_ENABLE_IT(&s_uart5, UART_IT_RXNE);
  __HAL_UART_ENABLE_IT(&s_uart5, UART_IT_IDLE);

  HAL_NVIC_SetPriority(UART5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(UART5_IRQn);
}

/* ============================================================================
 *  解析一帧（只在 ISR 里调用）
 * ========================================================================== */

static void RC_Parse(const uint8_t *d)
{
  uint16_t ch[RC_CH_NUM];
  uint8_t  i;

  /* 11 位通道，按位拼接 */
  ch[0] = (uint16_t)((d[0] | (d[1] << 8)) & 0x07FFu);                          /* 右水平 */
  ch[1] = (uint16_t)(((d[1] >> 3) | (d[2] << 5)) & 0x07FFu);                   /* 右竖直 */
  ch[2] = (uint16_t)(((d[2] >> 6) | (d[3] << 2) | (d[4] << 10)) & 0x07FFu);    /* 左水平 */
  ch[3] = (uint16_t)(((d[4] >> 1) | (d[5] << 7)) & 0x07FFu);                   /* 左竖直 */
  ch[4] = (uint16_t)((d[16] | (d[17] << 8)) & 0x07FFu);                        /* 拨轮（扩展位） */

  /* 通道值不在合法范围 → 认为帧错位，丢弃 */
  for (i = 0u; i < 4u; i++)
  {
    if ((ch[i] < RC_VALUE_MIN_OK) || (ch[i] > RC_VALUE_MAX_OK))
    {
      return;
    }
  }

  for (i = 0u; i < RC_CH_NUM; i++)
  {
    g_rc_ch[i] = ch[i];
  }

  /* 拨码开关：1 上 / 2 下 / 3 中 */
  g_rc_sw[0] = (uint8_t)(((d[5] >> 4) & 0x0Cu) >> 2);
  g_rc_sw[1] = (uint8_t)((d[5] >> 4) & 0x03u);

  s_last_tick = HAL_GetTick();
  g_rc_frames++;
  g_rc_online = 1u;
}

/* ============================================================================
 *  UART5 中断：逐字节收 + 空闲中断断帧
 * ========================================================================== */

void UART5_IRQHandler(void)
{
  uint32_t isr = UART5->ISR;

  /* 溢出：清标志，丢这一帧 */
  if ((isr & USART_ISR_ORE) != 0u)
  {
    UART5->ICR = USART_ICR_ORECF;
    s_idx = 0u;
  }

  /* 收到一个字节 */
  if ((isr & USART_ISR_RXNE_RXFNE) != 0u)
  {
    uint8_t b = (uint8_t)(UART5->RDR & 0xFFu);

    if (s_idx < RC_FRAME_LEN)
    {
      s_buf[s_idx++] = b;
    }
    else
    {
      s_idx = 0u;   /* 超长，说明错位了，重新开始 */
    }
  }

  /* 空闲：一帧结束（帧与帧之间有 14ms 间隔） */
  if ((isr & USART_ISR_IDLE) != 0u)
  {
    UART5->ICR = USART_ICR_IDLECF;

    if (s_idx == RC_FRAME_LEN)
    {
      RC_Parse(s_buf);
    }
    s_idx = 0u;
  }
}

/* ============================================================================
 *  对外接口
 * ========================================================================== */

void RC_Poll(void)
{
  uint8_t i;

  if ((g_rc_online != 0u) && ((HAL_GetTick() - s_last_tick) > RC_OFFLINE_MS))
  {
    g_rc_online = 0u;

    for (i = 0u; i < RC_CH_NUM; i++)
    {
      g_rc_ch[i] = RC_VALUE_MID;
    }
    g_rc_sw[0] = RC_SW_MID;
    g_rc_sw[1] = RC_SW_MID;
  }
}

uint8_t RC_IsOnline(void)
{
  return g_rc_online;
}

float RC_GetChannel(RC_Channel_t ch)
{
  int32_t v;

  if ((uint32_t)ch >= RC_CH_NUM)
  {
    return 0.0f;
  }

  v = (int32_t)g_rc_ch[ch] - (int32_t)RC_VALUE_MID;

  if ((v > -RC_DEADZONE) && (v < RC_DEADZONE))
  {
    return 0.0f;
  }

  return (float)v / RC_SCALE;
}

uint16_t RC_GetRaw(RC_Channel_t ch)
{
  if ((uint32_t)ch >= RC_CH_NUM)
  {
    return RC_VALUE_MID;
  }
  return g_rc_ch[ch];
}

uint8_t RC_GetSwitch(RC_Switch_t sw)
{
  if ((uint32_t)sw >= 2u)
  {
    return RC_SW_MID;
  }
  return g_rc_sw[sw];
}

uint32_t RC_GetFrameCount(void)
{
  return g_rc_frames;
}
