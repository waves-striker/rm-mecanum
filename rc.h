/**
  ******************************************************************************
  * @file    rc.h
  * @brief   DR16 遥控接收（DBUS，UART5 + 接收中断 + 空闲中断）
  *
  * 硬件：达妙 MC02 的 SBUS 接口（板载反相）→ PD2 = UART5_RX
  *
  * 用法：
  *     RC_Init();                       // 初始化一次
  *     RC_Poll();                       // 主循环里调用，检测离线
  *     RC_GetChannel(RC_CH_LEFT_V);     // -1 ~ +1
  *     RC_GetSwitch(RC_SW_LEFT);        // 1 上 / 2 下 / 3 中
  *
  * 调试：Watch 里展开 g_rc_ch / g_rc_sw / g_rc_online 看原始值
  ******************************************************************************
  */

#ifndef __RC_H
#define __RC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define RC_CH_NUM   5u

/* 通道编号（和学长的枚举一致） */
typedef enum
{
  RC_CH_RIGHT_H = 0,   /* 右摇杆水平 */
  RC_CH_RIGHT_V = 1,   /* 右摇杆竖直 */
  RC_CH_LEFT_H  = 2,   /* 左摇杆水平 */
  RC_CH_LEFT_V  = 3,   /* 左摇杆竖直 */
  RC_CH_WHEEL   = 4    /* 拨轮（DBUS 第 16/17 字节） */
} RC_Channel_t;

typedef enum
{
  RC_SW_LEFT  = 0,
  RC_SW_RIGHT = 1
} RC_Switch_t;

typedef enum
{
  RC_SW_UP   = 1,
  RC_SW_DOWN = 2,
  RC_SW_MID  = 3
} RC_SwitchState_t;

/* ---- 调试用：原始值，Watch 里直接看 ---- */
extern volatile uint16_t g_rc_ch[RC_CH_NUM];   /* 364~1684，中位 1024 */
extern volatile uint8_t  g_rc_sw[2];           /* 1 上 / 2 下 / 3 中 */
extern volatile uint8_t  g_rc_online;          /* 1 = 在线 */
extern volatile uint32_t g_rc_frames;          /* 收到的总帧数 */

/** 初始化 UART5 + 中断（在 main 里调用一次） */
void RC_Init(void);

/** 主循环里调用：超过 50ms 没收到帧就判定离线，通道回中 */
void RC_Poll(void);

/** 1 = 在线（正常收帧） */
uint8_t RC_IsOnline(void);

/** 摇杆百分比：-1.0 ~ +1.0，带 ±10 死区 */
float RC_GetChannel(RC_Channel_t ch);

/** 原始值：364 ~ 1684，中位 1024 */
uint16_t RC_GetRaw(RC_Channel_t ch);

/** 拨码开关：1 上 / 2 下 / 3 中 */
uint8_t RC_GetSwitch(RC_Switch_t sw);

/** 收到的总帧数（调试用） */
uint32_t RC_GetFrameCount(void);

#ifdef __cplusplus
}
#endif

#endif /* __RC_H */
