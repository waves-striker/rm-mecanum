/**
  ******************************************************************************
  * @file    chassis.c
  * @brief   四轮麦轮底盘实现
  *
  * 逆运动学（vx 前、vy 左、omega 逆时针）：
  *
  *     FL = vx - vy - omega
  *     FR = vx + vy + omega
  *     RL = vx + vy - omega
  *     RR = vx - vy + omega
  *
  * 四个轮子再按各自的方向系数缩放成 target_rpm。
  ******************************************************************************
  */

#include "chassis.h"
#include "motor.h"
#include "rc.h"

/* ============================================================================
 *  1. 轮子位置 → 电调 ID
 * ----------------------------------------------------------------------------
 *  按车上标签（车头朝照片左侧）：
  *
  *       车头
  *     ┌───────┐
  *     │ 3   2 │
  *     │       │
  *     │ 4   1 │
  *     └───────┘
  *       车尾
  *
  *  ID1 = 右后 RR
  *  ID2 = 右前 FR
  *  ID3 = 左前 FL
  *  ID4 = 左后 RL
  *
  *  如果车头方向理解反了，只改这四个宏。
 * ========================================================================== */

#define WHEEL_FL_ID   3u
#define WHEEL_FR_ID   2u
#define WHEEL_RL_ID   4u
#define WHEEL_RR_ID   1u

#define WHEEL_FL_IDX  (WHEEL_FL_ID - 1u)
#define WHEEL_FR_IDX  (WHEEL_FR_ID - 1u)
#define WHEEL_RL_IDX  (WHEEL_RL_ID - 1u)
#define WHEEL_RR_IDX  (WHEEL_RR_ID - 1u)

/* ============================================================================
 *  2. 实车标定参数
 * ========================================================================== */

/* 单个轮子的方向系数：某个轮子前进时转反了，就把对应项改成 -1。
 * 实车标定：右侧两个电机是反装的，所以 FR / RR 取 -1。 */
#define WHEEL_SIGN_FL   (+1.0f)
#define WHEEL_SIGN_FR   (-1.0f)
#define WHEEL_SIGN_RL   (+1.0f)
#define WHEEL_SIGN_RR   (-1.0f)

/* 最大转子转速（rpm）。先给 1000，跑顺了再往上加 */
#define CHASSIS_MAX_RPM       1000.0f

/* 自转比例：右摇杆打满时，轮子只用 60% 的最大速度 */
#define CHASSIS_OMEGA_SCALE   0.6f

/* 遥控符号：推杆方向反了改这里 */
#define RC_VX_SIGN   (+1.0f)   /* 左摇杆上下：上 = 前进 */
#define RC_VY_SIGN   (-1.0f)   /* 左摇杆左右：右 = 右平移（vy 正方向是左） */
#define RC_W_SIGN    (-1.0f)   /* 右摇杆左右：右 = 顺时针（omega 正方向是逆时针） */

/* ============================================================================
 *  3. 调试量
 * ========================================================================== */

volatile float g_chassis_vx;
volatile float g_chassis_vy;
volatile float g_chassis_omega;
volatile float g_chassis_wheel[4];   /* FL, FR, RL, RR */

/* ============================================================================
 *  4. 内部函数
 * ========================================================================== */

static float AbsF(float x)
{
  return (x < 0.0f) ? -x : x;
}

/* ============================================================================
 *  5. 接口
 * ========================================================================== */

void Chassis_Init(void)
{
  Chassis_Stop();
}

void Chassis_Update(void)
{
  float vx;
  float vy;
  float omega;

  /* 遥控离线，或者 S1 不是上拨 → 停 */
  if ((RC_IsOnline() == 0u) || (RC_GetSwitch(RC_SW_LEFT) != RC_SW_UP))
  {
    Chassis_Stop();
    return;
  }

  vx    = RC_GetChannel(RC_CH_LEFT_V)  * RC_VX_SIGN;
  vy    = RC_GetChannel(RC_CH_LEFT_H)  * RC_VY_SIGN;
  omega = RC_GetChannel(RC_CH_RIGHT_H) * RC_W_SIGN * CHASSIS_OMEGA_SCALE;

  Chassis_SetVelocity(vx, vy, omega);
}

void Chassis_SetVelocity(float vx, float vy, float omega)
{
  float fl;
  float fr;
  float rl;
  float rr;
  float maxv;
  float scale;

  g_chassis_vx    = vx;
  g_chassis_vy    = vy;
  g_chassis_omega = omega;

  /* ---------- 麦轮逆运动学 ---------- */
  fl = vx - vy - omega;
  fr = vx + vy + omega;
  rl = vx + vy - omega;
  rr = vx - vy + omega;

  /* ---------- 归一化：不让任何一个轮子超过 1 ---------- */
  maxv = AbsF(fl);
  if (AbsF(fr) > maxv) { maxv = AbsF(fr); }
  if (AbsF(rl) > maxv) { maxv = AbsF(rl); }
  if (AbsF(rr) > maxv) { maxv = AbsF(rr); }

  if (maxv > 1.0f)
  {
    scale = 1.0f / maxv;
    fl *= scale;
    fr *= scale;
    rl *= scale;
    rr *= scale;
  }

  g_chassis_wheel[0] = fl;
  g_chassis_wheel[1] = fr;
  g_chassis_wheel[2] = rl;
  g_chassis_wheel[3] = rr;

  /* ---------- 写到四个电机 ---------- */
  g_motor[WHEEL_FL_IDX].target_rpm = fl * CHASSIS_MAX_RPM * WHEEL_SIGN_FL;
  g_motor[WHEEL_FR_IDX].target_rpm = fr * CHASSIS_MAX_RPM * WHEEL_SIGN_FR;
  g_motor[WHEEL_RL_IDX].target_rpm = rl * CHASSIS_MAX_RPM * WHEEL_SIGN_RL;
  g_motor[WHEEL_RR_IDX].target_rpm = rr * CHASSIS_MAX_RPM * WHEEL_SIGN_RR;
}

void Chassis_Stop(void)
{
  uint8_t i;

  g_chassis_vx    = 0.0f;
  g_chassis_vy    = 0.0f;
  g_chassis_omega = 0.0f;

  for (i = 0u; i < 4u; i++)
  {
    g_chassis_wheel[i] = 0.0f;
    g_motor[i].target_rpm = 0.0f;
  }
}
