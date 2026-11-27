/**
  ******************************************************************************
  * @file    chassis.h
  * @brief   四轮麦轮底盘：遥控输入 → 逆运动学 → 四个电调目标转速
  *
  * 坐标约定：
  *     vx     > 0  向前
  *     vy     > 0  向左
  *     omega  > 0  逆时针（从车顶看，车头向左转）
  *
  * 摇杆映射（可在 chassis.c 里改符号）：
  *     左摇杆上下  → 前进/后退
  *     左摇杆左右  → 左右平移
  *     右摇杆左右  → 原地自转
  *     S1 上拨     → 使能，中/下 = 停
  ******************************************************************************
  */

#ifndef __CHASSIS_H
#define __CHASSIS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 调试用：当前输入和四个轮子的归一化输出 */
extern volatile float g_chassis_vx;
extern volatile float g_chassis_vy;
extern volatile float g_chassis_omega;
extern volatile float g_chassis_wheel[4];   /* FL, FR, RL, RR，-1 ~ +1 */

/** 上电初始化一次（在 Motors_Init / RC_Init 之后） */
void Chassis_Init(void);

/** 每 1ms 调用一次：读遥控 → 算逆运动学 → 写 g_motor[i].target_rpm */
void Chassis_Update(void);

/** 直接给速度（归一化 -1~1），调试或以后做上位机控制时用 */
void Chassis_SetVelocity(float vx, float vy, float omega);

/** 四个轮子目标清零 */
void Chassis_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_H */
