/**
 * @file steering.h
 * @brief 舵轮底盘解算预留头文件 (CHASSIS_STEERING)
 *        后续扩展舵轮底盘时, 在此实现驱动轮速度与转向电机目标角度解算
 */
#ifndef CHASSIS_STEERING_H
#define CHASSIS_STEERING_H

#include "chassis.h"

typedef struct
{
    Chassis_Wheel_Speed_s drive_speed; // 四个驱动轮目标速度
    Chassis_Wheel_Speed_s steer_angle; // 四个转向轮目标角度
} Steering_Output_s;

static inline void ChassisKinematicsInit(void)
{
    // TODO: 舵轮几何参数初始化
}

static inline void ChassisKinematicsCalc(float vx, float vy, float wz, Chassis_Wheel_Speed_s *out)
{
    (void)vx;
    (void)vy;
    (void)wz;
    out->lf = 0.0f;
    out->rf = 0.0f;
    out->lb = 0.0f;
    out->rb = 0.0f;
    // TODO: 实现四舵轮速度矢量合成与舵向就近转位算法
}

#endif // CHASSIS_STEERING_H
