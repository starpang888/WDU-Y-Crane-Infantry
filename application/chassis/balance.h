/**
 * @file balance.h
 * @brief 平衡步兵底盘预留头文件 (CHASSIS_BALANCE)
 *        后续扩展双轮/腿轮平衡底盘时, 在此实现状态空间/LQR控制接口
 */
#ifndef CHASSIS_BALANCE_H
#define CHASSIS_BALANCE_H

#include "chassis.h"

static inline void ChassisKinematicsInit(void)
{
    // TODO: 平衡底盘 LQR / 状态观测器初始化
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
    // TODO: 实现双轮平衡底盘力矩解算
}

#endif // CHASSIS_BALANCE_H
