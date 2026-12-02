/**
 * @file mecanum.h
 * @brief 麦克纳姆轮底盘正运动学解算 (CHASSIS_MECANUM)
 *        供 chassis.c 按条件编译包含使用
 */
#ifndef CHASSIS_MECANUM_H
#define CHASSIS_MECANUM_H

#include "chassis.h"

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)

static inline void ChassisKinematicsInit(void)
{
}

/**
 * @brief 麦克纳姆轮底盘正运动学解算
 */
static inline void ChassisKinematicsCalc(float vx, float vy, float wz, Chassis_Wheel_Speed_s *out)
{
    out->lf = -vx - vy - wz * LF_CENTER;
    out->rf = -vx + vy - wz * RF_CENTER;
    out->lb =  vx - vy - wz * LB_CENTER;
    out->rb =  vx + vy - wz * RB_CENTER;
}

#endif // CHASSIS_MECANUM_H
