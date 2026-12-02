/**
 * @file omni.h
 * @brief 四轮全向轮底盘运动学解算 (支持 CHASSIS_OMNI_X 和 CHASSIS_OMNI_CROSS)
 *        供 chassis.c 按条件编译包含使用
 */
#ifndef CHASSIS_OMNI_H
#define CHASSIS_OMNI_H

#include "chassis.h"
#include "arm_math.h"

#if defined(CHASSIS_OMNI_X)

static float lf_omni_r, rf_omni_r, lb_omni_r, rb_omni_r;

/**
 * @brief X型四轮全向轮几何参数预计算: R = sqrt(dx^2 + dy^2) * DEGREE_2_RAD
 */
static inline void ChassisKinematicsInit(void)
{
    float dx_l = HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X;
    float dx_r = HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X;
    float dy_f = HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y;
    float dy_b = HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y;

    arm_sqrt_f32(dx_l * dx_l + dy_f * dy_f, &lf_omni_r);
    arm_sqrt_f32(dx_r * dx_r + dy_f * dy_f, &rf_omni_r);
    arm_sqrt_f32(dx_l * dx_l + dy_b * dy_b, &lb_omni_r);
    arm_sqrt_f32(dx_r * dx_r + dy_b * dy_b, &rb_omni_r);

    lf_omni_r *= DEGREE_2_RAD;
    rf_omni_r *= DEGREE_2_RAD;
    lb_omni_r *= DEGREE_2_RAD;
    rb_omni_r *= DEGREE_2_RAD;
}

/**
 * @brief X型四轮全向轮(45°对角安装)正运动学解算
 */
static inline void ChassisKinematicsCalc(float vx, float vy, float wz, Chassis_Wheel_Speed_s *out)
{
    out->lf = (-vx - vy) * SQRT2_DIV_2 - wz * lf_omni_r;
    out->rf = (-vx + vy) * SQRT2_DIV_2 - wz * rf_omni_r;
    out->lb = ( vx - vy) * SQRT2_DIV_2 - wz * lb_omni_r;
    out->rb = ( vx + vy) * SQRT2_DIV_2 - wz * rb_omni_r;
}

#elif defined(CHASSIS_OMNI_CROSS)

#define CROSS_FRONT_R ((HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define CROSS_BACK_R  ((HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define CROSS_LEFT_R  ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X) * DEGREE_2_RAD)
#define CROSS_RIGHT_R ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X) * DEGREE_2_RAD)

static inline void ChassisKinematicsInit(void)
{
}

/**
 * @brief 十字型(+型)四轮全向轮(前后左右正交安装)正运动学解算
 *        电机映射: lf=前轮, rf=右轮, lb=左轮, rb=后轮
 */
static inline void ChassisKinematicsCalc(float vx, float vy, float wz, Chassis_Wheel_Speed_s *out)
{
    out->lf = -vx - wz * CROSS_FRONT_R; // 前轮(负责横移)
    out->rf =  vy - wz * CROSS_RIGHT_R; // 右轮(负责前后)
    out->lb = -vy - wz * CROSS_LEFT_R;  // 左轮(负责前后)
    out->rb =  vx - wz * CROSS_BACK_R;  // 后轮(负责横移)
}

#endif

#endif // CHASSIS_OMNI_H
