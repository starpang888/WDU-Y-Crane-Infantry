#ifndef CHASSIS_H
#define CHASSIS_H

#include "robot_def.h"
#include "general_def.h"

/* 根据 robot_def.h 中的机械参数自动计算的通用底盘几何常量 */
#define HALF_WHEEL_BASE  (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)    // 半轮距
#define PERIMETER_WHEEL  (RADIUS_WHEEL * 2 * PI) // 轮子周长
#define SQRT2_DIV_2      0.70710678f             // cos(45°) = sin(45°) = √2 / 2

/**
 * @brief 四轮底盘正运动学解算输出速度结构体
 */
typedef struct
{
    float lf; // 左前轮 (十字全向轮时为前轮)
    float rf; // 右前轮 (十字全向轮时为右轮)
    float lb; // 左后轮 (十字全向轮时为左轮)
    float rb; // 右后轮 (十字全向轮时为后轮)
} Chassis_Wheel_Speed_s;

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 *
 */
void ChassisInit();

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 *
 */
void ChassisTask();

#endif // CHASSIS_H
