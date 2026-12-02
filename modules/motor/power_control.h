/**
 * @file power_control.h
 * @author neozng
 * @brief DJI电机功率控制头文件
 * @version 0.2
 * @date 2022-11-01
 *
 * @note  每颗电机可通过 controller_setting_init_config.speed_lpf_coef / current_lpf_coef
 *        独立配置低通滤波系数(0表示使用默认宏, 1表示关闭滤波)

 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */

#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"
#include "dji_motor.h"


DJIMotorInstance *PowerControlInit(Motor_Init_Config_s *config);

/**
 * @brief 电机功率控制,此时电机根据电机功率模型进行控制，不是直接的pid控制
 *
 * @param motor 电机实例指针
 * @param power 功率值
 */
void PowerControl(void);

/**
 * @brief 设置电机功率限制
 *
 * @param power_limit 功率限制值
 */
void SetPowerLimit(float power_limit);
#endif // !DJI_MOTOR_H
