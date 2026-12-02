#ifndef LED_H
#define LED_H

#include "bsp_pwm.h"

/**
 * @brief 初始化板载 RGB LED (TIM5 CH1=B, CH2=G, CH3=R)
 */
void LEDInit(void);

/**
 * @brief 设置 RGB LED 颜色亮度
 *
 * @param r 红色占空比 [0.0f, 1.0f]
 * @param g 绿色占空比 [0.0f, 1.0f]
 * @param b 蓝色占空比 [0.0f, 1.0f]
 */
void LEDSetColor(float r, float g, float b);

/**
 * @brief 关闭 RGB LED
 */
void LEDOff(void);

#endif // !LED_H
