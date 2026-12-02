#include "led.h"

static PWMInstance *led_r = NULL;
static PWMInstance *led_g = NULL;
static PWMInstance *led_b = NULL;

static float clamp01(float val)
{
    if (val < 0.0f)
        return 0.0f;
    if (val > 1.0f)
        return 1.0f;
    return val;
}

void LEDInit(void)
{
    if (led_r != NULL && led_g != NULL && led_b != NULL)
        return;

    PWM_Init_Config_s led_config = {
        .htim = &htim5,
        .period = 0.001f, // 1kHz PWM
        .dutyratio = 0.0f,
    };

    led_config.channel = TIM_CHANNEL_3; // PH12 -> LED_R
    led_r = PWMRegister(&led_config);

    led_config.channel = TIM_CHANNEL_2; // PH11 -> LED_G
    led_g = PWMRegister(&led_config);

    led_config.channel = TIM_CHANNEL_1; // PH10 -> LED_B
    led_b = PWMRegister(&led_config);
}

void LEDSetColor(float r, float g, float b)
{
    if (led_r)
        PWMSetDutyRatio(led_r, clamp01(r));
    if (led_g)
        PWMSetDutyRatio(led_g, clamp01(g));
    if (led_b)
        PWMSetDutyRatio(led_b, clamp01(b));
}

void LEDOff(void)
{
    LEDSetColor(0.0f, 0.0f, 0.0f);
}
