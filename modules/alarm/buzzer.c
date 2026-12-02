#include "bsp_pwm.h"
#include "buzzer.h"
#include "bsp_dwt.h"
#include "string.h"

static PWMInstance *buzzer;
// static uint8_t idx;
static BuzzzerInstance *buzzer_list[BUZZER_DEVICE_CNT] = {0};

// 非阻塞开机自检音序列 (BuzzerTask 运行周期为 10ms, duration_ticks 单位为 10ms)
typedef struct
{
    uint16_t freq;           // 频率(Hz), 0表示静音间隔
    uint16_t duration_ticks; // 持续时间 (ticks * 10ms)
    float loudness;          // 占空比/响度
} BuzzerNote_s;

static const BuzzerNote_s startup_melody[] = {
    {DoFreq,     10, 0.25f}, // Do  100ms
    {0,           2, 0.0f},  // 静音 20ms
    {MiFreq,     10, 0.25f}, // Mi  100ms
    {0,           2, 0.0f},  // 静音 20ms
    {SoFreq,     10, 0.25f}, // So  100ms
    {0,           2, 0.0f},  // 静音 20ms
    {DoHighFreq, 16, 0.30f}, // 高音Do 160ms
};
#define STARTUP_MELODY_LEN (sizeof(startup_melody) / sizeof(startup_melody[0]))

static uint8_t startup_playing = 0;
static uint8_t startup_note_idx = 0;
static uint16_t startup_note_tick = 0;

void BuzzerPlayStartupTone(void)
{
    startup_playing = 1;
    startup_note_idx = 0;
    startup_note_tick = 0;
}

/**
 * @brief 蜂鸣器初始化
 *
 */
void BuzzerInit()
{
    PWM_Init_Config_s buzzer_config = {
        .htim = &htim4,
        .channel = TIM_CHANNEL_3,
        .dutyratio = 0,
        .period = 0.001,
    };
    buzzer = PWMRegister(&buzzer_config);
}

BuzzzerInstance *BuzzerRegister(Buzzer_config_s *config)
{
    if (config->alarm_level >= BUZZER_DEVICE_CNT) // 超过最大实例数,考虑增加或查看是否有内存泄漏
        while (1)
            ;
    BuzzzerInstance *buzzer_temp = (BuzzzerInstance *)malloc(sizeof(BuzzzerInstance));
    memset(buzzer_temp, 0, sizeof(BuzzzerInstance));

    buzzer_temp->alarm_level = config->alarm_level;
    buzzer_temp->loudness = config->loudness;
    buzzer_temp->octave = config->octave;
    buzzer_temp->alarm_state = ALARM_OFF;

    buzzer_list[config->alarm_level] = buzzer_temp;
    return buzzer_temp;
}

void AlarmSetStatus(BuzzzerInstance *buzzer, AlarmState_e state)
{
    if (buzzer == NULL)
        return;
    buzzer->alarm_state = state;
}

void BuzzerTask()
{
    if (buzzer == NULL)
        return;

    // 优先非阻塞播放开机自检音, 播放完成后自动交还给常规警报
    if (startup_playing)
    {
        if (startup_note_idx < STARTUP_MELODY_LEN)
        {
            const BuzzerNote_s *note = &startup_melody[startup_note_idx];
            if (startup_note_tick == 0)
            {
                if (note->freq > 0)
                {
                    PWMSetPeriod(buzzer, 1.0f / (float)note->freq);
                    PWMSetDutyRatio(buzzer, note->loudness);
                }
                else
                {
                    PWMSetDutyRatio(buzzer, 0.0f);
                }
            }
            startup_note_tick++;
            if (startup_note_tick >= note->duration_ticks)
            {
                startup_note_tick = 0;
                startup_note_idx++;
            }
            return;
        }
        else
        {
            startup_playing = 0;
            PWMSetDutyRatio(buzzer, 0.0f);
        }
    }

    BuzzzerInstance *buzz;
    for (size_t i = 0; i < BUZZER_DEVICE_CNT; ++i)
    {
        buzz = buzzer_list[i];
        if (buzz == NULL || buzz->alarm_level > ALARM_LEVEL_LOW)
        {
            continue;
        }
        if (buzz->alarm_state == ALARM_ON)
        {
            // 先设置周期更新 ARR, 再设置占空比计算 CCR
            switch (buzz->octave)
            {
            case OCTAVE_1:
                PWMSetPeriod(buzzer, (float)1 / DoFreq);
                break;
            case OCTAVE_2:
                PWMSetPeriod(buzzer, (float)1 / ReFreq);
                break;
            case OCTAVE_3:
                PWMSetPeriod(buzzer, (float)1 / MiFreq);
                break;
            case OCTAVE_4:
                PWMSetPeriod(buzzer, (float)1 / FaFreq);
                break;
            case OCTAVE_5:
                PWMSetPeriod(buzzer, (float)1 / SoFreq);
                break;
            case OCTAVE_6:
                PWMSetPeriod(buzzer, (float)1 / LaFreq);
                break;
            case OCTAVE_7:
                PWMSetPeriod(buzzer, (float)1 / SiFreq);
                break;
            default:
                break;
            }
            PWMSetDutyRatio(buzzer, buzz->loudness);
            return; // 响应最高优先级警报后直接返回
        }
    }
    // 没有任何警报处于 ALARM_ON 状态时关闭蜂鸣器
    PWMSetDutyRatio(buzzer, 0);
}
