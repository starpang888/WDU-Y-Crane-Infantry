#include "daemon.h"
#include "bsp_dwt.h" // 后续通过定时器来计时?
#include "stdlib.h"
#include "memory.h"
#include "buzzer.h"
#include "led.h"

// 用于保存所有的daemon instance
static DaemonInstance *daemon_instances[DAEMON_MX_CNT] = {NULL};
static uint8_t idx; // 用于记录当前的daemon instance数量,配合回调使用

// 离线报警状态与外设句柄 (DaemonTask 运行在 100Hz / 10ms 周期)
static BuzzzerInstance *offline_buzzer = NULL;
static uint8_t offline_device_cnt = 0;

void DaemonAlarmInit(void)
{
    LEDInit();
    if (offline_buzzer == NULL)
    {
        Buzzer_config_s alarm_cfg = {
            .alarm_level = ALARM_LEVEL_MEDIUM,
            .octave = OCTAVE_6,   // 880Hz La
            .loudness = 0.2f,     // 适中音量
        };
        offline_buzzer = BuzzerRegister(&alarm_cfg);
    }
}

uint8_t DaemonGetOfflineCount(void)
{
    return offline_device_cnt;
}

DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config)
{
    if (idx >= DAEMON_MX_CNT)
        while (1)
            ;
    DaemonInstance *instance = (DaemonInstance *)malloc(sizeof(DaemonInstance));
    memset(instance, 0, sizeof(DaemonInstance));

    instance->owner_id = config->owner_id;
    instance->reload_count = config->reload_count == 0 ? 100 : config->reload_count; // 默认值为100
    instance->callback = config->callback;
    instance->temp_count = config->init_count == 0 ? instance->reload_count : config->init_count; // 未指定init_count时使用reload_count

    daemon_instances[idx++] = instance;
    return instance;
}

/* "喂狗"函数 */
void DaemonReload(DaemonInstance *instance)
{
    if (instance == NULL)
        return;
    instance->temp_count = instance->reload_count;
}

uint8_t DaemonIsOnline(DaemonInstance *instance)
{
    if (instance == NULL)
        return 0;
    return instance->temp_count > 0;
}

void DaemonTask()
{
    static uint16_t alarm_tick = 0;
    DaemonInstance *dins; // 提高可读性同时降低访存开销
    uint8_t offline_cnt = 0;

    for (size_t i = 0; i < idx; ++i)
    {
        dins = daemon_instances[i];
        if (dins->temp_count > 0) // 如果计数器还有值,说明上一次喂狗后还没有超时,则计数器减一
        {
            dins->temp_count--;
        }
        else
        {
            offline_cnt++;
            if (dins->callback) // 等于零说明超时了,调用回调函数(如果有的话)
            {
                dins->callback(dins->owner_id); // module内可以将owner_id强制类型转换成自身类型从而调用特定module的offline callback
            }
        }
    }

    offline_device_cnt = offline_cnt;

    // 蜂鸣器与 RGB LED 离线报警联动 (10ms 周期)
    if (offline_cnt > 0)
    {
        alarm_tick = (alarm_tick + 1) % 100; // 100 * 10ms = 1s 循环周期
        // 蜂鸣器: 每 1s 响 150ms (滴-停-滴)
        // if (offline_buzzer)
        //     AlarmSetStatus(offline_buzzer, (alarm_tick < 15) ? ALARM_ON : ALARM_OFF);
        // RGB LED: 红灯 2Hz 闪烁 (亮 250ms, 灭 250ms)
        if ((alarm_tick % 50) < 25)
            LEDSetColor(0.4f, 0.0f, 0.0f);
        else
            LEDOff();
    }
    else
    {
        alarm_tick = 0;
        if (offline_buzzer)
            AlarmSetStatus(offline_buzzer, ALARM_OFF);
        // 全部在线: 绿灯柔和常亮
        LEDSetColor(0.0f, 0.25f, 0.0f);
    }
}
// (需要id的原因是什么?) 下面是copilot的回答!
// 需要id的原因是因为有些module可能有多个实例,而我们需要知道具体是哪个实例offline
// 如果只有一个实例,则可以不用id,直接调用callback即可
// 比如: 有一个module叫做"电机",它有两个实例,分别是"电机1"和"电机2",那么我们调用电机的离线处理函数时就需要知道是哪个电机offline
