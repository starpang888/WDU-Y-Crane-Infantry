#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "math.h"
#include "daemon.h"
#include "bsp_log.h"

#define REMOTE_CONTROL_FRAME_SIZE 18u // DJI DR16 遥控器接收的buffer大小
#define SBUS_FRAME_SIZE 25u           // FS-i6X + iA6B SBUS 帧长
#define SBUS_HEADER 0x0Fu
#define SBUS_FOOTER 0x00u

// FS-i6X 通道映射开关: 1=将原始 -784~783 线性映射到 -660~660(兼容DT7), 0=保持原始值
#define FS_MAPPING_ENABLE 1
#define FS_SWITCH_DEADBAND 200 // 拨杆三段/两段判定阈值(减去1024后: 上≈-784, 中≈0, 下≈+783)

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static FS_RC_ctrl_t fs_rc_ctrl[2]; //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
static void RectifyRCjoystick()
{
    for (uint8_t i = 0; i < 5; ++i)
        if (abs(*(&rc_ctrl[TEMP].rc.rocker_l_ + i)) > 660)
            *(&rc_ctrl[TEMP].rc.rocker_l_ + i) = 0;
}

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
static void sbus_to_rc(const uint8_t *sbus_buf)
{
    // 摇杆,直接解算时减去偏置
    rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;                                 // 左侧拨轮
    RectifyRCjoystick();
    // 开关,0左1右
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< Switch right
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    *(uint16_t *)&rc_ctrl[TEMP].key[KEY_PRESS] = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
}

/**
 * @brief 将 FS-i6X 原始通道值(-784~783)线性映射到 -660~660, 便于平替 DT7
 */
static int16_t fs_map_to_660(int16_t val)
{
    int16_t mapped;
    if (val >= 0)
        mapped = (int16_t)floorf((660.0f / 783.0f) * (float)val + 0.5f);
    else
        mapped = (int16_t)floorf((660.0f / 784.0f) * (float)val + 0.5f);

    if (mapped > 660)
        mapped = 660;
    else if (mapped < -660)
        mapped = -660;
    return mapped;
}

/**
 * @brief 拨杆归一化: 上拨(<-200)=1, 居中[-200,200]=0, 下拨(>200)=-1
 *        两档拨杆只有上拨(1)和下拨(-1), 三档拨杆有上(1)/中(0)/下(-1)
 */
static int8_t fs_parse_switch(int16_t raw_val)
{
    if (raw_val < -FS_SWITCH_DEADBAND)
        return FS_RC_SW_UP;
    else if (raw_val > FS_SWITCH_DEADBAND)
        return FS_RC_SW_DOWN;
    else
        return FS_RC_SW_MID;
}

/**
 * @brief FS-i6X + iA6B SBUS 数据解析
 *        通道映射:
 *          CH1=右水平(rocker_r_), CH2=右竖直(rocker_r1),
 *          CH3=左竖直(rocker_l1), CH4=左水平(rocker_l_),
 *          CH5=SWC(三档), CH6=SWA(两档), CH7=SWB(两档), CH8=SWD(两档),
 *          CH9=VRA(左旋钮), CH10=VRB(右旋钮)
 *
 * @param sbus_buf 25字节 SBUS 接收buffer
 * @return uint8_t 1=有效在线帧(可喂狗), 0=非法帧或触发failsafe失控
 */
static uint8_t fs_to_rc(const uint8_t *sbus_buf)
{
    // 起始字节、结束字节校验
    if (sbus_buf[0] != SBUS_HEADER || sbus_buf[24] != SBUS_FOOTER)
        return 0;

    // 失控与丢帧标志位(遥控器断连/关机后 failsafe 置 1)
    uint8_t flag = sbus_buf[23];
    fs_rc_ctrl[TEMP].frame_lost = (flag >> 2) & 0x01;
    fs_rc_ctrl[TEMP].failsafe = (flag >> 3) & 0x01;

    if (fs_rc_ctrl[TEMP].failsafe)
    {
        memset(&fs_rc_ctrl[TEMP].rc, 0, sizeof(FS_RC_Rocker_s));
        memset(fs_rc_ctrl[TEMP].channel, 0, sizeof(fs_rc_ctrl[TEMP].channel));
        return 0; // 失控状态不喂狗, 交给 daemon 触发离线报警
    }

    // 10 通道 11-bit 解包(减去中位偏置 1024, 范围约 -784 ~ +783)
    int16_t *ch = fs_rc_ctrl[TEMP].channel;
    ch[0] = (int16_t)(((sbus_buf[1]       | (sbus_buf[2] << 8)) & 0x07FF) - 1024);                        // CH1
    ch[1] = (int16_t)((((sbus_buf[2] >> 3) | (sbus_buf[3] << 5)) & 0x07FF) - 1024);                       // CH2
    ch[2] = (int16_t)((((sbus_buf[3] >> 6) | (sbus_buf[4] << 2) | (sbus_buf[5] << 10)) & 0x07FF) - 1024); // CH3
    ch[3] = (int16_t)((((sbus_buf[5] >> 1) | (sbus_buf[6] << 7)) & 0x07FF) - 1024);                       // CH4
    ch[4] = (int16_t)((((sbus_buf[6] >> 4) | (sbus_buf[7] << 4)) & 0x07FF) - 1024);                       // CH5: SWC(三档)
    ch[5] = (int16_t)((((sbus_buf[7] >> 7) | (sbus_buf[8] << 1) | (sbus_buf[9] << 9)) & 0x07FF) - 1024);  // CH6: SWA(两档)
    ch[6] = (int16_t)((((sbus_buf[9] >> 2) | (sbus_buf[10] << 6)) & 0x07FF) - 1024);                      // CH7: SWB(两档)
    ch[7] = (int16_t)((((sbus_buf[10] >> 5) | (sbus_buf[11] << 3)) & 0x07FF) - 1024);                     // CH8: SWD(两档)
    ch[8] = (int16_t)(((sbus_buf[12]      | (sbus_buf[13] << 8)) & 0x07FF) - 1024);                       // CH9: VRA(左旋钮)
    ch[9] = (int16_t)((((sbus_buf[13] >> 3) | (sbus_buf[14] << 5)) & 0x07FF) - 1024);                     // CH10: VRB(右旋钮)

#if FS_MAPPING_ENABLE
    fs_rc_ctrl[TEMP].rc.rocker_r_ = fs_map_to_660(ch[0]);
    fs_rc_ctrl[TEMP].rc.rocker_r1 = fs_map_to_660(ch[1]);
    fs_rc_ctrl[TEMP].rc.rocker_l1 = fs_map_to_660(ch[2]);
    fs_rc_ctrl[TEMP].rc.rocker_l_ = fs_map_to_660(ch[3]);
    fs_rc_ctrl[TEMP].rc.vra       = fs_map_to_660(ch[8]);
    fs_rc_ctrl[TEMP].rc.vrb       = fs_map_to_660(ch[9]);
#else
    fs_rc_ctrl[TEMP].rc.rocker_r_ = ch[0];
    fs_rc_ctrl[TEMP].rc.rocker_r1 = ch[1];
    fs_rc_ctrl[TEMP].rc.rocker_l1 = ch[2];
    fs_rc_ctrl[TEMP].rc.rocker_l_ = ch[3];
    fs_rc_ctrl[TEMP].rc.vra       = ch[8];
    fs_rc_ctrl[TEMP].rc.vrb       = ch[9];
#endif

    // 拨杆: CH5=SWC(三档), CH6=SWA(两档), CH7=SWB(两档), CH8=SWD(两档)
    fs_rc_ctrl[TEMP].rc.swc = fs_parse_switch(ch[4]);
    fs_rc_ctrl[TEMP].rc.swa = fs_parse_switch(ch[5]);
    fs_rc_ctrl[TEMP].rc.swb = fs_parse_switch(ch[6]);
    fs_rc_ctrl[TEMP].rc.swd = fs_parse_switch(ch[7]);

    memcpy(&fs_rc_ctrl[LAST], &fs_rc_ctrl[TEMP], sizeof(FS_RC_ctrl_t));
    return 1;
}

/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    DaemonReload(rc_daemon_instance);         // 先喂狗
    sbus_to_rc(rc_usart_instance->recv_buff); // 进行协议解析
}

/**
 * @brief 对fs_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void FS_RemoteControlRxCallback()
{
    if (fs_to_rc(rc_usart_instance->recv_buff)) // 仅有效且未失控的帧才喂狗
        DaemonReload(rc_daemon_instance);
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    memset(rc_ctrl, 0, sizeof(rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

static void FS_RCLostCallback(void *id)
{
    memset(fs_rc_ctrl, 0, sizeof(fs_rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return rc_ctrl;
}

FS_RC_ctrl_t *FS_RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = FS_RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = SBUS_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = FS_RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return fs_rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    if (rc_init_flag)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}

uint8_t FS_RemoteControlIsOnline(){
    if (rc_init_flag)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}
