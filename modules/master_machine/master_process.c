/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "seasky_protocol.h"
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"

static Vision_Recv_s recv_data;
static Vision_Send_s send_data = {
    .enemy_color = COLOR_BLUE,
    .work_mode = VISION_MODE_AIM,
    .bullet_speed = SMALL_AMU_30,
};
static DaemonInstance *vision_daemon_instance;

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    send_data.enemy_color = enemy_color;
    send_data.work_mode = work_mode;
    send_data.bullet_speed = bullet_speed;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

uint8_t VisionIsOnline(void)
{
    return DaemonIsOnline(vision_daemon_instance);
}

/**
 * @brief 统一的视觉接收包解析与喂狗逻辑(UART 与 USB VCP 共用)
 */
static void ParseVisionPacket(uint8_t *raw_buf)
{
    uint16_t flag_register = 0;
    float rx_floats[2] = {0.0f, 0.0f};

    // 仅在帧头 CRC8 与整包 CRC16 均校验通过时才喂狗并更新目标数据
    if (get_protocol_info(raw_buf, &flag_register, (uint8_t *)rx_floats) != 0)
    {
        DaemonReload(vision_daemon_instance);
        recv_data.fire_mode    = (Fire_Mode_e)(flag_register & 0x03u);
        recv_data.target_state = (Target_State_e)((flag_register >> 2) & 0x03u);
        recv_data.target_type  = (Target_Type_e)((flag_register >> 8) & 0xFFu);
        recv_data.pitch        = rx_floats[0];
        recv_data.yaw          = rx_floats[1];
    }
}

/**
 * @brief 统一的视觉发送组包逻辑(UART 与 USB VCP 共用)
 */
static void PackVisionSendFrame(uint8_t *send_buff, uint16_t *tx_len)
{
    uint16_t flag_register = ((uint16_t)(send_data.bullet_speed & 0xFFu) << 8) |
                             ((uint16_t)(send_data.work_mode & 0x03u) << 2) |
                             ((uint16_t)(send_data.enemy_color & 0x03u));
    float tx_floats[3] = {send_data.yaw, send_data.pitch, send_data.roll};
    get_protocol_send_data(0x02, flag_register, tx_floats, 3, send_buff, tx_len);
}

#ifdef VISION_USE_UART
#include "bsp_usart.h"
static USARTInstance *vision_usart_instance;
#endif

/**
 * @brief 离线回调函数,将在daemon.c中被daemon task调用
 * @attention 由于HAL库的设计问题,串口开启DMA接收之后同时发送有概率出现__HAL_LOCK()导致的死锁,使得无法
 *            进入接收中断.通过daemon判断数据更新,重新调用服务启动函数以解决此问题.
 *
 * @param id vision_usart_instance的地址,此处没用.
 */
static void VisionOfflineCallback(void *id)
{
    (void)id;
    // 上位机离线时立即清除开火与目标锁定状态, 防止云台追残留目标或误发弹
    recv_data.fire_mode = NO_FIRE;
    recv_data.target_state = NO_TARGET;
    recv_data.target_type = NO_TARGET_NUM;
#ifdef VISION_USE_UART
    USARTServiceInit(vision_usart_instance);
#endif // !VISION_USE_UART
    LOGWARNING("[vision] vision offline, restart communication.");
}

#ifdef VISION_USE_UART

static void DecodeVision()
{
    ParseVisionPacket(vision_usart_instance->recv_buff);
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeVision;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = vision_usart_instance,
        .reload_count = 10,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

void VisionSend()
{
    // buff和txlen必须为static,才能保证在函数退出后不被释放,使得DMA正确完成发送
    static uint8_t send_buff[VISION_SEND_SIZE];
    static uint16_t tx_len;
    PackVisionSendFrame(send_buff, &tx_len);
    USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA);
}

#endif // VISION_USE_UART

#ifdef VISION_USE_VCP

#include "bsp_usb.h"
static uint8_t *vis_recv_buff;

static void DecodeVision(uint16_t recv_len)
{
    if (recv_len < 10) // 最小合法包长(4B头+2B cmd+2B flag+2B CRC16 = 10B)
        return;
    ParseVisionPacket(vis_recv_buff);
}

/* 视觉通信初始化 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle); // 仅为了消除警告
    USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数
        .owner_id = NULL,
        .reload_count = 10, // 100ms 超时
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

void VisionSend()
{
    static uint8_t send_buff[VISION_SEND_SIZE];
    static uint16_t tx_len;
    PackVisionSendFrame(send_buff, &tx_len);
    USBTransmit(send_buff, tx_len);
}

#endif // VISION_USE_VCP
