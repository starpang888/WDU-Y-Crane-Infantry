// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>

// 私有宏,自动将编码器转换成角度值
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

// 遥控器选择宏: 定义 USE_FS_I6X_RC 使用富斯 FS-i6X(SBUS), 注释掉则切回大疆 DT7(DBUS)
#define USE_FS_I6X_RC

#ifdef USE_FS_I6X_RC
static FS_RC_ctrl_t *fs_rc_data;        // 富斯 FS-i6X 遥控器数据
#else
static RC_ctrl_t *rc_data;              // 大疆 DT7 遥控器数据,初始化时返回
#endif
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
// static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态
#if defined(USE_FS_I6X_RC) && VISION_ALWAYS_ON_TEST
static uint8_t gimbal_feed_ready = 0u;   // 首帧云台 IMU 反馈就绪标志
static uint8_t vision_bench_synced = 0u; // 免遥控自瞄模式下目标角已对齐当前角标志
#endif

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
#ifdef USE_FS_I6X_RC
    fs_rc_data = FS_RemoteControlInit(&huart3); // 富斯 FS-i6X + iA6B (SBUS, 接 USART3)
#else
    rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
#endif
    vision_recv_data = VisionInit(&huart1); // 视觉通信串口

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;

#ifdef USE_FS_I6X_RC
    robot_state = ROBOT_STOP; // FS-i6X 开机所有拨杆须上拨, 默认处于急停态, SWA 下拨后使能
#else
    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
#endif
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差, 统一归一化到 [-180°, 180°]
 *        兼容 DM4310(-180~180°) 与 DJI 电机(0~360°), 无需关心跨零点跳变
 */
static void CalcOffsetAngle()
{
    float offset = gimbal_fetch_data.yaw_motor_single_round_angle - YAW_CHASSIS_ALIGN_ANGLE;
    while (offset > 180.0f)
        offset -= 360.0f;
    while (offset < -180.0f)
        offset += 360.0f;
    chassis_cmd_send.offset_angle = offset;
}

/**
 * @brief 将上位机发来的世界系绝对目标角(deg)映射到云台设定值
 *        Yaw 做 [-180°, 180°] 最短路径过零映射后叠加到多圈 YawTotalAngle, Pitch 做软件限位
 * @return uint8_t 1=本次由视觉有效接管, 0=视觉无效/无目标/离线
 */
static uint8_t ApplyVisionGimbalTarget(void)
{
    if (!VisionIsOnline() || vision_recv_data == NULL || vision_recv_data->target_state == NO_TARGET)
        return 0;

    if (!isfinite(vision_recv_data->yaw) || !isfinite(vision_recv_data->pitch))
        return 0;

    float yaw_diff = remainderf(vision_recv_data->yaw - gimbal_fetch_data.gimbal_imu_data.Yaw, 360.0f);
    gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle + yaw_diff;
    gimbal_cmd_send.pitch = vision_recv_data->pitch;
    LIMIT_MIN_MAX(gimbal_cmd_send.pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE);
    return 1;
}

#ifndef USE_FS_I6X_RC
/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }

    // 云台参数,确定云台控制数据
    uint8_t vision_active = 0;
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],视觉模式
    {
        vision_active = ApplyVisionGimbalTarget();
    }
    // 左侧开关状态为[下],或视觉未识别到目标/离线,纯遥控器拨杆控制
    if (!vision_active)
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        gimbal_cmd_send.yaw += 0.005f * (float)rc_data[TEMP].rc.rocker_l_;
        gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
    }
    LIMIT_MIN_MAX(gimbal_cmd_send.pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE);

    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vx = 10.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向
    chassis_cmd_send.vy = 10.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1数值方向

    // 发射参数
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],弹舱打开
        ;                                            // 弹舱舵机控制,待添加servo_motor模块,开启
    else
        ; // 弹舱舵机控制,待添加servo_motor模块,关闭

    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开
    // 摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if (rc_data[TEMP].rc.dial < -500)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 8;
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300; // 系数待测
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].s * 300 - rc_data[TEMP].key[KEY_PRESS].d * 300;

    gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
    gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
    {
    case 0:
        shoot_cmd_send.lid_mode = LID_OPEN;
        break;
    default:
        shoot_cmd_send.lid_mode = LID_CLOSE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:

        break;

    default:

        break;
    }
}
#else
static uint8_t vra_single_armed = 0; // 1=VRA 已在左区停过, 允许下一次拧到中位触发 1 次单发
static uint8_t vra_burst_active = 0; // 连发滞回状态 (防止在阈值边界反复跳变)

/**
 * @brief 富斯 FS-i6X 遥控器控制逻辑 (与哨兵统一键位, 仅在 SWA 下拨使能且在线时调用)
 *        SWC(CH5 三档): 上=底盘不跟随+云台自由, 中=底盘跟随+云台陀螺仪, 下=小陀螺+云台陀螺仪
 *        SWA(CH6 两档): 上=急停(安全默认), 下=使能
 *        SWB(CH7 两档): 上=纯手动云台, 下=开启视觉自瞄(底盘仍由右摇杆+SWC控制)
 *        SWD(CH8 两档): 下=开摩擦轮, 上=关摩擦轮
 *        VRA(CH9 左旋钮): 左拧(<-180)=停并上膛, 中位(-120~250)=上升沿触发单发, 右拧(>320, 滞回>250)=连发
 */
static void FS_RemoteControlSet()
{
    // SWC 三档切换运动模式
    if (fs_switch_is_down(fs_rc_data[TEMP].rc.swc))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (fs_switch_is_mid(fs_rc_data[TEMP].rc.swc))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else // SWC 上拨(默认)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }

    // 自瞄开关: 测试宏常开(VISION_ALWAYS_ON_TEST=1), 正式模式由 SWB 下拨开启; 视觉离线或无目标时无缝回退左摇杆手动控制
#if VISION_ALWAYS_ON_TEST
    uint8_t auto_aim_req = 1u;
#else
    uint8_t auto_aim_req = fs_switch_is_down(fs_rc_data[TEMP].rc.swb) ? 1u : 0u;
#endif
    uint8_t vision_active = auto_aim_req ? ApplyVisionGimbalTarget() : 0u;
    if (!vision_active)
    {
        // 左摇杆左右(CH4, rocker_l_)控制 Yaw 增量, 左摇杆上下(CH3, rocker_l1)控制 Pitch 增量 (带 ±10 零漂死区)
        if (abs(fs_rc_data[TEMP].rc.rocker_l_) > 10)
            gimbal_cmd_send.yaw += 0.0005f * (float)fs_rc_data[TEMP].rc.rocker_l_;
        if (abs(fs_rc_data[TEMP].rc.rocker_l1) > 10)
            gimbal_cmd_send.pitch += 0.0015f * (float)fs_rc_data[TEMP].rc.rocker_l1;
    }
    // 云台 Pitch 统一软件限位兜底
    LIMIT_MIN_MAX(gimbal_cmd_send.pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE);

    // 右摇杆控制底盘平移速度
    chassis_cmd_send.vx = -10.0f * (float)fs_rc_data[TEMP].rc.rocker_r_;
    chassis_cmd_send.vy = 10.0f * (float)fs_rc_data[TEMP].rc.rocker_r1;

    // 发射机构: SWD 控制摩擦轮(下=开, 上=关); VRA 控制手动拨弹(左停/中单发/右连发)
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = fs_switch_is_down(fs_rc_data[TEMP].rc.swd) ? FRICTION_ON : FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 15;

    int16_t vra = fs_rc_data[TEMP].rc.vra;
    if (vra < -180)
    {
        // 左区(逆时针): 停转并重新上膛, 允许下一次拧到中位触发单发
        vra_single_armed = 1;
        vra_burst_active = 0;
    }
    else if (vra >= -120 && vra <= 250)
    {
        // 中位区: 仅在从左区拧入的边沿触发一次单发; 从右区连发退回时不误触发单发
        vra_burst_active = 0;
        if (vra_single_armed)
        {
            shoot_cmd_send.load_mode = LOAD_1_BULLET;
            vra_single_armed = 0;
        }
    }
    else if (vra > 320 || (vra_burst_active && vra > 250))
    {
        // 右区(顺时针): 持续连发 (滞回区 250~320 防边界抖动)
        vra_burst_active = 1;
        vra_single_armed = 0;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    }
    else
    {
        // [-180, -120) 滞回带: 保持停转且不改单发上膛状态
        vra_burst_active = 0;
    }

    // 视觉自动开火互锁: 仅当摩擦轮已开(SWD下拨) + 视觉接管中 + AUTO_FIRE + READY_TO_FIRE 时触发连发
    if (vision_active &&
        shoot_cmd_send.friction_mode == FRICTION_ON &&
        vision_recv_data->fire_mode == AUTO_FIRE &&
        vision_recv_data->target_state == READY_TO_FIRE)
    {
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    }
}
#endif // !USE_FS_I6X_RC

/**
 * @brief  紧急停止与使能控制
 */
static void EmergencyHandler()
{
#ifdef USE_FS_I6X_RC
    // 遥控器离线/失控 或 SWA 未下拨(上拨为急停)
    if (!FS_RemoteControlIsOnline() || !fs_switch_is_down(fs_rc_data[TEMP].rc.swa))
    {
        if (robot_state != ROBOT_STOP)
            LOGWARNING("[CMD] RC offline or SWA UP!");
        robot_state = ROBOT_STOP;
        vra_single_armed = 0;
        vra_burst_active = 0;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
#if VISION_ALWAYS_ON_TEST
        // 台架免遥控自瞄测试: 底盘和发射保持安全卸力, 云台收到首帧 IMU 后自动使能并响应上位机目标角
        if (!gimbal_feed_ready)
        {
            gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        }
        else
        {
            if (!vision_bench_synced)
            {
                gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
                gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Roll;
                LIMIT_MIN_MAX(gimbal_cmd_send.pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE);
                vision_bench_synced = 1u;
            }
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
            (void)ApplyVisionGimbalTarget();
        }
#else
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        // 急停期间实时同步 yaw/pitch 目标角为当前 IMU 角度, 防止手掰云台后重新使能时猛甩
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Roll;
        LIMIT_MIN_MAX(gimbal_cmd_send.pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE);
#endif
    }
    else
    {
        if (robot_state != ROBOT_READY)
            LOGINFO("[CMD] SWA DOWN, robot ready!");
        robot_state = ROBOT_READY;
#if VISION_ALWAYS_ON_TEST
        vision_bench_synced = 0u;
#endif
    }
#else
    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器右侧开关为[上],恢复正常运行
    if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
#endif
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
#if defined(USE_FS_I6X_RC) && VISION_ALWAYS_ON_TEST
    if (SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data))
        gimbal_feed_ready = 1u;
#else
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
#endif

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();

#ifdef USE_FS_I6X_RC
    EmergencyHandler(); // 先检查 SWA 与遥控器在线状态
    if (robot_state == ROBOT_READY)
        FS_RemoteControlSet();
#else
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
        RemoteControlSet();
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
        MouseKeySet();

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
#endif

    // 同步视觉状态标志位 (未接裁判系统时自动回退到 robot_def.h 中的默认敌方颜色与弹速)
    Enemy_Color_e enemy_color = (chassis_fetch_data.enemy_color != COLOR_NONE)
                                    ? chassis_fetch_data.enemy_color
                                    : VISION_DEFAULT_ENEMY_COLOR;
    Bullet_Speed_e bullet_speed = (chassis_fetch_data.bullet_speed != BULLET_SPEED_NONE)
                                      ? chassis_fetch_data.bullet_speed
                                      : VISION_DEFAULT_BULLET_SPEED;
    VisionSetFlag(enemy_color, VISION_DEFAULT_WORK_MODE, bullet_speed);

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
