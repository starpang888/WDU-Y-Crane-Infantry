/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "power_control.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

/* 按 robot_def.h 中选择的底盘构型宏, 条件包含对应的运动学解算头文件 */
#if defined(CHASSIS_OMNI_X) || defined(CHASSIS_OMNI_CROSS)
#include "omni.h"
#elif defined(CHASSIS_MECANUM)
#include "mecanum.h"
#elif defined(CHASSIS_STEERING)
#include "steering.h"
#elif defined(CHASSIS_BALANCE)
#include "balance.h"
#endif

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static PIDInstance buffer_PID;             // 用于底盘的缓冲能量PID (接入裁判系统后自动生效)
static PIDInstance follow_PID;             // 底盘跟随云台角度PD环 (deg -> wz)
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap;                                       // 超级电容
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

/* 用于自旋变速策略的时间变量  wz = (BASE + AMP * sin(2π * FREQ * t)) * trans_scale * rotor_dynamic_scale */
#define CHASSIS_ROTATE_WZ_BASE          500.0f  // 基准角速度(中值)
#define CHASSIS_ROTATE_WZ_AMP           200.0f  // 波动幅值(需 < BASE 以保证单向旋转, 当前范围 300~700)
#define CHASSIS_ROTATE_FREQ_HZ          0.5f    // 变速频率(Hz), 0.5Hz 即每 2 秒一个“快-慢-快”周期
#define CHASSIS_ROTATE_TRANS_MIN_SCALE  0.65f   // 满平移输入时小陀螺转速缩放下限, 防止无超电边走边转走不动
#define CHASSIS_ROTATE_DYN_MIN_SCALE    0.55f   // 触发功率限幅/低缓冲能量时小陀螺动态缩放下限
#define CHASSIS_ROTATE_SCALE_LPF_ALPHA  0.15f   // 动态缩放一阶低通滤波系数 (200Hz下时间常数约33ms)
#define CHASSIS_TRANS_MAX_CMD           6600.0f // 满摇杆平移速度参考值 (对应 robot_cmd.c 中 10.0f * 660)
#define CHASSIS_DEFAULT_POWER_LIMIT_W   80.0f   // 未接入裁判系统时的默认底盘功率上限 (W)
#define CHASSIS_BUFFER_TARGET_J         50.0f   // 无超电裁判系统缓冲能量保护目标值 (满值 60J)
#define CHASSIS_BUFFER_LOW_J            35.0f   // 小陀螺缓冲降速低阈值 (J)
#define CHASSIS_BUFFER_HIGH_J           55.0f   // 小陀螺缓冲降速高阈值 (J)

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;      // 将云台系的速度投影到底盘
static Chassis_Wheel_Speed_s wheel_speed; // 底盘正运动学解算后的四轮目标速度,待进行限幅
static float rotor_dynamic_scale = 1.0f;  // 小陀螺动态降速缩放系数 [0.55, 1.0] (观测/调试用)
static chassis_mode_e last_chassis_mode = CHASSIS_ZERO_FORCE;

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 9.0f, // mcu-pid-tuner 落地辨识 + 实车防甩尾定稿 (原 6.0)
                .Ki = 2.0f, // 温和积分防 80W 限功率段不对称饱和 (原 1.5)
                .Kd = 0,    // 0
                .IntegralLimit = 800.0f, // 收紧单轮积分上限防松手残余偏航力矩 (原 3000)
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 设置为开环，电机设定值由下面的功率控制设定，不走普通的pid
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    //使用功率控制的电机需要使用PowerControlInit()函数初始化,因为电机的控制方式不同
    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lf = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rf = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lb = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rb = PowerControlInit(&chassis_motor_config);

    //referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI

    /* 底盘跟随云台角度 PD 环 (替代原二次非线性比例, 急停不甩尾且支持在线调参) */
    PID_Init_Config_s follow_pid_conf = {
        .Kp = 12.0f,                 // 跟随比例增益 (温和跟转, 避免小偏角猛拽车尾)
        .Ki = 0.0f,                  // 底盘跟随不加积分, 防止顶墙/平移时积分饱和
        .Kd = 1.0f,                  // 微分先行阻尼, 抑制跟随回正过冲甩尾
        .DeadBand = 2.0f,            // ±2° 角度死区, 起步/急停微偏不瞎拉扯
        .Derivative_LPF_RC = 0.025f, // 微分一阶低通滤波, 抑制200Hz采样毛刺
        .Improve = PID_Derivative_On_Measurement | PID_DerivativeFilter,
        .MaxOut = 800.0f,            // 最大跟随旋转命令限幅
    };
    PIDInit(&follow_PID, &follow_pid_conf);

    /* 缓冲能量 PID (无超电时接入裁判系统自动生效: buffer 低于 50J 时动态下调底盘功率上限) */
    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 1.5f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .DeadBand = 2.0f,
        .Improve = PID_IMPROVE_NONE,
        .MaxOut = 35.0f,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf); // 缓冲能量PID初始化
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
  //  cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD

    ChassisKinematicsInit(); // 初始化当前所选底盘构型的运动学几何参数
}

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.buffer_energy;

    // 完成功率限制后进行电机参考输入设定
    DJIMotorSetRef(motor_lf, wheel_speed.lf);
    DJIMotorSetRef(motor_rf, wheel_speed.rf);
    DJIMotorSetRef(motor_lb, wheel_speed.lb);
    DJIMotorSetRef(motor_rb, wheel_speed.rb);
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

    // 功率上限计算: 接入裁判系统后自动结合 chassis_power_limit 与 buffer_PID 闭环保缓冲; 未接入时默认 80W
    float power_limit_w = CHASSIS_DEFAULT_POWER_LIMIT_W;
    if (referee_data != NULL && referee_data->GameRobotState.chassis_power_limit > 1U)
    {
        power_limit_w = (float)referee_data->GameRobotState.chassis_power_limit;
        float buf_j = (float)referee_data->PowerHeatData.buffer_energy;
        if (buf_j < CHASSIS_BUFFER_TARGET_J)
        {
            float reduce_w = PIDCalculate(&buffer_PID, buf_j, CHASSIS_BUFFER_TARGET_J);
            if (reduce_w > 0.0f)
                power_limit_w -= reduce_w;
            if (power_limit_w < 25.0f)
                power_limit_w = 25.0f;
        }
    }
    SetPowerLimit(power_limit_w);

    if (chassis_cmd_recv.chassis_mode != last_chassis_mode)
    {
        PIDClear(&follow_PID);
        follow_PID.Last_Measure = chassis_cmd_recv.offset_angle;
        if (chassis_cmd_recv.chassis_mode != CHASSIS_ROTATE)
            rotor_dynamic_scale = 1.0f;
        last_chassis_mode = chassis_cmd_recv.chassis_mode;
    }

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台: 角度 PD 环 (带 ±180° 跳变保护, 急停不甩尾)
        if (fabsf(chassis_cmd_recv.offset_angle - follow_PID.Last_Measure) > 90.0f)
        {
            PIDClear(&follow_PID);
            follow_PID.Last_Measure = chassis_cmd_recv.offset_angle;
        }
        chassis_cmd_recv.wz = PIDCalculate(&follow_PID, chassis_cmd_recv.offset_angle, 0.0f);
        break;
    case CHASSIS_ROTATE: // 自旋: 正弦变速小陀螺 + 平移让功率缩放 + 限功率/缓冲能量动态降速
    {
        float t = DWT_GetTimeline_s();
        float wz_raw = CHASSIS_ROTATE_WZ_BASE +
                       CHASSIS_ROTATE_WZ_AMP * arm_sin_f32(2.0f * PI * CHASSIS_ROTATE_FREQ_HZ * t);

        // 1. 平移让渡系数: 叠加平移摇杆时平滑压低小陀螺转速, 保证无超电边走边转不卡顿
        float trans_mag = sqrtf(chassis_cmd_recv.vx * chassis_cmd_recv.vx +
                                chassis_cmd_recv.vy * chassis_cmd_recv.vy);
        float trans_ratio = trans_mag / CHASSIS_TRANS_MAX_CMD;
        LIMIT_MIN_MAX(trans_ratio, 0.0f, 1.0f);
        float trans_scale = 1.0f - (1.0f - CHASSIS_ROTATE_TRANS_MIN_SCALE) * trans_ratio;

        // 2. 功率限幅 + 缓冲能量动态降速 (一阶低通平滑)
        float limit_scale = 1.0f;
        if (PowerControlIsLimited())
        {
            limit_scale = PowerControlGetScaleRatio();
            LIMIT_MIN_MAX(limit_scale, CHASSIS_ROTATE_DYN_MIN_SCALE, 1.0f);
        }
        float buffer_scale = 1.0f;
        if (referee_data != NULL)
        {
            float buf_j = (float)referee_data->PowerHeatData.buffer_energy;
            float buf_norm = (buf_j - CHASSIS_BUFFER_LOW_J) / (CHASSIS_BUFFER_HIGH_J - CHASSIS_BUFFER_LOW_J);
            LIMIT_MIN_MAX(buf_norm, 0.0f, 1.0f);
            buffer_scale = CHASSIS_ROTATE_DYN_MIN_SCALE +
                           (1.0f - CHASSIS_ROTATE_DYN_MIN_SCALE) * buf_norm;
        }
        float target_dyn_scale = limit_scale * buffer_scale;
        LIMIT_MIN_MAX(target_dyn_scale, CHASSIS_ROTATE_DYN_MIN_SCALE, 1.0f);
        rotor_dynamic_scale += (target_dyn_scale - rotor_dynamic_scale) * CHASSIS_ROTATE_SCALE_LPF_ALPHA;
        LIMIT_MIN_MAX(rotor_dynamic_scale, CHASSIS_ROTATE_DYN_MIN_SCALE, 1.0f);

        chassis_cmd_recv.wz = wz_raw * trans_scale * rotor_dynamic_scale;
        break;
    }
    default:
        break;
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    // 根据当前所选底盘构型进行正运动学解算,计算四轮输出
    ChassisKinematicsCalc(chassis_vx, chassis_vy, chassis_cmd_recv.wz, &wheel_speed);

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}