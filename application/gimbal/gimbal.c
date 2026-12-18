#include "gimbal.h"
#include "robot_def.h"
//#include "dji_motor.h"//云台电机换为双dm4310
#include "dmmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include <math.h>

typedef struct
{
    float grav_cos_nm;    // 重力前馈 cos(theta) 系数 (N·m), 两点实测标定
    float grav_sin_nm;    // 重力前馈 sin(theta) 系数 (N·m)
    float friction_ff_nm; // 平滑库仑摩擦前馈幅值 (N·m, 取实测 tc=0.29 的 ~60%)
    float friction_vth;   // 目标角速度过渡阈值 (rad/s)
    float grav_out_nm;    // 重力前馈实时输出 (观测用)
    float fric_out_nm;    // 摩擦前馈实时输出 (观测用)
    float total_ff_nm;    // 传入 pitch_motor->force_feedforward_ptr 的总力矩前馈 (N·m)
} Pitch_FF_s;

static Pitch_FF_s pitch_ff = {
    .grav_cos_nm = -0.0529f,
    .grav_sin_nm = 0.3210f,
    .friction_ff_nm = 0.0f, // 200Hz 摩擦前馈会引入低采样高刚度自激, 已关闭
    .friction_vth = 0.15f,
};

static attitude_t *gimba_IMU_data; // 云台IMU数据
//static DJIMotorInstance *yaw_motor, *pitch_motor;
static DMMotorInstance *yaw_motor, *pitch_motor;//云台电机换为双dm4310

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

// static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    // YAW
    DMMotor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
            .rx_id = 0x11,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.75f,  // 1kHz 运动态抗扰寻优定稿 (原 0.5)
                .Ki = 0,
                .Kd = 0.004f, // 配合更高 speed_Kp 抑制微分噪声 (原 0.01)
                .DeadBand = 0.05, // 缩小自瞄/定位死区 (原 0.3)
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3,

                .MaxOut = 8,
            },
            .speed_PID = {
                .Kp = 5.5f,  // 1kHz 运动态抗扰加硬定稿 (原 2.0)
                .Ki = 12.0f, // 抗底盘冲击/小陀螺扰动积分 (原 0.3)
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3.0f, // 覆盖实测 1.79 N·m 运动扰动并留足余量
                .MaxOut = 8.0f,        // 释放 DM4310 瞬态峰值抗扰能力 (原 6.0)
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
    };

    // PITCH
    DMMotor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
            .rx_id = 0x12,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.60f, // mcu-pid-tuner 1kHz + 20kHz MIT Kd 联合寻优定稿 (原 0.5)
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3,
                .MaxOut = 6,
            },
            .speed_PID = {
                .Kp = 0.50f, // 配合电机内部 20kHz MIT Kd 同位阻尼, IMU 速度环保守远离 0.80 谐振上限
                .Ki = 7.5f,  // 末段静摩擦脱粘积分 (mcu-pid-tuner 寻优定稿)
                .Kd = 0,     // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 0.40f, // 重力已由前馈补偿, 收紧积分限幅彻底消除急停回弹
                .MaxOut = 6.0f,         // 力矩限幅(N·m)
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Roll,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[1]),
            .force_feedforward_ptr = &pitch_ff.total_ff_nm,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = FORCE_FEEDFORWARD,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DMMotorInit(&yaw_config);
    pitch_motor = DMMotorInit(&pitch_config);
    DMMotorSetNormalMITKd(pitch_motor, 1.40f, 0.55f); // Pitch 电机内部 20kHz MIT Kd 同位阻尼 (mcu-pid-tuner 寻优定稿: Kd=1.40, vel_scale=0.55)

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    // 云台已统一使用 IMU 姿态与角速度作为反馈(初始化时已配置 OTHER_FEED), yaw 电机编码器仅用于底盘跟随
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        pitch_ff.grav_out_nm = 0.0f;
        pitch_ff.fric_out_nm = 0.0f;
        pitch_ff.total_ff_nm = 0.0f;
        DMMotorStop(yaw_motor);
        DMMotorStop(pitch_motor);
        break;
    // 陀螺仪模式 / 自由模式均统一使用 IMU 姿态反馈
    case GIMBAL_GYRO_MODE:
    case GIMBAL_FREE_MODE:
    {
        float pitch_rad = gimba_IMU_data->Roll * DEGREE_2_RAD;
        float pitch_target_omega = pitch_motor->angle_PID.Kp * (gimbal_cmd_recv.pitch - gimba_IMU_data->Roll);
        pitch_ff.grav_out_nm = pitch_ff.grav_cos_nm * cosf(pitch_rad) + pitch_ff.grav_sin_nm * sinf(pitch_rad);
        if (pitch_ff.friction_ff_nm > 0.0f && pitch_ff.friction_vth > 1e-4f)
            pitch_ff.fric_out_nm = pitch_ff.friction_ff_nm * tanhf(pitch_target_omega / pitch_ff.friction_vth);
        else
            pitch_ff.fric_out_nm = 0.0f;
        pitch_ff.total_ff_nm = pitch_ff.grav_out_nm + pitch_ff.fric_out_nm;

        DMMotorEnable(yaw_motor);
        DMMotorEnable(pitch_motor);
        DMMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    }
    default:
        break;
    }

    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.position * RAD_2_DEGREE;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}