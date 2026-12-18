#include "power_control.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

#define TORQUE_COEF 0.0003662109375f        // (20/16384)*(0.3), 电机转矩系数，与电流和转矩相关
#define POWER_COEF 187.0f / 3591.0f / 9.55f // 电机机械功率系数，与力矩和转速相关，注意框架中速度单位为aps

// 无超电底盘功率控制参数 (基于 M3508/C620 二次功率模型)
#define CHASSIS_STATIC_POWER_LOSS     4.081f  // 整车底盘四轮静态损耗总和 (W)
#define CHASSIS_POWER_LIMIT_MARGIN_W  4.0f    // 无超电安全余量 (W), 防止瞬态冲穿裁判系统缓冲
#define POWER_DIST_ERR_LOW_RPM        2000.0f // 四轮转子速度误差和低于此值时完全按功率需求比例分配
#define POWER_DIST_ERR_HIGH_RPM       3000.0f // 四轮转子速度误差和高于此值时完全按速度误差权重分配
#define MOTOR_CMD_MAX_ABS             15000.0f
#define MOTOR_TEMP_SHUTOFF_C          75U     // M3508 过温断流阈值 (°C)
#define MOTOR_TEMP_RECOVER_C          68U     // M3508 过温自动恢复滞回阈值 (°C)

const float K1[4] = {1.23e-07f, 1.23e-07f, 1.23e-07f, 1.23e-07f};
const float K2[4] = {1.453e-07f, 1.453e-07f, 1.453e-07f, 1.453e-07f};
const float constant[4] = {1.02f, 1.02f, 1.02f, 1.02f}; // 单轮均摊静态损耗(4轮合计约4.08W)

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,此处仅保存指针,内存的分配将通过电机实例初始化时通过malloc()进行 */
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL}; // 会在control任务中遍历该指针数组进行pid计算
static float initial_torque[4];                                      // 电机原始电流指令值 (-15000~15000)
static float speed_error_rpm[4];                                     // 各轮转子速度跟踪误差绝对值 (rpm)
static float A, B, C;                                                // 功率各项中间量(调试观测用)
static float power_control_out[4], initial_give_power[4];            // 电机最终电流指令与原始需求功率(不含静态损耗)
static uint8_t motor_overtemp_flag[4] = {0};                         // 各电机过温滞回保护标志
static float chassis_max_power, chassis_power, initial_total_power = 0.0f;
static uint8_t power_is_limited = 0;                                 // 本周期是否触发功率限制
static float power_scale_ratio = 1.0f;                               // 本周期限幅电流缩放比 [0, 1]
/**
 * @brief 由于DJI电机发送以四个一组的形式进行,故对其进行特殊处理,用6个(2can*3group)can_instance专门负责发送
 *        该变量将在 DJIMotorControl() 中使用,分组在 MotorSenderGrouping()中进行
 *
 * @note  因为只用于发送,所以不需要在bsp_can中注册
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020:0x1ff,0x2ff
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 * can1: [0]:0x1FF,[1]:0x200,[2]:0x2FF
 * can2: [3]:0x1FF,[4]:0x200,[5]:0x2FF
 */
static CANInstance sender_assignment[6] = {
    [0] = {.can_handle = &hcan1, .tx_id=  0x1ff, .tx_buff = {0}},
    [1] = {.can_handle = &hcan1, .tx_id = 0x200, .tx_buff = {0}},
    [2] = {.can_handle = &hcan1, .tx_id = 0x2ff, .tx_buff = {0}},
    [3] = {.can_handle = &hcan2, .tx_id = 0x1ff, .tx_buff = {0}},
    [4] = {.can_handle = &hcan2, .tx_id = 0x200, .tx_buff = {0}},
    [5] = {.can_handle = &hcan2, .tx_id = 0x2ff, .tx_buff = {0}},
};

/**
 * @brief 6个用于确认是否有电机注册到sender_assignment中的标志位,防止发送空帧,此变量将在DJIMotorControl()使用
 *        flag的初始化在 MotorSenderGrouping()中进行
 */
static uint8_t sender_enable_flag[6] = {0};

/**
 * @brief 设置底盘的最大功率限制
 *
 * @param power_limit 限制的功率值
 */
void SetPowerLimit(float power_limit)
{
    chassis_max_power = power_limit;
}

uint8_t PowerControlIsLimited(void)
{
    return power_is_limited;
}

float PowerControlGetScaleRatio(void)
{
    return power_scale_ratio;
}

float PowerControlGetEstPower(void)
{
    return chassis_power;
}

/**
 * @brief 根据电调/拨码开关上的ID,根据说明书的默认id分配方式计算发送ID和接收ID,
 *        并对电机进行分组以便处理多电机控制命令
 */
static void MotorSenderGrouping(DJIMotorInstance *motor, CAN_Init_Config_s *config)
{
    uint8_t motor_id = config->tx_id - 1; // 下标从零开始,先减一方便赋值
    uint8_t motor_send_num;
    uint8_t motor_grouping;

    switch (motor->motor_type)
    {
    case M2006:
    case M3508:
        if (motor_id < 4) // 根据ID分组
        {
            motor_send_num = motor_id;
            motor_grouping = config->can_handle == &hcan1 ? 1 : 4;
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = config->can_handle == &hcan1 ? 0 : 3;
        }

        // 计算接收id并设置分组发送id
        config->rx_id = 0x200 + motor_id + 1;   // 把ID+1,进行分组设置
        sender_enable_flag[motor_grouping] = 1; // 设置发送标志位,防止发送空帧
        motor->message_num = motor_send_num;
        motor->sender_group = motor_grouping;

        // 检查是否发生id冲突
        for (size_t i = 0; i < idx; ++i)
        {
            if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle && dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
            {
                LOGERROR("[dji_motor] ID crash. Check in debug mode, add dji_motor_instance to watch to get more information.");
                uint16_t can_bus = config->can_handle == &hcan1 ? 1 : 2;
                while (1) // 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8) (1!5!,LTC! (((不是)
                    LOGERROR("[dji_motor] id [%d], can_bus [%d]", config->rx_id, can_bus);
            }
        }
        break;

    case GM6020:
        if (motor_id < 4)
        {
            motor_send_num = motor_id;
            motor_grouping = config->can_handle == &hcan1 ? 0 : 3;
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = config->can_handle == &hcan1 ? 2 : 5;
        }

        config->rx_id = 0x204 + motor_id + 1;   // 把ID+1,进行分组设置
        sender_enable_flag[motor_grouping] = 1; // 只要有电机注册到这个分组,置为1;在发送函数中会通过此标志判断是否有电机注册
        motor->message_num = motor_send_num;
        motor->sender_group = motor_grouping;

        for (size_t i = 0; i < idx; ++i)
        {
            if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle && dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
            {
                LOGERROR("[dji_motor] ID crash. Check in debug mode, add dji_motor_instance to watch to get more information.");
                uint16_t can_bus = config->can_handle == &hcan1 ? 1 : 2;
                while (1) // 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8) (1!5!,LTC! (((不是)
                    LOGERROR("[dji_motor] id [%d], can_bus [%d]", config->rx_id, can_bus);
            }
        }
        break;

    default: // other motors should not be registered here
        while (1)
            LOGERROR("[dji_motor]You must not register other motors using the API of DJI motor."); // 其他电机不应该在这里注册
    }
}

/**
 * @brief 根据返回的can_instance对反馈报文进行解析
 *
 * @param _instance 收到数据的instance
 */
static void DecodeDJIMotor(CANInstance *_instance)
{
    // 这里对can instance的id进行了强制转换,从而获得电机的instance实例地址
    // _instance指针指向的id是对应电机instance的地址,通过强制转换为电机instance的指针,再通过->运算符访问电机的成员motor_measure,最后取地址获得指针
    uint8_t *rxbuff = _instance->rx_buff;
    DJIMotorInstance *motor = (DJIMotorInstance *)_instance->id;
    DJI_Motor_Measure_s *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销
    float speed_coef = motor->motor_settings.speed_lpf_coef;
    float current_coef = motor->motor_settings.current_lpf_coef;

    DaemonReload(motor->daemon);
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_aps = (1.0f - speed_coef) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * speed_coef * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - current_coef) * measure->real_current +
                            current_coef * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];

    // 多圈角度计算(假设两次采样间电机转过角度小于180°): 使用有符号差值处理过零跳变
    int16_t delta_ecd = (int16_t)(measure->ecd - measure->last_ecd);
    if (delta_ecd > 4096)
        measure->total_round--;
    else if (delta_ecd < -4096)
        measure->total_round++;
    measure->total_angle = (float)measure->total_round * 360.0f + measure->angle_single_round;
}

static void DJIMotorLostCallback(void *motor_ptr)
{
    DJIMotorInstance *motor = (DJIMotorInstance *)motor_ptr;
    uint16_t can_bus = motor->motor_can_instance->can_handle == &hcan1 ? 1 : 2;
    LOGWARNING("[dji_motor] Motor lost, can bus [%d] , id [%d]", can_bus, motor->motor_can_instance->tx_id);
}

// 电机初始化,返回一个电机实例
DJIMotorInstance *PowerControlInit(Motor_Init_Config_s *config)
{

    DJIMotorInstance *instance = (DJIMotorInstance *)malloc(sizeof(DJIMotorInstance));
    memset(instance, 0, sizeof(DJIMotorInstance));

    // motor basic setting 电机基本设置
    instance->motor_type = config->motor_type;                         // 6020 or 2006 or 3508
    instance->motor_settings = config->controller_setting_init_config; // 正反转,闭环类型等
    // 若未配置独立滤波系数或超界, 则回退至默认宏
    if (instance->motor_settings.speed_lpf_coef <= 0.0f || instance->motor_settings.speed_lpf_coef > 1.0f)
        instance->motor_settings.speed_lpf_coef = SPEED_SMOOTH_COEF;
    if (instance->motor_settings.current_lpf_coef <= 0.0f || instance->motor_settings.current_lpf_coef > 1.0f)
        instance->motor_settings.current_lpf_coef = CURRENT_SMOOTH_COEF;

    // motor controller init 电机控制器初始化
    PIDInit(&instance->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&instance->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&instance->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    instance->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    instance->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    instance->motor_controller.current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    instance->motor_controller.speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;
    // 后续增加电机前馈控制器(速度和电流)

    // 电机分组,因为至多4个电机可以共用一帧CAN控制报文
    MotorSenderGrouping(instance, &config->can_init_config);

    // 注册电机到CAN总线
    config->can_init_config.can_module_callback = DecodeDJIMotor; // set callback
    config->can_init_config.id = instance;                        // set id,eq to address(it is identity)
    instance->motor_can_instance = CANRegister(&config->can_init_config);

    // 注册守护线程
    Daemon_Init_Config_s daemon_config = {
        .callback = DJIMotorLostCallback,
        .owner_id = instance,
        .reload_count = 2, // 20ms未收到数据则丢失
    };
    instance->daemon = DaemonRegister(&daemon_config);

    DJIMotorEnable(instance);
    dji_motor_instance[idx++] = instance;
    return instance;
}

// 为所有电机实例计算三环PID,发送控制报文
void PowerControl()
{
    // 直接保存一次指针引用从而减小访存的开销,同样可以提高可读性
    uint8_t group, num; // 电机组号和组内编号
    int16_t set;        // 电机控制CAN发送设定值
    DJIMotorInstance *motor;
    Motor_Control_Setting_s *motor_setting; // 电机控制参数
    Motor_Controller_s *motor_controller;   // 电机控制器
    DJI_Motor_Measure_s *measure;           // 电机测量值
    float pid_measure, pid_ref;             // 电机PID测量值和设定值
    // 遍历所有电机实例,进行速度环PID计算、过温保护与各轮原始功率估算
    float available_power = chassis_max_power - CHASSIS_STATIC_POWER_LOSS - CHASSIS_POWER_LIMIT_MARGIN_W;
    float sum_speed_err = 0.0f;
    float req_current_abs_sum = 0.0f;
    initial_total_power = 0.0f;

    for (size_t i = 0; i < idx && i < 4; ++i)
    {
        motor = dji_motor_instance[i];
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;

        // 过温滞回保护: >=75°C 断流保护, 降至 <=68°C 自动恢复
        if (!motor_overtemp_flag[i] && measure->temperature >= MOTOR_TEMP_SHUTOFF_C)
        {
            motor_overtemp_flag[i] = 1;
            LOGWARNING("[power_ctrl] M3508 id[%u] overtemp (%u C), cut output!",
                       (unsigned)(i + 1), (unsigned)measure->temperature);
        }
        else if (motor_overtemp_flag[i] && measure->temperature <= MOTOR_TEMP_RECOVER_C)
        {
            motor_overtemp_flag[i] = 0;
        }

        if (motor->stop_flag == MOTOR_STOP || motor_overtemp_flag[i])
        {
            PIDClear(&motor_controller->speed_PID);
            initial_torque[i] = 0.0f;
            power_control_out[i] = 0.0f;
            initial_give_power[i] = 0.0f;
            speed_error_rpm[i] = 0.0f;
            continue;
        }

        pid_ref = motor_controller->pid_ref; // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改
        if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1; // 设置反转

        // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
        if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                pid_ref += *motor_controller->speed_feedforward_ptr;

            if (motor_setting->speed_feedback_source == OTHER_FEED)
                pid_measure = *motor_controller->other_speed_feedback_ptr;
            else // MOTOR_FEED
                pid_measure = measure->speed_aps / 6.0f; // 电机的速度单位是度每秒,转换为rpm

            speed_error_rpm[i] = fabsf(pid_ref - pid_measure);

            pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
            if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
                pid_ref *= -1;

            LIMIT_MIN_MAX(pid_ref, -MOTOR_CMD_MAX_ABS, MOTOR_CMD_MAX_ABS);
            initial_torque[i] = pid_ref;
            power_control_out[i] = pid_ref;
            req_current_abs_sum += fabsf(pid_ref);

            A = K1[i] * initial_torque[i] * initial_torque[i];
            B = K2[i] * pid_measure * pid_measure;
            C = POWER_COEF * pid_measure * initial_torque[i] * TORQUE_COEF;
            initial_give_power[i] = A + B + C; // 单轮纯机电功率(W), 静态损耗在 available_power 统一扣除

            if (initial_give_power[i] > 0.0f)
            {
                initial_total_power += initial_give_power[i];
                sum_speed_err += speed_error_rpm[i];
            }
            else
            {
                // 再生制动负功率回补进可用功率池 (总母线功率仍严格 <= chassis_max_power - margin)
                available_power -= initial_give_power[i];
            }
        }
        else
        {
            if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
                pid_ref *= -1;
            power_control_out[i] = pid_ref;
            initial_give_power[i] = 0.0f;
            speed_error_rpm[i] = 0.0f;
        }
    }

    if (available_power < 0.0f)
        available_power = 0.0f;

    // 当正功率需求超过可用功率时: 按「速度误差权重 + 需求比例权重」混合分配并反解二次方程
    power_is_limited = 0;
    if (initial_total_power > available_power && initial_total_power > 1e-6f)
    {
        power_is_limited = 1;

        float error_confidence = 0.0f;
        if (sum_speed_err >= POWER_DIST_ERR_HIGH_RPM)
            error_confidence = 1.0f;
        else if (sum_speed_err > POWER_DIST_ERR_LOW_RPM)
            error_confidence = (sum_speed_err - POWER_DIST_ERR_LOW_RPM) /
                               (POWER_DIST_ERR_HIGH_RPM - POWER_DIST_ERR_LOW_RPM);

        for (uint8_t i = 0; i < idx && i < 4; i++)
        {
            if (initial_give_power[i] <= 0.0f) // 发电减速或停止电机不参与缩减
                continue;

            motor = dji_motor_instance[i];
            measure = &motor->measure;
            pid_measure = measure->speed_aps / 6.0f; // rpm

            float w_err = (sum_speed_err > 1e-6f) ? (speed_error_rpm[i] / sum_speed_err) : 0.0f;
            float w_prop = initial_give_power[i] / initial_total_power;
            float weight = error_confidence * w_err + (1.0f - error_confidence) * w_prop;
            float power_quota = available_power * weight;

            float a = K1[i];
            float b = TORQUE_COEF * POWER_COEF * pid_measure;
            float c = K2[i] * pid_measure * pid_measure - power_quota;
            float delta = b * b - 4.0f * a * c;
            if (delta < 0.0f)
                delta = 0.0f; // delta < 0 时取最小功率极值点 -b/(2a)

            if (power_control_out[i] >= 0.0f)
                power_control_out[i] = (-b + sqrtf(delta)) / (2.0f * a);
            else
                power_control_out[i] = (-b - sqrtf(delta)) / (2.0f * a);

            LIMIT_MIN_MAX(power_control_out[i], -MOTOR_CMD_MAX_ABS, MOTOR_CMD_MAX_ABS);

            // 功率限幅抗饱和: 当本轮输出被功率上限削减且积分仍在同向累积时, 回退本周期 ITerm 防止四轮积分不对称暴涨
            if (fabsf(power_control_out[i]) < fabsf(initial_torque[i]))
            {
                PIDInstance *spid = &motor->motor_controller.speed_PID;
                if (spid->ITerm * initial_torque[i] > 0.0f)
                    spid->Iout -= spid->ITerm;
            }
        }
    }

    // 统计限幅缩放比例与实际下发后的实时估算总功率(W)
    float lim_current_abs_sum = 0.0f;
    uint8_t any_motor_active = 0;
    chassis_power = 0.0f;
    for (uint8_t i = 0; i < idx && i < 4; i++)
    {
        motor = dji_motor_instance[i];
        set = (int16_t)power_control_out[i];
        group = motor->sender_group;
        num = motor->message_num;
        sender_assignment[group].tx_buff[2 * num] = (uint8_t)(set >> 8);         // 高八位
        sender_assignment[group].tx_buff[2 * num + 1] = (uint8_t)(set & 0x00ff); // 低八位

        // 若该电机处于停止或过温状态,直接将buff置零
        if (motor->stop_flag == MOTOR_STOP || motor_overtemp_flag[i])
        {
            memset(sender_assignment[group].tx_buff + 2 * num, 0, sizeof(uint16_t));
        }
        else
        {
            any_motor_active = 1;
            lim_current_abs_sum += fabsf(power_control_out[i]);
            float rpm = motor->measure.speed_aps / 6.0f;
            float cmd = (float)set;
            float motor_power = K1[i] * cmd * cmd +
                                K2[i] * rpm * rpm +
                                POWER_COEF * rpm * cmd * TORQUE_COEF;
            chassis_power += motor_power;
        }
    }
    if (any_motor_active)
        chassis_power += CHASSIS_STATIC_POWER_LOSS;
    if (chassis_power < 0.0f)
        chassis_power = 0.0f;

    if (power_is_limited && req_current_abs_sum > 1e-3f)
    {
        power_scale_ratio = lim_current_abs_sum / req_current_abs_sum;
        LIMIT_MIN_MAX(power_scale_ratio, 0.0f, 1.0f);
    }
    else
    {
        power_scale_ratio = 1.0f;
    }

    // 遍历flag,检查是否要发送这一帧报文
    for (size_t i = 0; i < 6; ++i)
    {
        if (sender_enable_flag[i])
        {
            CANTransmit(&sender_assignment[i], 8);
        }
    }
}
