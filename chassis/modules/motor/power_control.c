#include "power_control.h"
#include "power_manager.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

/*
 * 功率控制：模型 + 限幅由 power_manager.c 提供（304 战队实测参数）。
 * 本文件只负责：串级 PID → 收集电流/转速 → 统一比例限幅 → 组帧发送。
 *
 * 半舵适配要点：
 *   1) 只统计通过 PowerControlInit() 注册的驱动电机（3508 x2）；
 *      转向 6020 走 DJIMotorControl()，其功耗由 chassis_swerve.c 通过
 *      PowerControlSetAuxPower() 上报，这里从预算中扣除；
 *   2) 限幅用"统一比例"，两只轮子乘同一个系数，轮速比/航向不受影响。
 */

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,此处仅保存指针,内存的分配将通过电机实例初始化时通过malloc()进行 */
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL}; // 会在control任务中遍历该指针数组进行pid计算

/* ---- 功率模型相关 ---- */
static PowerMotorModel_s power_model[DJI_MOTOR_CNT];                  // 各电机的功率模型
static const PowerMotorModel_s *power_model_ptr[DJI_MOTOR_CNT];       // 传给分配器的指针数组
static float power_control_out[DJI_MOTOR_CNT];                        // 最终下发的电流
static float power_desired[DJI_MOTOR_CNT];                            // PID 期望电流(限幅前)
static float power_speed_rpm[DJI_MOTOR_CNT];                          // 电机转子转速(rpm)

static float chassis_aux_power = 0.0f;                 /* 转向电机占用的功率(W) */

/* ---- 调试直通: 1 = 跳过功率预算/限幅, 按 PID 期望电流原样下发 ----
 * 只在排查机械/标定问题时打开: 此时功率环、能量环、转向功率记账全都不起作用,
 * 车会按 PID 输出全力跑, 有烧电调/超功率的风险, 标定完必须改回 0。 */
volatile uint8_t power_control_bypass = 0;
volatile float chassis_power_bypass = 0.0f;

/* ---- 能量环 + 错误状态机（移植自 ENTERPRIZE） ---- */
static PowerManagerState_s chassis_pm;                  /* 裁判上限 / 能量环 / 错误位 */
static uint8_t power_pm_inited = 0;
static float (*power_limit_callback)(void) = NULL;      /* 用户自定义功率曲线 */

/* 电机掉线处理：掉线后 1s 内仍按最后有效反馈计功率 */
static uint32_t motor_offline_cnt[DJI_MOTOR_CNT];
static float motor_last_curr[DJI_MOTOR_CNT];
static float motor_last_rpm[DJI_MOTOR_CNT];

static volatile PowerStatus_s chassis_power_status;

/* ---------------- 调试量 ---------------- */
volatile float chassis_power_predict_total = 0.0f;
volatile float chassis_power_budget = 0.0f;
volatile float chassis_power_scale = 1.0f;
volatile float chassis_power_aux = 0.0f;
volatile float chassis_power_limit_now = 0.0f;
volatile float chassis_power_effective = 0.0f;
volatile float chassis_power_estimated = 0.0f;
volatile float chassis_power_loss = 0.0f;
volatile float chassis_power_efficiency = 0.0f;
volatile float chassis_power_error_flags = 0.0f;
volatile float chassis_power_buffer = 0.0f;
volatile float chassis_power_user_limit = 0.0f;
volatile float chassis_power_debug_motor[PM_MAX_MOTORS];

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
    [0] = {.can_handle = &hcan1, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [1] = {.can_handle = &hcan1, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [2] = {.can_handle = &hcan1, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [3] = {.can_handle = &hcan2, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [4] = {.can_handle = &hcan2, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [5] = {.can_handle = &hcan2, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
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
    if (!power_pm_inited)
    {
        PowerManagerStateInit(&chassis_pm);
        power_pm_inited = 1;
    }

    /* 设置的是"用户期望上限"，每周期还会被能量环夹到 [full, base] 区间 */
    PowerManagerStateSetUserLimit(&chassis_pm, power_limit);
}

float GetPowerLimit(void)
{
    return chassis_pm.max_power;
}

void PowerControlSetAuxPower(float power_w)
{
    chassis_aux_power = (power_w > 0.0f) ? power_w : 0.0f;
}

float PowerControlGetAuxPower(void)
{
    return chassis_aux_power;
}

void PowerControlSetRefereeFeedback(uint8_t referee_online, float referee_limit, float buffer_j,
                                    float measured_w, uint8_t cap_online, float dt)
{
    if (!power_pm_inited)
    {
        PowerManagerStateInit(&chassis_pm);
        power_pm_inited = 1;
    }

    /* 用户自定义功率曲线：返回负数表示不改 */
    if (power_limit_callback != NULL)
    {
        float v = power_limit_callback();

        if (v >= 0.0f)
            PowerManagerStateSetUserLimit(&chassis_pm, v);
    }

    PowerManagerStateUpdate(&chassis_pm, referee_online, referee_limit, buffer_j,
                            measured_w, cap_online, dt);
}

void PowerControlRegisterLimitCallback(float (*callback)(void))
{
    power_limit_callback = callback;
}

const PowerStatus_s *PowerControlGetStatus(void)
{
    return (const PowerStatus_s *)&chassis_power_status;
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
 * @todo  是否可以简化多圈角度的计算？
 * @brief 根据返回的can_instance对反馈报文进行解析
 *
 * @param _instance 收到数据的instance,通过遍历与所有电机进行对比以选择正确的实例
 */
static void DecodeDJIMotor(CANInstance *_instance)
{
    // 这里对can instance的id进行了强制转换,从而获得电机的instance实例地址
    // _instance指针指向的id是对应电机instance的地址,通过强制转换为电机instance的指针,再通过->运算符访问电机的成员motor_measure,最后取地址获得指针
    uint8_t *rxbuff = _instance->rx_buff;
    DJIMotorInstance *motor = (DJIMotorInstance *)_instance->id;
    DJI_Motor_Measure_s *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销

    DaemonReload(motor->daemon);
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];

    // 多圈角度计算,前提是假设两次采样间电机转过的角度小于180°,自己画个图就清楚计算过程了
    if (measure->ecd - measure->last_ecd > 4096)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -4096)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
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

    /* ---- 按电机类型装载功率模型 ----
     * 半舵的驱动轮是 M3508；如果以后有人把其它电机接到这个入口，
     * 这里会自动选对应的实测参数。 */
    if (idx < DJI_MOTOR_CNT)
    {
        if (instance->motor_type == GM6020)
            PowerMotorModelInitGm6020(&power_model[idx]);
        else
            PowerMotorModelInitM3508(&power_model[idx]);

        power_model_ptr[idx] = &power_model[idx];
        power_desired[idx] = 0.0f;
        power_speed_rpm[idx] = 0.0f;
        power_control_out[idx] = 0.0f;

        motor_offline_cnt[idx] = 0;
        motor_last_curr[idx] = 0.0f;
        motor_last_rpm[idx] = 0.0f;

        /* 第一次注册时就初始化能量环状态机（默认用户上限=100W） */
        if (!power_pm_inited)
        {
            PowerManagerStateInit(&chassis_pm);
            power_pm_inited = 1;
        }

        dji_motor_instance[idx++] = instance;
    }
    else
    {
        LOGERROR("[power_control] too many motors, increase DJI_MOTOR_CNT");
    }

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
    float limit, drive_budget, scale;
    uint8_t i;

    /* ---- 1. 串级 PID：算出每只电机的期望电流，并记录转子转速 ---- */
    for (i = 0; i < idx; ++i)
    {
        motor = dji_motor_instance[i];
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;

        pid_ref = motor_controller->pid_ref; // 保存设定值,防止在计算过程中被修改
        if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1;

        if ((motor_setting->close_loop_type & SPEED_LOOP) &&
            (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                pid_ref += *motor_controller->speed_feedforward_ptr;

            if (motor_setting->speed_feedback_source == OTHER_FEED)
                pid_measure = *motor_controller->other_speed_feedback_ptr;
            else // MOTOR_FEED
                pid_measure = measure->speed_aps / 6.0f; // 度每秒 → 转子 rpm

            pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
        }

        /* 电流前馈(物理效应补偿): S 曲线惯性 / 库仑 / 粘滞力矩
         * 注: dji_motor.c 一直支持它, 但 power_control.c 之前漏了这一段,
         *     导致绑定了 current_feedforward_ptr 也不生效。 */
        if (motor_setting->feedforward_flag & CURRENT_FEEDFORWARD)
            pid_ref += *motor_controller->current_feedforward_ptr;

        if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref *= -1;

        power_control_out[i] = pid_ref;
        power_desired[i] = pid_ref;
        power_speed_rpm[i] = measure->speed_aps / 6.0f;
    }

    /* ---- 2. 电机在线检查 + 掉线保持 ----
     * 电机掉线后 1s 内电调可能仍在执行最后一条指令，仍按最后有效反馈计功率，
     * 并从可分配预算里预先扣除；否则其余电机会把全部预算分走，实际总功率超限。 */
    uint8_t online_mask = 0;
    float fixed_power = 0.0f;

    for (i = 0; i < idx; ++i)
    {
        DJIMotorInstance *m = dji_motor_instance[i];
        uint8_t online = DaemonIsOnline(m->daemon) ? 1U : 0U;

        if (online)
        {
            motor_offline_cnt[i] = 0;
            motor_last_curr[i] = power_desired[i];
            motor_last_rpm[i] = power_speed_rpm[i];
            online_mask |= (uint8_t)(1U << i);
        }
        else
        {
            if (motor_offline_cnt[i] < 1000U)
                motor_offline_cnt[i]++;

            if (motor_offline_cnt[i] < 1000U)
                fixed_power += PowerMotorPredictPower(power_model_ptr[i],
                                                      motor_last_curr[i], motor_last_rpm[i]);

            power_desired[i] = 0.0f;
            power_control_out[i] = 0.0f;
        }
    }

    /* ---- 3. 功率预算 ----
     * 生效上限 × (1-安全裕度) → 扣转向 6020 估算功耗 → 扣掉线电机的固定功耗
     * → 剩下的才是驱动轮可用预算。 */
    limit = chassis_pm.max_power * (1.0f - PM_POWER_COMPENSATION_ALPHA);
    drive_budget = PowerAllocSteerBudget(limit,
                                         chassis_aux_power * PM_STEER_POWER_SCALE,
                                         PM_STEER_BUDGET_RATE);

    drive_budget -= fixed_power;
    if (drive_budget < 0.0f)
        drive_budget = 0.0f;

    /* 调试直通: 预算拉到无穷大 → 下面 PowerCalcUniformScale 必然返回 1.0,
     * 电流按 PID 期望原样下发, 不受限幅影响。 */
    if (power_control_bypass)
        drive_budget = 1.0e6f;

    /* ---- 4. 统一比例限幅 ----
     * 两只驱动轮乘同一个系数，电流比 = PID 期望比 → 轮速比不变 → 不产生额外横摆力矩。
     * 这是半舵"不打滑"的核心：功率限幅只改变加速度大小，不改变航向。 */
    scale = PowerCalcUniformScale(power_model_ptr, power_desired, power_speed_rpm, idx, drive_budget);

    if (scale < 1.0f)
    {
        for (i = 0; i < idx; ++i)
            power_control_out[i] = power_desired[i] * scale;
    }

    /* ---- 5. 单电机限幅 + 功率状态 ---- */
    {
        float sum_cmd = 0.0f;
        float eff_power = 0.0f;
        float est_power = 0.0f;

        for (i = 0; i < idx; ++i)
        {
            DJIMotorInstance *m = dji_motor_instance[i];
            float max_out = m->motor_controller.speed_PID.MaxOut;
            float fb_curr = m->measure.real_current;
            float fb_rpm = m->measure.speed_aps / 6.0f;
            float conv = power_model_ptr[i]->current_conversion;

            if (max_out <= 0.0f)
                max_out = 16384.0f;

            if (power_control_out[i] > max_out)
                power_control_out[i] = max_out;
            else if (power_control_out[i] < -max_out)
                power_control_out[i] = -max_out;

            sum_cmd += PowerMotorPredictPower(power_model_ptr[i], power_desired[i], power_speed_rpm[i]);
            est_power += PowerMotorPredictPower(power_model_ptr[i], fb_curr, fb_rpm);

            /* 机械输出功率 = K3·I·N（模型里的 τ·ω 项），用于算效率 */
            eff_power += power_model_ptr[i]->k3 * (fb_curr / conv) * fb_rpm;

            if (i < PM_MAX_MOTORS)
                chassis_power_debug_motor[i] =
                    PowerMotorPredictPower(power_model_ptr[i], power_control_out[i], power_speed_rpm[i]);
        }

        /* ---- 状态汇总（对应 ENTERPRIZE 的 PowerStatus） ---- */
        chassis_power_status.user_max_power = chassis_pm.user_max_power;
        chassis_power_status.max_power = chassis_pm.max_power;
        chassis_power_status.sum_cmd_power = sum_cmd;
        chassis_power_status.effective_power = eff_power;
        chassis_power_status.estimated_power = est_power;
        chassis_power_status.motor_online = online_mask;

        {
            float measured = chassis_pm.measured_power;

            if (measured > 1.0f)
            {
                float eff_ratio = eff_power / measured;

                if (eff_ratio > 1.0f)
                    eff_ratio = 1.0f;
                else if (eff_ratio < 0.0f)
                    eff_ratio = 0.0f;

                chassis_power_status.efficiency = eff_ratio;
                chassis_power_status.power_loss = measured - eff_power;
            }
            else
            {
                chassis_power_status.efficiency = 0.0f;
                chassis_power_status.power_loss = est_power - eff_power;
            }
        }

        chassis_power_status.error = chassis_pm.error;

        if (online_mask != (uint8_t)((idx >= 8) ? 0xFFU : ((1U << idx) - 1U)))
            chassis_power_status.error |= PM_ERR_MOTOR_DISCONNECT;

        chassis_power_predict_total = sum_cmd;
        chassis_power_effective = eff_power;
        chassis_power_estimated = est_power;
        chassis_power_loss = chassis_power_status.power_loss;
        chassis_power_efficiency = chassis_power_status.efficiency;
        chassis_power_error_flags = (float)chassis_power_status.error;
        chassis_power_buffer = chassis_pm.buffer_energy;
        chassis_power_user_limit = chassis_pm.user_max_power;
    }

    chassis_power_scale = scale;
    chassis_power_bypass = power_control_bypass ? 1.0f : 0.0f;
    chassis_power_budget = drive_budget;
    chassis_power_aux = chassis_aux_power;
    chassis_power_limit_now = chassis_pm.max_power;

    for (i = 0; i < idx; i++)
    {
        motor = dji_motor_instance[i];
        set = (int16_t)power_control_out[i];
        group = motor->sender_group;
        num = motor->message_num;
        sender_assignment[group].tx_buff[2 * num] = (uint8_t)(set >> 8);         // 低八位
        sender_assignment[group].tx_buff[2 * num + 1] = (uint8_t)(set & 0x00ff); // 高八位

        // 若该电机处于停止状态,直接将buff置零
        if (motor->stop_flag == MOTOR_STOP)
            memset(sender_assignment[group].tx_buff + 2 * num, 0, sizeof(uint16_t));
    }

    // 遍历flag,检查是否要发送这一帧报文
    for (size_t i = 0; i < 6; ++i)
    {
        if (sender_enable_flag[i])
        {
            CANTransmit(&sender_assignment[i], 1);
        }
    }
}
