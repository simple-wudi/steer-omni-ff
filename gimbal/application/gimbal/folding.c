#include "folding.h"
#include "bsp_dwt.h"
#include "dm4310.h"
#include "controller.h"
#include <math.h>

/* 数组下标：0=展开轴，1=小 Pitch；角度 rad，力矩 N·m。 */
volatile unsigned int dual_pitch_state, dual_pitch_fault;
/* 首次 CAN 失败现场，复位后清零；axis=0 大 Pitch，1 小 Pitch。 */
volatile unsigned int dual_pitch_fail_source, dual_pitch_fail_axis, dual_pitch_fail_state;
volatile unsigned int dual_pitch_can_error, dual_pitch_can_esr;
static void DualPitchRecordCanFailure(unsigned int source, unsigned int axis)
{
    if (dual_pitch_fail_source == 0)
    {
        dual_pitch_fail_source = source;
        dual_pitch_fail_axis = axis;
        dual_pitch_fail_state = dual_pitch_state;
        dual_pitch_can_error = HAL_CAN_GetError(&hcan2);
        dual_pitch_can_esr = hcan2.Instance->ESR;
    }
    dual_pitch_fault = 8;
}

volatile float dual_pitch_position[2], dual_pitch_torque[2];
/* 驱动原始反馈与机械角分开：用于核对电机重启后相差整圈的问题。 */
volatile float dual_pitch_raw_position[2];
volatile unsigned int dual_pitch_online[2], dual_pitch_motor_state[2];
volatile unsigned int dual_pitch_raw0[2];
volatile unsigned int dual_pitch_en_state[2]; // 0失能/1清故障/2使能中/3已使能
volatile float dual_pitch_manual_target_deg;
volatile float dual_pitch_manual_position_ref[2], dual_pitch_manual_angle_error[2];
volatile float dual_pitch_manual_speed_ref[2], dual_pitch_manual_velocity[2];
static DM4310MotorInstance *pitch_motor[2];
/* 仿照原 Pitch：角度环输出 rad/s，速度环输出 N·m；两轴分别配置。 */
static PIDInstance fold_angle_pid[2], fold_speed_pid[2];
static const struct
{
    PID_Init_Config_s angle_PID;
    PID_Init_Config_s speed_PID;
} fold_controller_config[2] = {
    {
        /* 大 Pitch（承重/展开轴）：角度 Kp 2.5→4.0 提高跟随，MaxOut 6.0；速度环加积分消稳态误差。 */
        .angle_PID = {.Kp = 4.0f, .Ki = 0, .Kd = 0,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                      .IntegralLimit = 0.1f, .MaxOut = 6.0f},
        .speed_PID = {.Kp = 0.5f, .Ki = 0.50f, .Kd = 0,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                      .IntegralLimit = 2.0f, .MaxOut = 3.5f},
    },
    {
        /* 小 Pitch：Kp 12 保持刚度；Ki 0.1→0.03 减小积分饱和导致的停手后过冲。 */
        .angle_PID = {.Kp = 12.0f, .Ki = 0.03f, .Kd = 0,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                      .IntegralLimit = 0.1f, .MaxOut = 3.0f},
        .speed_PID = {.Kp = 0.5f, .Ki = 0.3f, .Kd = 0,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                      .IntegralLimit = 1.0f, .MaxOut = 2.0f},
    },
};

static void DualPitchResetPID(unsigned int i)
{
    PID_Init_Config_s angle_config = fold_controller_config[i].angle_PID;
    PID_Init_Config_s speed_config = fold_controller_config[i].speed_PID;
    PIDInit(&fold_angle_pid[i], &angle_config);
    PIDInit(&fold_speed_pid[i], &speed_config);
}

static unsigned int manual_motor_running[2];
static float manual_position_ref[2], manual_start_position[2], manual_start_target[2];
static unsigned int manual_reference_valid[2];
static unsigned int work_stick_valid;
typedef struct
{
    unsigned int tx_id; // 电机接收命令的 CAN ID，Slave ID
    unsigned int rx_id; // 电机反馈 CAN ID，Master ID
    float min_angle;    // 电机侧最小允许角度，rad，待标定
    float max_angle;    // 电机侧最大允许角度，rad，待标定
    float joint_speed;  // 该轴参考爬升速度上限，rad/s
} PitchAxis_Config_s;

typedef struct
{
    PitchAxis_Config_s axis[2];       // 0=展开轴，1=瞄准小 Pitch
    unsigned int hardware_confirmed;  // 硬件参数确认：核实 ID、方向、关节标定后置 1
    unsigned int park_path_confirmed; // 避让路径确认：核实整个连杆运动路径后置 1
    unsigned int motor_confirmed;     // 电机协议确认：核实 MIT 模式与编码范围后置 1
    unsigned int calibration_mode;    // 零力矩标定模式：使能以获取反馈，不运行位置环
    float position_range;             // 电机位置编码正负范围，rad
    float velocity_range;             // 电机速度编码正负范围，rad/s
    float torque_range;               // 电机力矩编码正负范围，N·m
    float fold_stow;                  // 展开轴收回位置，电机侧 rad，待标定
    float fold_deploy;                // 展开轴完全展开位置，电机侧 rad，待标定
    float aim_start;                  // 同步展开时小 Pitch 起始位置，电机侧 rad
    float fold_arrival_min; // 大 Pitch 展开到位判定下限，rad
    float fold_arrival_max; // 大 Pitch 展开到位判定上限，rad
    float aim_arrival_min; // 小 Pitch 展开到位判定下限，rad
    float aim_arrival_max; // 小 Pitch 展开到位判定上限，rad
    float aim_work;                   // 完全展开后小 Pitch 工作位置，电机侧 rad
    float fold_hold_error;            // 工作时展开轴允许的位置偏差，rad，超出停止
    float arrival_tolerance;          // 关节到位角度容差，rad，也用于限位保护裕量
    float sequence_timeout_ms;        // 受监测运动阶段的超时上限，ms
} DualPitch_Config_s;

/* 沿用现有标定与限位；数组下标 0=展开轴，1=小 Pitch。 */
static const DualPitch_Config_s dual_pitch_config = {
    .axis =
        {
            {
                // 展开轴，大 Pitch
                .tx_id = 0x002, // 上位机 CAN ID
                .rx_id = 0x008, // 必须在上位机同步修改：避免与Yaw命令0x001冲突
                .min_angle = -4.00f,
                .max_angle = -1.21f,
                .joint_speed = 10.0f, // 大 pitch 行程长，单独给更高速度
            },
            {
                // 瞄准轴，小 Pitch
                .tx_id = 0x012, // 小 Pitch：上位机 CAN ID
                .rx_id = 0x009, // 小 Pitch：上位机 MASTER ID
                .min_angle = 0.83f,
                .max_angle = 2.91f,
                .joint_speed = 5.0f,
            },
        },
    .hardware_confirmed = 1,
    .park_path_confirmed = 1,
    .motor_confirmed = 1,
    .calibration_mode = 0,
    .position_range = 12.5f,
    .velocity_range = 30.0f,
    .torque_range = 10.0f,
    .fold_stow = -3.90f,
    .fold_deploy = -1.25f,      /* 展开目标往展开方向扩（原 -1.37） */
    .fold_arrival_min = -1.30f,
    .fold_arrival_max = -1.22f,
    .aim_start = 1.044f,
    .aim_work = 2.50f,          /* 展开目标往展开方向扩（原 2.14） */
    .aim_arrival_min = 2.45f,
    .aim_arrival_max = 2.55f,
    .fold_hold_error = 0.10f,
    .arrival_tolerance = 0.01f,
    .sequence_timeout_ms = 15000.0f,
};
/* 参考角度限幅。当前 PID 输出限幅为速度环 MaxOut 与驱动 torque_limit。 */
static float LimitValue(float value, float minimum, float maximum)
{
    if (value > maximum)
        value = maximum;
    if (value < minimum)
        value = minimum;
    return value;
}

/* 断电后驱动可能丢失累计圈数。只接受落入机械范围的唯一等效角，
 * 不清零编码器、不扩大限位、不把越界角强行夹到边界。
 * 每周期统一到同一机械区间，跨 +/-pi 时也保持机械角连续。
 */
static unsigned int FoldingMapPosition(unsigned int axis, float raw, float *position)
{
    const float turn = 6.28318530718f;
    const PitchAxis_Config_s *cfg = &dual_pitch_config.axis[axis];
    if (!position || !isfinite(raw) || !isfinite(cfg->min_angle) ||
        !isfinite(cfg->max_angle) || cfg->max_angle <= cfg->min_angle ||
        cfg->max_angle - cfg->min_angle >= turn)
        return 0;
    float middle = 0.5f * (cfg->min_angle + cfg->max_angle);
    float mapped = raw + roundf((middle - raw) / turn) * turn;
    if (!isfinite(mapped) || mapped < cfg->min_angle || mapped > cfg->max_angle)
        return 0;
    *position = mapped;
    return 1;
}

/* 未标定或 ID/限位不合法时，禁止启动。 */
static unsigned int DualPitchConfigIsValid(void)
{
    const DualPitch_Config_s *cfg = &dual_pitch_config;
    if (cfg->calibration_mode)
    {
        if (!isfinite(cfg->position_range) || cfg->position_range <= 0 ||
            !isfinite(cfg->velocity_range) || cfg->velocity_range <= 0 ||
            !isfinite(cfg->torque_range) || cfg->torque_range <= 0)
            return 0;
        for (unsigned int i = 0; i < 2; i++)
            if (cfg->axis[i].tx_id < 1 || cfg->axis[i].tx_id > 0x7ff ||
                cfg->axis[i].rx_id > 0x7ff || cfg->axis[i].tx_id == cfg->axis[i].rx_id)
                return 0;
        return 1;
    }
    if (!cfg->hardware_confirmed || !cfg->park_path_confirmed || !cfg->motor_confirmed)
        return 0;
    if (!isfinite(cfg->position_range) || cfg->position_range <= 0 || !isfinite(cfg->velocity_range) ||
        cfg->velocity_range <= 0 || !isfinite(cfg->torque_range) || cfg->torque_range <= 0)
        return 0;
    if (cfg->axis[0].tx_id == cfg->axis[1].tx_id || cfg->axis[0].rx_id == cfg->axis[1].rx_id)
        return 0;
    for (unsigned int i = 0; i < 2; i++)
    {
        const PitchAxis_Config_s *axis = &cfg->axis[i];
        if (axis->tx_id == 0x001 || axis->tx_id == 0x000 ||
            axis->rx_id == 0x001 || axis->rx_id == 0x000)
            return 0; // 云台CAN1上的Yaw命令/反馈ID不可重用。
        if (axis->tx_id < 1 || axis->tx_id > 0x7ff || axis->rx_id > 0x7ff || axis->rx_id == 0x350 ||
            axis->rx_id == 0x351 || axis->tx_id == cfg->axis[0].rx_id || axis->tx_id == cfg->axis[1].rx_id)
            return 0;
        if (!isfinite(axis->min_angle) || !isfinite(axis->max_angle) || axis->min_angle >= axis->max_angle ||
            axis->max_angle - axis->min_angle >= 6.28318530718f ||
            axis->min_angle < -cfg->position_range || axis->max_angle > cfg->position_range)
            return 0;
    }
    return isfinite(cfg->fold_stow) && isfinite(cfg->fold_deploy) &&
           cfg->fold_stow >= cfg->axis[0].min_angle && cfg->fold_stow <= cfg->axis[0].max_angle &&
           cfg->fold_deploy >= cfg->axis[0].min_angle && cfg->fold_deploy <= cfg->axis[0].max_angle &&
           isfinite(cfg->fold_arrival_min) && isfinite(cfg->fold_arrival_max) &&
           cfg->fold_arrival_min <= cfg->fold_deploy && cfg->fold_deploy <= cfg->fold_arrival_max &&
           cfg->fold_arrival_min >= cfg->axis[0].min_angle &&
           cfg->fold_arrival_max <= cfg->axis[0].max_angle &&
           isfinite(cfg->aim_arrival_min) && isfinite(cfg->aim_arrival_max) &&
           cfg->aim_arrival_min <= cfg->aim_work && cfg->aim_work <= cfg->aim_arrival_max &&
           cfg->aim_arrival_min >= cfg->axis[1].min_angle &&
           cfg->aim_arrival_max <= cfg->axis[1].max_angle &&
           isfinite(cfg->aim_start) && isfinite(cfg->aim_work) &&
           cfg->aim_start >= cfg->axis[1].min_angle && cfg->aim_start <= cfg->axis[1].max_angle &&
           cfg->aim_work >= cfg->axis[1].min_angle && cfg->aim_work <= cfg->axis[1].max_angle &&
           isfinite(cfg->arrival_tolerance) && cfg->arrival_tolerance > 0 &&
           isfinite(cfg->fold_hold_error) && cfg->fold_hold_error > cfg->arrival_tolerance &&
           isfinite(cfg->sequence_timeout_ms) && cfg->sequence_timeout_ms > 0 &&
           isfinite(cfg->axis[0].joint_speed) && cfg->axis[0].joint_speed > 0 &&
           isfinite(cfg->axis[1].joint_speed) && cfg->axis[1].joint_speed > 0;
}

void DualPitchInit(void)
{
    const DualPitch_Config_s *cfg = &dual_pitch_config;
    if (!DualPitchConfigIsValid())
    {
        dual_pitch_fault = 1;
        return;
    }
    for (unsigned int i = 0; i < 2; i++)
    {
        DM4310Motor_Init_Config_s motor_config = {
            .can_init_config = {.can_handle = &hcan2,
                                .tx_id = cfg->axis[i].tx_id,
                               .rx_id = cfg->axis[i].rx_id},
            .position_range = cfg->position_range,
            .velocity_range = cfg->velocity_range,
            .torque_range = cfg->torque_range,
            .torque_limit = fold_controller_config[i].speed_PID.MaxOut,
        };
        DualPitchResetPID(i);
        pitch_motor[i] = DM4310MotorInit(&motor_config);
        if (!pitch_motor[i])
        {
            DualPitchRecordCanFailure(1, i);
            return;
        }
    }
}

/* 显式使能状态机：DISABLED → (CLEARING 0xFB) → (ENABLING 0xFC) → ENABLED。
 * 清故障与使能分在不同周期，每步凭反馈确认，避免 0xFB/0xFC 连发导致的间歇失败。 */
typedef enum
{
    EN_DISABLED = 0,
    EN_CLEARING,
    EN_ENABLING,
    EN_ENABLED
} EnableState_e;
static EnableState_e enable_state[2];
static float enable_state_ms[2];

static unsigned int DM4310EnableStep(unsigned int i, const DM4310Motor_Measure_s *fb, float now)
{
    if (!pitch_motor[i])
        return 0;

    switch (enable_state[i])
    {
    case EN_DISABLED:
        if (fb->online && fb->state > 1)
        {
            DM4310MotorClearFault(pitch_motor[i]);
            enable_state[i] = EN_CLEARING;
        }
        else
        {
            DM4310MotorEnable(pitch_motor[i]);
            enable_state[i] = EN_ENABLING;
        }
        enable_state_ms[i] = now;
        break;

    case EN_CLEARING:
        if (!fb->online)
        {
            enable_state[i] = EN_DISABLED;
            enable_state_ms[i] = now;
        }
        else if (fb->state == 0)
        {
            /* 故障已清到“失能”，下一周期再发使能（与清故障隔开） */
            enable_state[i] = EN_DISABLED;
            enable_state_ms[i] = now;
        }
        else if (now - enable_state_ms[i] >= 200.0f)
        {
            DM4310MotorClearFault(pitch_motor[i]);
            enable_state_ms[i] = now;
        }
        break;

    case EN_ENABLING:
        if (fb->online && fb->state == 1)
        {
            enable_state[i] = EN_ENABLED;
        }
        else if (now - enable_state_ms[i] >= 200.0f)
        {
            enable_state[i] = (fb->online && fb->state > 1) ? EN_CLEARING : EN_DISABLED;
            enable_state_ms[i] = now;
        }
        break;

    case EN_ENABLED:
        if (!fb->online || fb->state != 1)
        {
            enable_state[i] = EN_DISABLED;
            enable_state_ms[i] = now;
        }
        break;
    }
    return enable_state[i] == EN_ENABLED;
}

/* 临时遥控调试：不运行展开/折叠状态机；各轴只在收到有效 CAN 反馈后独立使能。 */
unsigned int DualPitchManualTask(float target, unsigned int enabled, unsigned int request)
{
    DM4310Motor_Measure_s feedback[2] = {0};
    unsigned int aim_ready = 0;
    dual_pitch_manual_target_deg = target;

    if (!enabled || !isfinite(target))
    {
        for (unsigned int i = 0; i < 2; ++i)
        {
            if (pitch_motor[i] && enable_state[i] != EN_DISABLED)
            {
                DM4310MotorStop(pitch_motor[i]);
                enable_state[i] = EN_DISABLED;
            }
            manual_motor_running[i] = 0;
            manual_reference_valid[i] = 0;
            dual_pitch_torque[i] = 0;
        }
        work_stick_valid = 0;
        return 0;
    }
    if (request != DUAL_DEPLOY)
        work_stick_valid = 0;

    for (unsigned int i = 0; i < 2; ++i)
    {
        DM4310MotorGetFeedback(pitch_motor[i], &feedback[i]);
        dual_pitch_online[i] = feedback[i].online;
        dual_pitch_motor_state[i] = feedback[i].state;
        dual_pitch_raw0[i] = feedback[i].raw0;
        float now = DWT_GetTimeline_ms();

        /* 显式使能状态机：清故障(0xFB)与使能(0xFC)分在不同周期，每步凭反馈确认。 */
        unsigned int motor_enabled = DM4310EnableStep(i, &feedback[i], now);
        dual_pitch_en_state[i] = (unsigned int)enable_state[i];

        if (!motor_enabled || !pitch_motor[i] || !feedback[i].online ||
            !isfinite(feedback[i].position) || !isfinite(feedback[i].velocity) ||
            feedback[i].temperature >= 60)
        {
            if (manual_motor_running[i] && pitch_motor[i])
                DM4310MotorStop(pitch_motor[i]);
            manual_motor_running[i] = 0;
            manual_reference_valid[i] = 0;
            dual_pitch_torque[i] = 0;
            continue;
        }

        /* 原始编码器可能差整圈（如收起后 +2.4），先映射到机械范围，避免 ref/position 差 2π 把电机顶死。 */
        dual_pitch_raw_position[i] = feedback[i].position;
        if (feedback[i].count)
        {
            float mechanical;
            if (FoldingMapPosition(i, feedback[i].position, &mechanical))
                feedback[i].position = mechanical;
            else
                dual_pitch_fault = 6;
        }
        dual_pitch_position[i] = feedback[i].position;
        dual_pitch_manual_velocity[i] = feedback[i].velocity;
        dual_pitch_online[i] = 1;
        dual_pitch_motor_state[i] = feedback[i].state;

        if (!manual_reference_valid[i])
        {
            DualPitchResetPID(i);
            manual_start_position[i] = feedback[i].position;
            manual_position_ref[i] = feedback[i].position;
            manual_start_target[i] = target;
            manual_reference_valid[i] = 1;
        }
        /* 折叠（B）：request=1 展开 / 2 收起 / 0 中档=保持当前位置（不新发动作、也不失能）。 */
        if (i == 1 && request == DUAL_DEPLOY &&
            (work_stick_valid || fabsf(feedback[i].position - dual_pitch_config.aim_work) < 0.25f))
        {
            if (!work_stick_valid)
            {
                manual_start_position[1] = feedback[i].position;
                manual_start_target[1] = target;
                work_stick_valid = 1;
            }
            manual_position_ref[i] = manual_start_position[1] +
                (target - manual_start_target[1]) * 0.01745329252f;
        }
        else if (request != DUAL_STOP)
        {
            float goal = (request == DUAL_DEPLOY)
                             ? (i == 0 ? dual_pitch_config.fold_deploy : dual_pitch_config.aim_work)
                             : (i == 0 ? dual_pitch_config.fold_stow : dual_pitch_config.aim_start);
            float diff = goal - manual_position_ref[i];
            /* 梯形/S 曲线：远距离用 joint_speed 快速逼近，接近目标按 sqrt 减速（减速度 ~4 rad/s²），
             * 避免高速冲过头，让电机平稳落到目标。 */
            float speed = dual_pitch_config.axis[i].joint_speed;
            float decel_speed = sqrtf(2.0f * 4.0f * fabsf(diff));
            if (decel_speed < speed)
                speed = decel_speed;
            float step = speed * 0.005f;
            if (diff > step)
                manual_position_ref[i] += step;
            else if (diff < -step)
                manual_position_ref[i] -= step;
            else
                manual_position_ref[i] = goal;
        }
        /* request == DUAL_STOP（中档）：manual_position_ref 保持不变，P 环维持当前位置 */
        manual_position_ref[i] = LimitValue(manual_position_ref[i],
                                            dual_pitch_config.axis[i].min_angle,
                                            dual_pitch_config.axis[i].max_angle);

        dual_pitch_manual_position_ref[i] = manual_position_ref[i];
        dual_pitch_manual_angle_error[i] = manual_position_ref[i] - feedback[i].position;
        dual_pitch_manual_speed_ref[i] = PIDCalculate(&fold_angle_pid[i], feedback[i].position,
                                                       manual_position_ref[i]);
        dual_pitch_torque[i] = PIDCalculate(&fold_speed_pid[i], feedback[i].velocity,
                                            dual_pitch_manual_speed_ref[i]);
        if (!isfinite(dual_pitch_torque[i]))
        {
            dual_pitch_torque[i] = 0;
            continue;
        }
        if (!DM4310MotorSetTorque(pitch_motor[i], dual_pitch_torque[i]))
            DualPitchRecordCanFailure(7, i);
        manual_motor_running[i] = 1;
        if (i == 1)
            aim_ready = 1;
    }
    return aim_ready;
}
