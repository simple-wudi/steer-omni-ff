#include "chassis.h"
#include "chassis_swerve.h" /* 半舵底盘落地层(仅 CHASSIS_TYPE==2 时被调用) */
#include "robot_def.h"
#include "power_control.h"
#include "power_manager.h"
#include "n630.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)

#if CHASSIS_TYPE != 2
#if CHASSIS_USE_N630_VESC
static N630MotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#else
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#endif
#endif /* CHASSIS_TYPE != 2 */

#ifdef CHASSIS_BOARD
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm;
attitude_t *Chassis_IMU_data;
#endif

#ifdef ONE_BOARD
static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
#endif

static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
static Chassis_Upload_Data_s chassis_feedback_data;
static PIDInstance buffer_PID;
static referee_info_t *referee_data;
static Referee_Interactive_info_t ui_data;
static SuperCapInstance *cap;
static float chassis_vx, chassis_vy;
static float vt_lf, vt_rf, vt_lb, vt_rb;
static float target_lf, now_lf, output_lf;

// Standalone debug symbols for VarScope.
volatile float chassis_debug_recv_vx;
volatile float chassis_debug_recv_vy;
volatile float chassis_debug_recv_offset_angle;
volatile float chassis_debug_recv_wz;
volatile float chassis_debug_wz;
volatile float chassis_debug_cos_theta;
volatile float chassis_debug_sin_theta;
volatile float chassis_debug_vx;
volatile float chassis_debug_vy;
volatile float chassis_debug_vt_lf;
volatile float chassis_debug_vt_rf;
volatile float chassis_debug_vt_lb;
volatile float chassis_debug_vt_rb;
volatile float chassis_debug_motor_ref_lf;
volatile float chassis_debug_motor_ref_rf;
volatile float chassis_debug_motor_ref_lb;
volatile float chassis_debug_motor_ref_rb;
volatile float chassis_debug_motor_speed_lf;
volatile float chassis_debug_motor_speed_rf;
volatile float chassis_debug_motor_speed_lb;
volatile float chassis_debug_motor_speed_rb;

/* ---------------- 小陀螺观测(VarScope 直接添加下面这几个变量) ---------------- */
volatile float spin_dbg_target;    // 目标车体角速度 deg/s
volatile float spin_dbg_actual;    // 实测车体角速度 deg/s(由四轮转速推算)
volatile float spin_dbg_err;       // 跟踪误差 deg/s = target - actual
volatile float spin_dbg_wheel_lf;  // 左前轮实测转速 deg/s(转子)
volatile float spin_dbg_ref_lf;    // 左前轮目标转速 rpm(转子)
volatile float spin_dbg_current;   // 左前轮实测电流 A
volatile float spin_dbg_iout;      // 左前轮速度环积分项(标定摩擦前馈用)

#if CHASSIS_TYPE != 2
/* 转子deg/s -> 车体deg/s 的换算系数: 1/(减速比 × 轮心半径/轮半径) = 1/42 */
#define SPIN_APS_TO_DEG (REDUCTION_RATIO_WHEEL * (float)WHEEL_DIST_TO_CENTER / (float)RADIUS_WHEEL)

static void UpdateChassisDebugData()
{
    chassis_debug_wz = chassis_cmd_recv.wz;
    chassis_debug_cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_debug_sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_debug_vx = chassis_vx;
    chassis_debug_vy = chassis_vy;
    chassis_debug_vt_lf = vt_lf;
    chassis_debug_vt_rf = vt_rf;
    chassis_debug_vt_lb = vt_lb;
    chassis_debug_vt_rb = vt_rb;
    chassis_debug_motor_ref_lf = motor_lf->motor_controller.pid_ref;
    chassis_debug_motor_ref_rf = motor_rf->motor_controller.pid_ref;
    chassis_debug_motor_ref_lb = motor_lb->motor_controller.pid_ref;
    chassis_debug_motor_ref_rb = motor_rb->motor_controller.pid_ref;
    chassis_debug_motor_speed_lf = motor_lf->measure.speed_aps;
    chassis_debug_motor_speed_rf = motor_rf->measure.speed_aps;
    chassis_debug_motor_speed_lb = motor_lb->measure.speed_aps;
    chassis_debug_motor_speed_rb = motor_rb->measure.speed_aps;
}

static float OutputShaftSpeedToMotorRef(float output_shaft_speed)
{
#if CHASSIS_USE_N630_VESC
    return output_shaft_speed * REDUCTION_RATIO_WHEEL * RAD_2_DEGREE;
#else
    return output_shaft_speed * REDUCTION_RATIO_WHEEL / RPM_2_RAD_PER_SEC;
#endif
}

static float MotorSpeedToOutputShaftSpeed(float motor_speed_deg_per_sec)
{
    return motor_speed_deg_per_sec * DEGREE_2_RAD / REDUCTION_RATIO_WHEEL;
}

#endif /* CHASSIS_TYPE != 2: 以上是全向轮/麦轮专用的换算与调试函数 */

void ChassisInit()
{
#if CHASSIS_TYPE == 2
    ChassisSwerveInit(); /* 半舵: 2 只转向 6020(id5/6) + 2 只驱动 3508(id1/2) */
#else
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.0f,
                .Ki = 1.5f,
                .Kd = 0.0f,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3f,
            },
        },
        .controller_setting_init_config = {
#if CHASSIS_USE_N630_VESC
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
#else
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
#endif
        },
#if CHASSIS_USE_N630_VESC
        .motor_type = N630,
#else
        .motor_type = M3508,
#endif
    };

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;

#if CHASSIS_USE_N630_VESC
    motor_lf = N630MotorInit(&chassis_motor_config);
#else
    motor_lf = PowerControlInit(&chassis_motor_config);

#endif

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
#if CHASSIS_USE_N630_VESC
    motor_rf = N630MotorInit(&chassis_motor_config);
#else
    motor_rf = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
#if CHASSIS_USE_N630_VESC
    motor_lb = N630MotorInit(&chassis_motor_config);
#else
    motor_lb = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
#if CHASSIS_USE_N630_VESC
    motor_rb = N630MotorInit(&chassis_motor_config);
#else
    motor_rb = PowerControlInit(&chassis_motor_config);
#endif

#endif /* CHASSIS_TYPE == 2 */

    referee_data = UITaskInit(&huart6, &ui_data);

    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf);

    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302,
            .rx_id = 0x301,
        },
    };
    cap = SuperCapInit(&cap_conf);

#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init();
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf);
#endif

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

#if CHASSIS_TYPE != 2
#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)

static void MecanumCalculate()
{
    vt_lf = (-chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER) / RADIUS_WHEEL;
    vt_rf = (-chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER) / RADIUS_WHEEL;
    vt_lb = (chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER) / RADIUS_WHEEL;
    vt_rb = (chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER) / RADIUS_WHEEL;
}


static void OmniCalculate()
{
    vt_lf = (-sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_rf = (-sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_lb = (sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_rb = (sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
}


static void LimitChassisOutput()
{
#if CHASSIS_USE_N630_VESC
    N630MotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    N630MotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    N630MotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    N630MotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#else
    DJIMotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    DJIMotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    DJIMotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    DJIMotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#endif
}

static void EstimateSpeed()
{
}
#endif /* CHASSIS_TYPE != 2 */

/* ---------------- 功率反馈: 裁判系统 → 底盘功率上限 ---------------- */
volatile float chassis_dbg_ref_online;      /* 裁判链路在线 0/1 */
volatile float chassis_dbg_ref_limit;       /* 裁判下发的底盘功率上限 W */
volatile float chassis_dbg_ref_buffer;      /* 缓冲能量 J */
volatile float chassis_dbg_ref_power;       /* 裁判测得的底盘实时功率 W */
volatile float chassis_dbg_power_cmd_limit; /* 本拍实际下发给功率模块的上限 W */

/**
 * @brief 根据裁判系统反馈更新底盘功率上限
 *
 * @details
 *   哨兵 2026 规则底盘功率上限 100W，裁判在线时应以下发的 chassis_power_limit 为准；
 *   断连时回退到 PM_CHASSIS_POWER_LIMIT_W（同样是 100W），而不是继续用最后一帧的
 *   陈旧数据，避免裁判掉线后底盘还按旧等级跑。
 *
 *   ⚠ 不要用 PowerHeatData.chassis_power 去反推上限：那是 10Hz 的实测功率，
 *     静止时接近 0，用它判断"在线"会把正常静止误判成断连。
 *
 *   缓冲能量（buffer_energy）接入能量环：缓冲低于 50J 时自动降额（最低 80W），
 *   高于 50J 时保持裁判上限；若上层用 SetPowerLimit() 把目标设得更高（例如 120W），
 *   缓冲充足时会真的放行，形成"爆发模式"。
 */
static void UpdatePowerFeedback(void)
{
    uint8_t online = 0;
    float limit = PM_CHASSIS_POWER_LIMIT_W;
    float buffer = 0.0f;
    float measured = 0.0f;
    float dt;
    static uint32_t dt_cnt;

    chassis_dbg_ref_online = 0.0f;
    chassis_dbg_ref_limit = 0.0f;
    chassis_dbg_ref_buffer = 0.0f;
    chassis_dbg_ref_power = 0.0f;

    if (referee_data != NULL && RefereeIsOnline())
    {
        float ref_limit = (float)referee_data->GameRobotState.chassis_power_limit;

        online = 1;
        limit = ref_limit;
        buffer = (float)referee_data->PowerHeatData.buffer_energy;
        measured = (float)referee_data->PowerHeatData.chassis_power;

        chassis_dbg_ref_online = 1.0f;
        chassis_dbg_ref_limit = ref_limit;
        chassis_dbg_ref_buffer = buffer;
        chassis_dbg_ref_power = measured;
    }

    /* 真实周期：ChassisTask 是 200Hz，但被拖慢时能量环的 D 项会失真 */
    dt = DWT_GetDeltaT(&dt_cnt);
    if (dt <= 0.0f || dt > 0.1f)
        dt = 0.005f;

    /* 喂给功率模块：裁判反馈 + 能量环 + 错误状态机
     * cap_online 恒 0（本车未装超级电容），状态机会据此走"无电容"分支 */
    PowerControlSetRefereeFeedback(online, limit, buffer, measured, 0, dt);

    /* 实际生效上限由能量环决定，这里只做观测 */
    chassis_dbg_power_cmd_limit = GetPowerLimit();
}

void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif

    chassis_debug_recv_vx = chassis_cmd_recv.vx;
    chassis_debug_recv_vy = chassis_cmd_recv.vy;
    chassis_debug_recv_offset_angle = chassis_cmd_recv.offset_angle;
    chassis_debug_recv_wz = chassis_cmd_recv.wz;

    /* 每拍更新功率上限：裁判在线取裁判下发值（哨兵 100W），断连回退固定值 */
    UpdatePowerFeedback();

#if CHASSIS_TYPE == 2
    /* ===== 半舵分支 =====
     * 解算 + 电机参考值都在 chassis_swerve.c 里, 这里只把指令递过去。 */
    ChassisSwerveUpdate(&chassis_cmd_recv);
#else
    //SetPowerLimit(referee_data->GameRobotState.chassis_power_limit);

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {

#if CHASSIS_USE_N630_VESC
        N630MotorEnable(motor_lf);
        N630MotorEnable(motor_rf);
        N630MotorEnable(motor_lb);
        N630MotorEnable(motor_rb);
#else
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
#endif
    }

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = -1.5f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        break;
    case CHASSIS_ROTATE:
        chassis_cmd_recv.wz = 400;
        break;
    default:
        break;
    }

    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta;
    chassis_vy = -chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
   

#if CHASSIS_TYPE
    MecanumCalculate();
#else
    OmniCalculate();
#endif

    target_lf = vt_lf;
    now_lf = MotorSpeedToOutputShaftSpeed(motor_lf->measure.speed_aps);
    LimitChassisOutput();

    /* ---------------- 小陀螺观测 ---------------- */
    spin_dbg_ref_lf   = motor_lf->motor_controller.pid_ref; // 目标 rpm
    spin_dbg_wheel_lf = motor_lf->measure.speed_aps;        // 实际 deg/s
    /* 全向轮解算中四轮的平移分量正负相消,求平均后只剩旋转分量 */
    spin_dbg_actual = (motor_lf->measure.speed_aps +
                       motor_rf->measure.speed_aps +
                       motor_lb->measure.speed_aps +
                       motor_rb->measure.speed_aps) * 0.25f / SPIN_APS_TO_DEG;
    spin_dbg_target = chassis_cmd_recv.wz;
    spin_dbg_err    = spin_dbg_target - spin_dbg_actual;
    spin_dbg_current = motor_lf->measure.real_current;              // A
    spin_dbg_iout    = motor_lf->motor_controller.speed_PID.Iout;   // 积分项

    UpdateChassisDebugData();
    EstimateSpeed();
    output_lf = motor_lf->motor_controller.speed_PID.Output;
#endif /* CHASSIS_TYPE == 2 */

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif
}
