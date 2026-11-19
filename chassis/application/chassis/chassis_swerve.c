/**
 * @file    chassis_swerve.c
 * @brief   半舵底盘落地层实现
 *
 * 电机分配(本文件唯一决定的地方):
 *   转向 6020 x2 : CAN1, id 5 / 6
 *                  发 0x1FE(电流控制, ±16384 = ±3A), 收 0x209 / 0x20A
 *                  ⚠ 必须用 DJIMotorInit(): dji_motor.c 里 6020 的 5~8 号分组
 *                    发的是 0x1FE, 是对的; 而 power_control.c 里发 0x2FF, 是错的,
 *                    并且那边内部的数组写死 4 个, 多注册电机就会越界。
 *   驱动 3508 x2 : CAN1, id 1 / 2
 *                  发 0x200, 收 0x201 / 0x202
 *                  用 PowerControlInit(): 顺带保留功率限制, 2 只不会越界。
 *
 * ★ 如果你的转向电机不是 ID 5/6(比如沿用常大那边的 1/2), 只改下面 4 个宏:
 *   - ID 1~4 的 6020 会走 0x1FF(电压控制, ±25000 对应 ±24V), 反馈是 0x205~0x208;
 *   - ID 5~8 的 6020 会走 0x1FE(电流控制, ±16384 对应 ±3A), 反馈是 0x209~0x20C;
 *   两种方式"每 1 个计数对应的力矩"差约 5 倍, 所以换 ID 之后 PID 增益要重调!
 *
 * 单位: 转向环里 FF-s 的速度反馈是 deg/s(不是 rpm), 所以角度环输出也必须是 deg/s。
 */
#include "chassis_swerve.h"
#include "steering.h"

#include "dji_motor.h"
#include "power_control.h"
#include "power_manager.h"
#include "chassis_feedforward.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

/* ---- 前馈用单位换算 ----
 * 前馈模块工作在【输出轴 rad/s】; steering 输出的是【转子 rpm】。
 * gear_ratio = SWERVE_GEAR_RATIO(19.2032)
 */
#define SWERVE_RPM2OUT   (0.10471976f / SWERVE_GEAR_RATIO) /* rpm -> 输出轴 rad/s */
#define SWERVE_OUT2RPM   (1.0f / SWERVE_RPM2OUT)           /* 输出轴 rad/s -> rpm */

/* 舵角误差超过该值时冻结前馈规划(含 ±180° 翻轮过程) */
#define SWERVE_FF_ERR_GATE_DEG  (10.0f)

/* ---- 电机 ID(与电调/拨码实际设置一致, 改这里就够了) ---- */
#define SWERVE_STEER_TX_ID0 5
#define SWERVE_STEER_TX_ID1 6
#define SWERVE_DRIVE_TX_ID0 1
#define SWERVE_DRIVE_TX_ID1 2

/* ================================================================== */
/*                           调试变量                                  */
/* ================================================================== */
/* 全部是 volatile 标量, 方便 VarScope / 调试器直接加名字看 */

/* ★ 临时小陀螺指令: 单位 rad/s, 正 = 俯视逆时针。上电默认 1.5(约 86 度/秒)。
 *   调车时直接用调试器改这个数, 不用重新编译。改成 0 就不转。 */
volatile float swerve_spin_w_radps = 1.5f;

/* ★★ 台架测试开关(没有云台板时用) ★★
 * 0 = 正常: 按表间通信收到的 chassis_mode 决定(没有云台板时永远是 0=零力, 车不会动)
 * 1 = 台架: 忽略指令, 强制按 swerve_bench_w_radps 自旋
 * 单独烧底盘板调试舵角/轮向时, 在调试器里把它置 1 即可。默认 0, 不影响整车。
 * ⚠ 置 1 之前一定要把车架空, 否则轮子会直接带着车走。 */
volatile uint8_t swerve_bench_enable  = 0;
volatile float   swerve_bench_w_radps = 0.8f;

volatile float swerve_dbg_w_cmd;      /* 这一拍实际用的自旋角速度 rad/s */
volatile float swerve_dbg_ang_tgt0;   /* 轮0 目标舵角 deg */
volatile float swerve_dbg_ang_tgt1;   /* 轮1 目标舵角 deg */
volatile float swerve_dbg_ang_meas0;  /* 轮0 实测舵角 deg */
volatile float swerve_dbg_ang_meas1;  /* 轮1 实测舵角 deg */
volatile float swerve_dbg_err0;       /* 轮0 舵向误差 deg */
volatile float swerve_dbg_err1;       /* 轮1 舵向误差 deg */
volatile float swerve_dbg_rpm_tgt0;   /* 轮0 驱动目标 rpm */
volatile float swerve_dbg_rpm_tgt1;   /* 轮1 驱动目标 rpm */
volatile float swerve_dbg_rpm_fb0;    /* 轮0 驱动实测 rpm */
volatile float swerve_dbg_rpm_fb1;    /* 轮1 驱动实测 rpm */
volatile float swerve_dbg_flip0;      /* 轮0 是否走了反向解 0/1 */
volatile float swerve_dbg_flip1;      /* 轮1 是否走了反向解 0/1 */
volatile float swerve_dbg_steer_power; /* 转向 6020 估算功耗 W(会从底盘功率预算中扣除) */

/* ================================================================== */
/*                           内部变量                                  */
/* ================================================================== */

static DJIMotorInstance *swerve_steer[STEERING_MODULE_CNT]; /* 转向 6020 */
static DJIMotorInstance *swerve_drive[STEERING_MODULE_CNT]; /* 驱动 3508 */

static Steering_Out_s s_out;      /* 最近一拍的解算结果(调试用) */
static uint32_t       s_dt_cnt;   /* DWT 算 dt 用 */
static PowerMotorModel_s s_steer_model; /* GM6020 功率模型(304 实测参数), 只用于估算功耗 */

/* ------------------------------------------------------------------ */

/**
 * @brief 估算转向 6020 的功耗并上报给功率控制模块
 *
 * @details
 *   半舵的 2 只 6020 走 DJIMotorControl()，不在 power_control.c 的限幅范围里，
 *   但它们顶角时确实消耗功率（小陀螺、原地转向时尤其明显）。
 *   这里用 304 战队的 GM6020 实测模型，按"反馈电流 × 反馈转速"估算，
 *   再交给 PowerControlSetAuxPower() 从底盘总预算中扣除。
 *
 *   只"记账"、不"限幅"：舵向是位置环，直接砍电流会让舵角跟不上，
 *   而且舵向功率本来就小于驱动，扣预算已经足够安全。
 */
static void SwerveUpdateAuxPower(void)
{
    float power = 0.0f;
    uint8_t i;

    for (i = 0; i < STEERING_MODULE_CNT; i++)
    {
        power += PowerMotorPredictPower(&s_steer_model,
                                        swerve_steer[i]->measure.real_current,
                                        swerve_steer[i]->measure.speed_aps / 6.0f);
    }

    if (power < 0.0f)
        power = 0.0f;

    swerve_dbg_steer_power = power;
    PowerControlSetAuxPower(power);
}

/* ------------------------------------------------------------------ */
static float SwerveClampW(float w)
{
    if (w >  SWERVE_SPIN_W_MAX_RADPS) return  SWERVE_SPIN_W_MAX_RADPS;
    if (w < -SWERVE_SPIN_W_MAX_RADPS) return -SWERVE_SPIN_W_MAX_RADPS;
    return w;
}

static void SwerveDebugUpdate(float w_cmd)
{
    swerve_dbg_w_cmd     = w_cmd;
    swerve_dbg_ang_tgt0  = s_out.target_ang[0];
    swerve_dbg_ang_tgt1  = s_out.target_ang[1];
    swerve_dbg_ang_meas0 = s_out.meas_ang[0];
    swerve_dbg_ang_meas1 = s_out.meas_ang[1];
    swerve_dbg_err0      = s_out.err_deg[0];
    swerve_dbg_err1      = s_out.err_deg[1];
    swerve_dbg_rpm_tgt0  = s_out.target_rpm[0];
    swerve_dbg_rpm_tgt1  = s_out.target_rpm[1];
    swerve_dbg_rpm_fb0   = swerve_drive[0]->measure.speed_aps / 6.0f; /* rpm */
    swerve_dbg_rpm_fb1   = swerve_drive[1]->measure.speed_aps / 6.0f;
    swerve_dbg_flip0     = (float)s_out.flipped[0];
    swerve_dbg_flip1     = (float)s_out.flipped[1];
}

/* ================================================================== */
/*                             初始化                                  */
/* ================================================================== */
void ChassisSwerveInit(void)
{
    /* ---- 转向: GM6020, CAN1 id 5 / 6 ---- */
    Motor_Init_Config_s steer_cfg = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = SWERVE_STEER_TX_ID0,
        },
        .controller_param_init_config = {
            /* 角度环: 输入是"舵向误差(deg)", 输出是"目标转速(deg/s)"
             * 90 度误差 * Kp 6 = 540 deg/s, 约 90rpm, GM6020 上算轻快 */
            .angle_PID = {
                .Kp = 6.0f,
                .Ki = 0.0f,
                .Kd = 0.3f,
                .DeadBand = 0.3f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100.0f,
                .MaxOut = 2000.0f, /* deg/s, 约 333rpm, 略高于 6020 满载转速, 够用 */
            },
            /* 速度环: 输入 deg/s, 输出电流 */
            .speed_PID = {
                .Kp = 10.0f,
                .Ki = 0.1f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000.0f,
                .MaxOut = 16000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };

    swerve_steer[0] = DJIMotorInit(&steer_cfg);

    steer_cfg.can_init_config.tx_id = SWERVE_STEER_TX_ID1;
    swerve_steer[1] = DJIMotorInit(&steer_cfg);

    /* ---- 驱动: M3508, CAN1 id 1 / 2 (走 PowerControl, 带功率限制) ---- */
    Motor_Init_Config_s drive_cfg = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = SWERVE_DRIVE_TX_ID0,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.0f,
                .Ki = 1.5f,
                .Kd = 0.0f,
                .IntegralLimit = 3000.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000.0f,
                .Output_LPF_RC = 0.3f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            /* ⚠ 这里永远保持 NORMAL: 轮子的正反由 steering.h 里的 SWERVE_MOD*_DIR 决定,
             *   两边同时取反会互相抵消 */
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            /* 电流前馈: 由 chassis_feedforward 提供惯性/库仑/粘滞补偿 */
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
        .motor_type = M3508,
    };

    /* 绑定左右驱动轮的前馈输出(左 -> chassis_ff_lf, 右 -> chassis_ff_rf) */
    drive_cfg.controller_param_init_config.current_feedforward_ptr = &chassis_ff_lf;
    swerve_drive[0] = PowerControlInit(&drive_cfg);

    drive_cfg.can_init_config.tx_id = SWERVE_DRIVE_TX_ID1;
    drive_cfg.controller_param_init_config.current_feedforward_ptr = &chassis_ff_rf;
    swerve_drive[1] = PowerControlInit(&drive_cfg);

    /* ---- 解算层 ---- */
    Steering_Init();

    /* ---- 前馈层: 二阶 S 曲线 + 惯性/库仑/粘滞 ---- */
    ChassisFeedforwardInit();

    /* ---- 自转规划器(角加速度/角加加速度限幅) ---- */
    ChassisSpinPlanInit();

    /* 转向功率估算模型（GM6020，304 战队实测参数） */
    PowerMotorModelInitGm6020(&s_steer_model);

    swerve_dbg_w_cmd = 0.0f;
    SwerveDebugUpdate(0.0f);

    LOGINFO("[chassis] swerve init done: steer 6020 x2 + drive 3508 x2 on CAN1");
}

/* ================================================================== */
/*                             每拍控制                                */
/* ================================================================== */
void ChassisSwerveUpdate(const Chassis_Ctrl_Cmd_s *cmd)
{
    Steering_In_s in;
    float raw[STEERING_MODULE_CNT];
    float dt;
    float w_cmd = 0.0f;
    uint8_t i;
    uint8_t zero_force;

    if (cmd == 0) return;

    /* 先结算转向功耗：无论后面是急停还是正常跑，都要把这部分从预算里扣掉 */
    SwerveUpdateAuxPower();

    /* ---------- 1) 取实测舵角(0~360 原始角) ---------- */
    raw[0] = swerve_steer[0]->measure.angle_single_round;
    raw[1] = swerve_steer[1]->measure.angle_single_round;

    /* ---------- 2) 真实周期(不写死, 防止任务被拖慢) ---------- */
    dt = DWT_GetDeltaT(&s_dt_cnt);
    if (dt <= 0.0f || dt > 0.05f) dt = 0.005f;

    /* ---------- 3) 指令 ----------
     * 临时版只做小陀螺: 平移先锁 0, 等轮位/零位标定完再开
     * (要开平移就把下面两行换成 cmd->vx / cmd->vy, 注意单位是 mm/s) */
    in.vx         = 0.0f;
    in.vy         = 0.0f;
    in.gimbal_cnt = 0.0f;

    zero_force = (cmd->chassis_mode == CHASSIS_ZERO_FORCE) ? 1u : 0u;

    if (swerve_bench_enable)
    {
        /* 台架模式: 不看指令, 强制自旋(单独烧底盘板时只有这条路能让轮子动) */
        w_cmd      = SwerveClampW(swerve_bench_w_radps);
        zero_force = 0u;
    }
    else if (cmd->chassis_mode == CHASSIS_ROTATE)
    {
        /* 右拨杆向下 = 小陀螺 */
        w_cmd = SwerveClampW(swerve_spin_w_radps);
    }
    else
    {
        w_cmd = 0.0f;
    }

    /* 自转二阶规划: 把阶跃的 w 变成限了角加速度/角加加速度的平滑轨迹
     * (规划器内部用 deg/s, 这里换进换出) */
    w_cmd = ChassisSpinPlan(w_cmd * RAD_2_DEGREE) * DEGREE_2_RAD;

    in.w = w_cmd;

    /* ---------- 4) 解算 ---------- */
    Steering_Solve(&in, raw, dt, &s_out);
    SwerveDebugUpdate(w_cmd);

    /* ---------- 5) 急停: 零电流 + 目标=当前角(重新使能时不会跳) ---------- */
    if (zero_force)
    {
        Steering_Reset();

        /* 急停时前馈必须清零, 否则 power_control 会带着上一拍的力矩前馈下发 */
        chassis_ff_lf = 0.0f;
        chassis_ff_rf = 0.0f;

        for (i = 0; i < STEERING_MODULE_CNT; i++)
        {
            DJIMotorSetRef(swerve_steer[i], swerve_steer[i]->measure.total_angle);
            DJIMotorSetRef(swerve_drive[i], 0.0f);
            DJIMotorStop(swerve_steer[i]);
            DJIMotorStop(swerve_drive[i]);

            /* 停机期间把驱动速度环的积分清掉:
             * PowerControl() 在 stop_flag 下照样算 PID, 轮子在惯性里还在转,
             * 误差一直是负的, 积分会顶到 -3000; 一重新使能就变成一记冲击。 */
            swerve_drive[i]->motor_controller.speed_PID.ITerm       = 0.0f;
            swerve_drive[i]->motor_controller.speed_PID.Last_ITerm  = 0.0f;
            swerve_drive[i]->motor_controller.speed_PID.Iout        = 0.0f;
            swerve_drive[i]->motor_controller.speed_PID.Output      = 0.0f;
            swerve_drive[i]->motor_controller.speed_PID.Last_Output = 0.0f;
        }
        return;
    }

    /* ---------- 6) 前馈(物理效应补偿) ----------
     * 输入输出统一用【输出轴 rad/s】:
     *   vt     = steering 下发的轮速(转子 rpm) -> 输出轴 rad/s
     *   v_meas = 实测转子 rpm -> 输出轴 rad/s(乘 dir 与 vt 同号)
     *
     * ⚠ 舵角未到位(含 ±180° 翻轮过程)时, 用实测速度当给定:
     *   否则"舵角变化导致轮速目标跳变"会被规划器当成急加速, 前馈凭空出力。 */
    {
        float vt_ref[STEERING_MODULE_CNT];   /* steering 原始目标(含 atten) */
        float vt_ff[STEERING_MODULE_CNT];    /* 喂给前馈规划器 / 规划后速度 */
        float v_meas_ff[STEERING_MODULE_CNT];
        const Steering_Config_s *cfg = Steering_Config();

        for (i = 0; i < STEERING_MODULE_CNT; i++)
        {
            const float dir    = cfg->mod[i].dir;
            const float v_meas = (swerve_drive[i]->measure.speed_aps / 6.0f) * SWERVE_RPM2OUT * dir;

            vt_ref[i]    = s_out.target_rpm[i] * SWERVE_RPM2OUT;
            v_meas_ff[i] = v_meas;

            /* 舵角未到位(含 ±180° 翻轮): 让规划器"跟着实测走",
             * 避免把舵角变化当成急加速而凭空出力 */
            if (fabsf(s_out.err_deg[i]) > SWERVE_FF_ERR_GATE_DEG)
                vt_ff[i] = v_meas;
            else
                vt_ff[i] = vt_ref[i];
        }

        ChassisFeedforward(vt_ff, v_meas_ff);

        /* ---------- 7) 下发 ---------- */
        for (i = 0; i < STEERING_MODULE_CNT; i++)
        {
            DJIMotorEnable(swerve_steer[i]);
            DJIMotorEnable(swerve_drive[i]);

            /* 舵向: 把"误差"喂给电机自带的角度环。
             * 目标 = 当前连续角 + 误差, 于是角度环内部算出来的误差正好就是我们想要的,
             * 既不用管多圈, 也不用手动归一化。 */
            DJIMotorSetRef(swerve_steer[i],
                           swerve_steer[i]->measure.total_angle + s_out.err_deg[i]);

            /* 驱动: 舵角到位时用【规划后】速度(平滑), 否则用 steering 原始目标
             * (它已经带了 |cos(err)| 衰减, 不会在舵角差很大时硬推) */
            if (fabsf(s_out.err_deg[i]) > SWERVE_FF_ERR_GATE_DEG)
            {
                DJIMotorSetRef(swerve_drive[i], vt_ref[i] * SWERVE_OUT2RPM);
            }
            else
            {
#if CHASSIS_FF_USE_PLANNED_REF
                DJIMotorSetRef(swerve_drive[i], vt_ff[i] * SWERVE_OUT2RPM);
#else
                DJIMotorSetRef(swerve_drive[i], vt_ref[i] * SWERVE_OUT2RPM);
#endif
            }
        }
    }
}
