#include "chassis_swerve.h"
#include "dji_motor.h"
#include "general_def.h"
#include "power_manager.h"
#include <math.h>
#include <stddef.h>

#define SWERVE_STEER_TX_ID0 1
#define SWERVE_STEER_TX_ID1 7
#define SWERVE_DRIVE_TX_ID0 1
#define SWERVE_DRIVE_TX_ID1 2
#define SWERVE_DRIVE_SPEED_KI (1.5f / RPM_2_ANGLE_PER_SEC)
#define SWERVE_DRIVE_MAX_CURRENT 15000
#define SWERVE_ACCEL_CURRENT_PER_RPMPS 0.08f
#define SWERVE_ACCEL_CURRENT_MAX 1500.0f

/* 舵向 PID: 提高角度环响应并加快速度环补偿持续负载，保留两轮各自的速度环 Kp。 */
#define SWERVE_STEER0_ANGLE_KP   13.0f
#define SWERVE_STEER0_ANGLE_KI    1.5f
#define SWERVE_STEER0_SPEED_KP   12.0f
#define SWERVE_STEER0_SPEED_KI    0.8f
#define SWERVE_STEER0_SPEED_ILIM  4000.0f

#define SWERVE_STEER1_ANGLE_KP   12.0f
#define SWERVE_STEER1_ANGLE_KI    1.5f
#define SWERVE_STEER1_SPEED_KP   10.0f
#define SWERVE_STEER1_SPEED_KI    0.8f
#define SWERVE_STEER1_SPEED_ILIM  4000.0f

static DJIMotorInstance *steer[STEERING_MODULE_CNT];
static DJIMotorInstance *drive[STEERING_MODULE_CNT];

#if SWERVE_TEST_STAGE >= 1
volatile struct
{
    float alignment_scale;
    float drive_target_rpm[STEERING_MODULE_CNT];
    float steer_error_deg[STEERING_MODULE_CNT];
    float drive_scale;
    float steer_power_w;
    float drive_budget_w;
    int16_t drive_current[STEERING_MODULE_CNT];
    float feedforward[STEERING_MODULE_CNT];
} chassis_swerve_test_debug;
#endif

#if SWERVE_TEST_STAGE >= 2
static PowerMotorModel_s drive_power_model;
static PowerMotorModel_s steer_power_model;
static float drive_feedforward[STEERING_MODULE_CNT];
static float previous_drive_rpm[STEERING_MODULE_CNT];

/* 第 2 组功率约束。先给转舵留预算，再按同一比例缩放两路驱动电流。 */
static void LimitDriveCurrent(DJIMotorInstance *const *motors, int16_t *requests, size_t count)
{
    int16_t *drive_request[STEERING_MODULE_CNT] = {0};
    float steer_w = 0.0f;
    for (size_t j = 0; j < count; ++j)
    {
        for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
        {
            if (motors[j] == drive[i])
                drive_request[i] = &requests[j];
            if (motors[j] == steer[i] && steer[i]->stop_flag != MOTOR_STOP)
            {
                const float rpm = steer[i]->measure.speed_aps / RPM_2_ANGLE_PER_SEC;
                steer_w += fmaxf(0.0f, PowerMotorPredictPower(&steer_power_model, requests[j], rpm));
            }
        }
    }

    float desired[STEERING_MODULE_CNT];
    float rpm[STEERING_MODULE_CNT];
    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        if (drive_request[i] == NULL)
            return;
        desired[i] = fmaxf(-SWERVE_DRIVE_MAX_CURRENT, fminf(SWERVE_DRIVE_MAX_CURRENT, *drive_request[i]));
        rpm[i] = drive[i]->measure.speed_aps / RPM_2_ANGLE_PER_SEC;
    }

    const float budget_w = fmaxf(0.0f, PM_CHASSIS_POWER_LIMIT_W * (1.0f - PM_POWER_COMPENSATION_ALPHA)
                                - steer_w * PM_STEER_POWER_SCALE - PM_STEER_POWER_RESERVE);
    const float scale = PowerCalcDriveScale(&drive_power_model, desired, rpm, STEERING_MODULE_CNT, budget_w);
    chassis_swerve_test_debug.drive_scale = scale;
    chassis_swerve_test_debug.steer_power_w = steer_w;
    chassis_swerve_test_debug.drive_budget_w = budget_w;

    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        const int16_t applied = (int16_t)(desired[i] * scale);
        PIDInstance *pid = &drive[i]->motor_controller.speed_PID;
        if ((*drive_request[i] - applied) * pid->ITerm > 0.0f)
            pid->Iout -= pid->ITerm;
        *drive_request[i] = applied;
        chassis_swerve_test_debug.drive_current[i] = applied;
    }
}
#endif

void ChassisSwerveInit(void)
{
    Motor_Init_Config_s steer_cfg = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = SWERVE_STEER_TX_ID0,
        },
        .gm6020_control_mode = GM6020_CURRENT_CONTROL,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = SWERVE_STEER0_ANGLE_KP,
                .Ki = SWERVE_STEER0_ANGLE_KI,
                .Kd = 0.1f,
                .DeadBand = 0.3f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 150.0f,
                .MaxOut = 2000.0f,
            },
            .speed_PID = {
                .Kp = SWERVE_STEER0_SPEED_KP,
                .Ki = SWERVE_STEER0_SPEED_KI,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = SWERVE_STEER0_SPEED_ILIM,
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

    steer[0] = DJIMotorInit(&steer_cfg);

    steer_cfg.can_init_config.tx_id = SWERVE_STEER_TX_ID1;
    steer_cfg.controller_param_init_config.angle_PID.Kp = SWERVE_STEER1_ANGLE_KP;
    steer_cfg.controller_param_init_config.angle_PID.Ki = SWERVE_STEER1_ANGLE_KI;
    steer_cfg.controller_param_init_config.speed_PID.Kp = SWERVE_STEER1_SPEED_KP;
    steer_cfg.controller_param_init_config.speed_PID.Ki = SWERVE_STEER1_SPEED_KI;
    steer_cfg.controller_param_init_config.speed_PID.IntegralLimit = SWERVE_STEER1_SPEED_ILIM;
    steer[1] = DJIMotorInit(&steer_cfg);

    Motor_Init_Config_s drive_cfg = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = SWERVE_DRIVE_TX_ID0,
        },
        .controller_param_init_config = {
            .speed_PID = {
                /* The shared DJI driver uses deg/s for all speed loops. */
                .Kp = 5.0f / RPM_2_ANGLE_PER_SEC,
                .Ki = SWERVE_DRIVE_SPEED_KI,
                .Kd = 0.0f,
                .IntegralLimit = 3000.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = SWERVE_DRIVE_MAX_CURRENT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };

#if SWERVE_TEST_STAGE >= 2
    drive_cfg.controller_setting_init_config.feedforward_flag = CURRENT_FEEDFORWARD;
    drive_cfg.controller_param_init_config.current_feedforward_ptr = &drive_feedforward[0];
#endif
    drive[0] = DJIMotorInit(&drive_cfg);

    drive_cfg.can_init_config.tx_id = SWERVE_DRIVE_TX_ID1;
#if SWERVE_TEST_STAGE >= 2
    drive_cfg.controller_param_init_config.current_feedforward_ptr = &drive_feedforward[1];
#endif
    drive[1] = DJIMotorInit(&drive_cfg);

#if SWERVE_TEST_STAGE >= 2
    PowerMotorModelInitM3508(&drive_power_model);
    PowerMotorModelInitGm6020(&steer_power_model);
    DJIMotorSetOutputLimiter(LimitDriveCurrent);
#endif
    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        steer[i]->daemon->temp_count = 0;
        drive[i]->daemon->temp_count = 0;
    }
    ChassisSwerveStop();
}

void ChassisSwerveStop(void)
{
    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        DJIMotorStop(steer[i]);
        DJIMotorStop(drive[i]);
#if SWERVE_TEST_STAGE >= 2
        drive_feedforward[i] = 0.0f;
        previous_drive_rpm[i] = 0.0f;
        chassis_swerve_test_debug.feedforward[i] = 0.0f;
#endif
    }
}

uint8_t ChassisSwerveMotorOnlineMask(void)
{
    uint8_t mask = 0;

    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        if (DaemonIsOnline(steer[i]->daemon))
            mask |= 1u << i;
        if (DaemonIsOnline(drive[i]->daemon))
            mask |= 1u << (STEERING_MODULE_CNT + i);
    }
    return mask;
}

static void ResetPIDState(PIDInstance *pid, float measurement)
{
    const size_t state_offset = offsetof(PIDInstance, Measure);
    memset((unsigned char *)pid + state_offset, 0, sizeof(*pid) - state_offset);
    pid->Last_Measure = measurement;
    DWT_GetDeltaT(&pid->DWT_CNT);
}

void ChassisSwerveUpdate(const Steering_In_s *command, float dt)
{
    float raw_angle[STEERING_MODULE_CNT];
    Steering_WheelTarget_s target[STEERING_MODULE_CNT];

    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
        raw_angle[i] = steer[i]->measure.total_angle;

    Steering_Solve(command, raw_angle, target);
    /* 第 1 组舵角限驱。按误差较大的一侧同步降低两轮的轮速目标。 */
#if SWERVE_TEST_STAGE >= 1
    const float alignment = Steering_AlignmentScale(target, raw_angle);
    chassis_swerve_test_debug.alignment_scale = alignment;
#endif
    (void)dt;
    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        const float drive_speed_aps = drive[i]->measure.speed_aps;
        float requested_rpm = target[i].speed_rpm;
#if SWERVE_TEST_STAGE >= 1
        requested_rpm *= alignment;
        chassis_swerve_test_debug.steer_error_deg[i] = target[i].angle_deg - raw_angle[i];
#endif
        const float drive_rpm = Steering_LimitWheelSpeed(requested_rpm,
                                                       drive_speed_aps / RPM_2_ANGLE_PER_SEC);
#if SWERVE_TEST_STAGE >= 1
        chassis_swerve_test_debug.drive_target_rpm[i] = drive_rpm;
#endif
        PIDInstance *speed_pid = &drive[i]->motor_controller.speed_PID;

        /* The shared driver evaluates PID even while the CAN output is stopped. */
        if (steer[i]->stop_flag == MOTOR_STOP)
        {
            ResetPIDState(&steer[i]->motor_controller.angle_PID, raw_angle[i]);
            ResetPIDState(&steer[i]->motor_controller.speed_PID, steer[i]->measure.speed_aps);
        }
        if (drive[i]->stop_flag == MOTOR_STOP)
            ResetPIDState(speed_pid, drive_speed_aps);

        /* Prevent integral buildup while this wheel cannot follow the requested speed. */
        if (drive_rpm != requested_rpm
#if SWERVE_TEST_STAGE >= 1
            || alignment < 0.98f
#endif
        )
        {
            speed_pid->Ki = 0.0f;
            speed_pid->Iout = 0.0f;
        }
        else
            speed_pid->Ki = SWERVE_DRIVE_SPEED_KI;

        /* 第 2 组电流前馈。用两拍轮速目标的差值估算加速度，辅助驱动轮起停。 */
#if SWERVE_TEST_STAGE >= 2
        float ff = 0.0f;
        if (drive[i]->stop_flag != MOTOR_STOP && dt > 0.0f)
        {
            const float acceleration = (drive_rpm - previous_drive_rpm[i]) / dt;
            ff = acceleration * SWERVE_ACCEL_CURRENT_PER_RPMPS * alignment;
        }
        drive_feedforward[i] = fmaxf(-SWERVE_ACCEL_CURRENT_MAX, fminf(SWERVE_ACCEL_CURRENT_MAX, ff));
        previous_drive_rpm[i] = drive_rpm;
        chassis_swerve_test_debug.feedforward[i] = drive_feedforward[i];
#endif
        DJIMotorSetRef(steer[i], target[i].angle_deg);
        DJIMotorSetRef(drive[i], drive_rpm * RPM_2_ANGLE_PER_SEC);
        DJIMotorEnable(steer[i]);
        DJIMotorEnable(drive[i]);
    }
}
