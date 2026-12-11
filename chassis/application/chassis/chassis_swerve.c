#include "chassis_swerve.h"
#include "dji_motor.h"
#include "general_def.h"
#include <stddef.h>

#define SWERVE_STEER_TX_ID0 1
#define SWERVE_STEER_TX_ID1 7
#define SWERVE_DRIVE_TX_ID0 1
#define SWERVE_DRIVE_TX_ID1 2
#define SWERVE_DRIVE_SPEED_KI (1.5f / RPM_2_ANGLE_PER_SEC)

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
                .MaxOut = 15000.0f,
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

    drive[0] = DJIMotorInit(&drive_cfg);

    drive_cfg.can_init_config.tx_id = SWERVE_DRIVE_TX_ID1;
    drive[1] = DJIMotorInit(&drive_cfg);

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

void ChassisSwerveUpdate(const Steering_In_s *command)
{
    float raw_angle[STEERING_MODULE_CNT];
    Steering_WheelTarget_s target[STEERING_MODULE_CNT];

    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
        raw_angle[i] = steer[i]->measure.total_angle;

    Steering_Solve(command, raw_angle, target);
    for (uint8_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        const float drive_speed_aps = drive[i]->measure.speed_aps;
        const float requested_rpm = target[i].speed_rpm;
        const float drive_rpm = Steering_LimitWheelSpeed(requested_rpm,
                                                       drive_speed_aps / RPM_2_ANGLE_PER_SEC);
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
        if (drive_rpm != requested_rpm)
        {
            speed_pid->Ki = 0.0f;
            speed_pid->Iout = 0.0f;
        }
        else
            speed_pid->Ki = SWERVE_DRIVE_SPEED_KI;

        DJIMotorSetRef(steer[i], target[i].angle_deg);
        DJIMotorSetRef(drive[i], drive_rpm * RPM_2_ANGLE_PER_SEC);
        DJIMotorEnable(steer[i]);
        DJIMotorEnable(drive[i]);
    }
}
