#include "yaw_reference.h"
#include "yaw_link.h"
#include "main.h"
#include "robot_def.h"
#include "dm4310.h"
#include "controller.h"
#include "can_comm.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include <math.h>
#include <string.h>

/* yaw 电机在底盘 CAN2（DM4310 MIT，tx 0x001 / rx 0x000）。
 * CAN1 0x350 接收相对角度目标或 IMU 航向误差，0x351 回传编码器与稳向状态。 */
static DM4310MotorInstance *yaw_motor;
static CANCommInstance *yaw_can_comm;
static YawLinkFeedback_s yaw_feedback_send;

static PIDInstance yaw_angle_pid, yaw_speed_pid;
static PID_Init_Config_s yaw_angle_config = {
    .Kp = 8.0f, .Ki = 0.05, .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.1f, .MaxOut = 2.5f,
};
static PID_Init_Config_s yaw_speed_config = {
    .Kp = 0.35f, .Ki = 0.8f, .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 1.0f, .MaxOut = 1.5f,
};
static PID_Init_Config_s yaw_hold_speed_config = {
    .Kp = 0.5f,
    .MaxOut = 0.75f,
};

/* 显式使能状态机：DISABLED → (CLEARING 0xFB) → (ENABLING 0xFC) → ENABLED。 */
typedef enum
{
    EN_DISABLED = 0,
    EN_CLEARING,
    EN_ENABLING,
    EN_ENABLED
} EnableState_e;
static EnableState_e yaw_en_state;
static float yaw_state_ms;
static uint32_t yaw_active_mode;
static float yaw_enc_start, yaw_cmd_start;

static unsigned int YawEnableStep(const DM4310Motor_Measure_s *fb, float now)
{
    switch (yaw_en_state)
    {
    case EN_DISABLED:
        if (fb->online && fb->state > 1)
        {
            DM4310MotorClearFault(yaw_motor);
            yaw_en_state = EN_CLEARING;
        }
        else
        {
            DM4310MotorEnable(yaw_motor);
            yaw_en_state = EN_ENABLING;
        }
        yaw_state_ms = now;
        break;
    case EN_CLEARING:
        if (!fb->online || fb->state == 0)
        {
            yaw_en_state = EN_DISABLED;
            yaw_state_ms = now;
        }
        else if (now - yaw_state_ms >= 200.0f)
        {
            DM4310MotorClearFault(yaw_motor);
            yaw_state_ms = now;
        }
        break;
    case EN_ENABLING:
        if (fb->online && fb->state == 1)
        {
            yaw_en_state = EN_ENABLED;
        }
        else if (now - yaw_state_ms >= 200.0f)
        {
            yaw_en_state = (fb->online && fb->state > 1) ? EN_CLEARING : EN_DISABLED;
            yaw_state_ms = now;
        }
        break;
    case EN_ENABLED:
        if (!fb->online || fb->state != 1)
        {
            yaw_en_state = EN_DISABLED;
            yaw_state_ms = now;
        }
        break;
    }
    return yaw_en_state == EN_ENABLED;
}

void YawReferenceInit(void)
{
    DM4310Motor_Init_Config_s motor = {
        .can_init_config = {.can_handle = &hcan2, .tx_id = 0x001, .rx_id = 0x000, .id_type = CAN_ID_STD},
        .position_range = 12.5f, .velocity_range = 30.0f, .torque_range = 10.0f, .torque_limit = 1.5f,
    };
    yaw_motor = DM4310MotorInit(&motor);

    CANComm_Init_Config_s comm = {
        .can_config = {.can_handle = &hcan1, .tx_id = 0x351, .rx_id = 0x350},
        .recv_data_len = sizeof(YawLinkCommand_s),
        .send_data_len = sizeof(YawLinkFeedback_s),
        .daemon_count = 10,
    };
    yaw_can_comm = CANCommInit(&comm);
    yaw_can_comm->comm_daemon->temp_count = 0;

    PIDInit(&yaw_angle_pid, &yaw_angle_config);
    PIDInit(&yaw_speed_pid, &yaw_speed_config);
}

void YawReferenceTask(void)
{
    YawLinkCommand_s command = {0};
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (CANCommIsOnline(yaw_can_comm))
        memcpy(&command, CANCommGet(yaw_can_comm), sizeof(command));
    __set_PRIMASK(irq_state);

    DM4310Motor_Measure_s fb = {0};
    DM4310MotorGetFeedback(yaw_motor, &fb);
    const unsigned int online = fb.online && isfinite(fb.position);
    const unsigned int world_hold = command.mode == YAW_LINK_WORLD_HOLD;
    const unsigned int want = (command.mode == YAW_LINK_RELATIVE || world_hold) &&
                              isfinite(command.target_deg) &&
                              (!world_hold || (fabsf(command.target_deg) <= YAW_HOLD_MAX_ERROR_DEG &&
                                               fabsf(command.world_rate_radps) <= YAW_HOLD_MAX_RATE_RADPS)) &&
                              (!fb.online || fb.temperature < 60.0f);

    yaw_feedback_send.motor_angle_deg = online ? fb.position * RAD_2_DEGREE : 0.0f;
    yaw_feedback_send.online = online;
    yaw_feedback_send.world_hold_active = 0;

    if (!want)
    {
        DM4310MotorStop(yaw_motor);
        yaw_en_state = EN_DISABLED;
    }

    if (!want || !YawEnableStep(&fb, DWT_GetTimeline_ms()) ||
        !online || !isfinite(fb.velocity))
    {
        yaw_active_mode = YAW_LINK_DISABLED;
        CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
        return;
    }

    if (yaw_active_mode != command.mode)
    {
        PIDInit(&yaw_angle_pid, &yaw_angle_config);
        PIDInit(&yaw_speed_pid, world_hold ? &yaw_hold_speed_config : &yaw_speed_config);
        yaw_enc_start = fb.position;
        yaw_cmd_start = command.target_deg;
        yaw_active_mode = command.mode;
    }

    const float angle_measurement = world_hold ? 0.0f : fb.position;
    const float angle_reference = world_hold ? command.target_deg * DEGREE_2_RAD :
        yaw_enc_start + (command.target_deg - yaw_cmd_start) * DEGREE_2_RAD;
    const float speed_measurement = world_hold ? command.world_rate_radps : fb.velocity;
    const float speed_ref = PIDCalculate(&yaw_angle_pid, angle_measurement, angle_reference);
    const float yaw_torque = PIDCalculate(&yaw_speed_pid, speed_measurement, speed_ref);
    if (!isfinite(yaw_torque))
    {
        yaw_en_state = EN_DISABLED;
        yaw_active_mode = YAW_LINK_DISABLED;
        DM4310MotorStop(yaw_motor);
    }
    else if (DM4310MotorSetTorque(yaw_motor, yaw_torque))
        yaw_feedback_send.world_hold_active = world_hold;

    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
}
