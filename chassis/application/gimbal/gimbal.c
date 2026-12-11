#include "gimbal.h"
#include "main.h"
#include "robot_def.h"
#include "dm4310.h"
#include "controller.h"
#include "can_comm.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include <math.h>

/* yaw 电机在底盘 CAN2（DM4310 MIT，tx 0x001 / rx 0x000）。
 * 云台经 CAN1 0x350 发“摇杆累计目标(度)”，底盘回 0x351。
 * 编码器闭环与使能状态机都在本板执行。 */
static DM4310MotorInstance *yaw_motor;
static CANCommInstance *yaw_can_comm;
static Yaw_Ctrl_Cmd_s yaw_cmd_recv;
static Yaw_Upload_Data_s yaw_feedback_send;

static PIDInstance yaw_angle_pid, yaw_speed_pid;
static PID_Init_Config_s yaw_angle_config = {
    .Kp = 4.0f, .Ki = 0, .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.1f, .MaxOut = 1.2f,
};
static PID_Init_Config_s yaw_speed_config = {
    .Kp = 0.5f, .Ki = 0.5f, .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 1.0f, .MaxOut = 1.5f,
};

/* ---- 底盘 yaw 调参变量（VarScope 监视）---- */
volatile unsigned int chassis_yaw_debug_enable;   // 1=已确认使能
volatile unsigned int chassis_yaw_debug_online;   // 反馈在线
volatile unsigned int chassis_yaw_debug_state;    // 驱动 state
volatile unsigned int chassis_yaw_debug_raw0;     // 原始 D[0]
volatile unsigned int chassis_yaw_debug_en_state; // 0失能/1清故障/2使能中/3已使能
volatile float chassis_yaw_debug_torque;
volatile float chassis_yaw_debug_cmd_deg;         // 收到的目标(度)
volatile float chassis_yaw_debug_ref_rad;         // 算出的 yaw_ref(rad)
volatile float chassis_yaw_debug_motor_position;  // rad
volatile float chassis_yaw_debug_motor_velocity;  // rad/s
volatile float chassis_yaw_debug_motor_temperature;
volatile float chassis_yaw_debug_angle_pid_ref, chassis_yaw_debug_angle_pid_measure;
volatile float chassis_yaw_debug_angle_pid_err, chassis_yaw_debug_angle_pid_output;
volatile float chassis_yaw_debug_speed_pid_ref, chassis_yaw_debug_speed_pid_measure;
volatile float chassis_yaw_debug_speed_pid_err, chassis_yaw_debug_speed_pid_output;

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
static unsigned int yaw_ref_valid;
static float yaw_enc_start, yaw_cmd_start;
static float yaw_torque;

static unsigned int YawEnableStep(const DM4310Motor_Measure_s *fb, unsigned int want, float now)
{
    if (!yaw_motor)
        return 0;
    switch (yaw_en_state)
    {
    case EN_DISABLED:
        if (!want)
            break;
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

void GimbalInit(void)
{
    DM4310Motor_Init_Config_s motor = {
        .can_init_config = {.can_handle = &hcan2, .tx_id = 0x001, .rx_id = 0x000, .id_type = CAN_ID_STD},
        .position_range = 12.5f, .velocity_range = 30.0f, .torque_range = 10.0f, .torque_limit = 1.5f,
    };
    yaw_motor = DM4310MotorInit(&motor);

    CANComm_Init_Config_s comm = {
        .can_config = {.can_handle = &hcan1, .tx_id = 0x351, .rx_id = 0x350},
        .recv_data_len = sizeof(Yaw_Ctrl_Cmd_s),
        .send_data_len = sizeof(Yaw_Upload_Data_s),
        .daemon_count = 10,
    };
    yaw_can_comm = CANCommInit(&comm);

    PIDInit(&yaw_angle_pid, &yaw_angle_config);
    PIDInit(&yaw_speed_pid, &yaw_speed_config);
}

void GimbalTask(void)
{
    if (!yaw_motor || !yaw_can_comm)
        return;

    yaw_cmd_recv = *(Yaw_Ctrl_Cmd_s *)CANCommGet(yaw_can_comm);

    DM4310Motor_Measure_s fb = {0};
    DM4310MotorGetFeedback(yaw_motor, &fb);
    float now = DWT_GetTimeline_ms();

    /* 与 pitch 一致：上电即使能（跟随云台 0x350 的 enable）；CH8 下档时 enable=0 失能。 */
    unsigned int want = yaw_cmd_recv.enable;
    unsigned int enabled = YawEnableStep(&fb, want, now);

    chassis_yaw_debug_enable = enabled;
    chassis_yaw_debug_online = fb.online;
    chassis_yaw_debug_state = fb.state;
    chassis_yaw_debug_raw0 = fb.raw0;
    chassis_yaw_debug_en_state = (unsigned int)yaw_en_state;
    chassis_yaw_debug_cmd_deg = yaw_cmd_recv.yaw_target_deg;
    chassis_yaw_debug_motor_position = fb.position;
    chassis_yaw_debug_motor_velocity = fb.velocity;
    chassis_yaw_debug_motor_temperature = fb.temperature;

    if (!enabled || !fb.online || !isfinite(fb.position) || !isfinite(fb.velocity) ||
        fb.temperature >= 60)
    {
        /* 只在用户确实要失能（EN_DISABLED）时发 0xFD；
         * ENABLING/CLEARING 期间发 0xFD 会和 0xFC 打架，导致永远使能不了。 */
        if (yaw_en_state == EN_DISABLED)
            DM4310MotorStop(yaw_motor);
        yaw_ref_valid = 0;
        yaw_torque = 0;
        chassis_yaw_debug_torque = 0;
        yaw_feedback_send.yaw_motor_angle_deg = isfinite(fb.position) ? fb.position * RAD_2_DEGREE : 0;
        yaw_feedback_send.online = 0;
        CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
        return;
    }

    if (!yaw_ref_valid)
    {
        PIDInit(&yaw_angle_pid, &yaw_angle_config);
        PIDInit(&yaw_speed_pid, &yaw_speed_config);
        yaw_enc_start = fb.position;
        yaw_cmd_start = yaw_cmd_recv.yaw_target_deg;
        yaw_ref_valid = 1;
    }

    float yaw_ref = yaw_enc_start + (yaw_cmd_recv.yaw_target_deg - yaw_cmd_start) * DEGREE_2_RAD;
    float speed_ref = PIDCalculate(&yaw_angle_pid, fb.position, yaw_ref);
    yaw_torque = PIDCalculate(&yaw_speed_pid, fb.velocity, speed_ref);
    if (!isfinite(yaw_torque))
    {
        yaw_torque = 0;
        DM4310MotorStop(yaw_motor);
    }
    else
    {
        DM4310MotorSetTorque(yaw_motor, yaw_torque);
    }

    chassis_yaw_debug_ref_rad = yaw_ref;
    chassis_yaw_debug_torque = yaw_torque;
    chassis_yaw_debug_angle_pid_ref = yaw_angle_pid.Ref;
    chassis_yaw_debug_angle_pid_measure = yaw_angle_pid.Measure;
    chassis_yaw_debug_angle_pid_err = yaw_angle_pid.Err;
    chassis_yaw_debug_angle_pid_output = yaw_angle_pid.Output;
    chassis_yaw_debug_speed_pid_ref = yaw_speed_pid.Ref;
    chassis_yaw_debug_speed_pid_measure = yaw_speed_pid.Measure;
    chassis_yaw_debug_speed_pid_err = yaw_speed_pid.Err;
    chassis_yaw_debug_speed_pid_output = yaw_speed_pid.Output;

    yaw_feedback_send.yaw_motor_angle_deg = fb.position * RAD_2_DEGREE;
    yaw_feedback_send.online = 1;
    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
}
