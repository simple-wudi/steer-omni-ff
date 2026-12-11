#include "gimbal.h"
#include "bsp_dwt.h"
#include "remote_control.h"
#include "general_def.h"
#include "ins_task.h"
#include "message_center.h"
#include "navigation.h"
#include "robot_def.h"
#include "folding.h"
#include "controller.h"
#include "can_comm.h"
#include "../../../chassis/application/chassis/yaw_link.h"
#include <math.h>
#include <string.h>

static attitude_t *gimba_IMU_data; // 云台IMU数据

/* Bench measurement: increasing DM4310 encoder angle increases raw IMU yaw. */
#define YAW_HOLD_IMU_TO_MOTOR_DIR (+1.0f)

/* yaw 已迁回底盘 CAN2：本板经 CAN1 0x350 发“摇杆累计目标(度)”，收 0x351 反馈。 */
static CANCommInstance *yaw_can_comm;
static uint8_t world_hold_requested;
static float world_hold_entry_heading;
volatile float yaw_hold_error_deg;
volatile uint8_t yaw_hold_fault;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *fold_sub;
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

void GimbalInit()
{
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

    // PITCH
    DualPitchInit();
    fold_sub = SubRegister("fold_cmd", sizeof(Fold_Ctrl_Cmd_s));

    CANComm_Init_Config_s yaw_comm = {
        .can_config = {.can_handle = &hcan1, .tx_id = 0x350, .rx_id = 0x351},
        .recv_data_len = sizeof(YawLinkFeedback_s),
        .send_data_len = sizeof(YawLinkCommand_s),
        .daemon_count = 10,
    };
    yaw_can_comm = CANCommInit(&yaw_comm);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 云台主任务：本板负责 IMU、双 pitch；yaw 已迁回底盘 CAN2，这里只转发目标/接收反馈。 */
void GimbalTask(void)
{
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    Fold_Ctrl_Cmd_s fold_cmd = {0};
    SubGetMessage(fold_sub, &fold_cmd);
    unsigned int ready = INS_IsAttitudeReady();
    const float imu_yaw_deg = gimba_IMU_data->YawTotalAngle;
    const float imu_yaw_rate = gimba_IMU_data->Gyro[2];
    const float hold_heading_deg = YAW_HOLD_IMU_TO_MOTOR_DIR * imu_yaw_deg;
    const float hold_rate_radps = YAW_HOLD_IMU_TO_MOTOR_DIR * imu_yaw_rate;
    ready = ready && isfinite(imu_yaw_deg) && isfinite(imu_yaw_rate);
    if (ready)
        NavigationSetYawReference(GYRO2GIMBAL_DIR_YAW * imu_yaw_deg);

    unsigned int enabled = RemoteControlIsOnline() &&
        gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE;

    dual_pitch_fault = 0;
    unsigned int working = DualPitchManualTask(gimbal_cmd_recv.pitch, enabled, fold_cmd.request);

    YawLinkFeedback_s feedback = {0};
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (CANCommIsOnline(yaw_can_comm))
        memcpy(&feedback, CANCommGet(yaw_can_comm), sizeof(feedback));
    __set_PRIMASK(irq_state);

    const uint8_t yaw_online = feedback.online && isfinite(feedback.motor_angle_deg);
    const uint8_t requested = enabled && gimbal_cmd_recv.yaw_world_hold;
    if (!requested)
    {
        yaw_hold_fault = 0;
        yaw_hold_error_deg = 0.0f;
    }
    else
    {
        if (!world_hold_requested)
        {
            world_hold_entry_heading = hold_heading_deg;
            yaw_hold_fault = !ready || !yaw_online;
        }
        const float error = YawLinkHeadingErrorDeg(world_hold_entry_heading, hold_heading_deg);
        yaw_hold_error_deg = error;
        if (!ready || !yaw_online || fabsf(error) > YAW_HOLD_MAX_ERROR_DEG ||
            fabsf(hold_rate_radps) > YAW_HOLD_MAX_RATE_RADPS)
            yaw_hold_fault = 1;
    }
    world_hold_requested = requested;
    const uint8_t hold = requested && !yaw_hold_fault;

    YawLinkCommand_s yaw_command = {
        .target_deg = gimbal_cmd_recv.yaw,
        .mode = enabled && !requested ? YAW_LINK_RELATIVE : YAW_LINK_DISABLED,
    };
    if (hold)
    {
        yaw_command.target_deg = yaw_hold_error_deg;
        yaw_command.world_rate_radps = hold_rate_radps;
        yaw_command.mode = YAW_LINK_WORLD_HOLD;
    }
    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_command);

    float single = yaw_online ? fmodf(feedback.motor_angle_deg, 360.0f) : 0.0f;
    if (single < 0)
        single += 360.0f;
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = single;
    gimbal_feedback_data.pitch_motor_single_round_angle = 0;
    gimbal_feedback_data.yaw_online = yaw_online;
    gimbal_feedback_data.yaw_world_hold_active = hold && feedback.world_hold_active;
    gimbal_feedback_data.pitch_working = working;
    PubPushMessage(gimbal_pub, &gimbal_feedback_data);
}
