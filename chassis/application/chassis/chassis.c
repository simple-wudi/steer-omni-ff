#include "chassis.h"
#include "chassis_swerve.h"
#include "chassis_motion_can.h"
#include "robot_def.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "daemon.h"
#include <math.h>
#include <string.h>

/* Fastest M3508 rotor target during pure chassis spin. */
#define CHASSIS_SPIN_ROTOR_RPM 3600.0f

static DaemonInstance *command_watchdog;
static volatile ChassisMotionFrame_s received_motion;
static Steering_In_s previous_manual;
static uint32_t last_update;
static float spin_rate_radps;
static float spin_stop_remaining_s;

volatile struct
{
    int32_t mode;
    float vx_mmps;
    float vy_mmps;
    float wz_degps;
    float offset_deg;
    uint8_t command_online;
    uint8_t motor_online_mask;
} chassis_rx_debug;

static void ReceiveMotion(CANInstance *can)
{
    ChassisMotionFrame_s frame;
    if (can->rx_len != sizeof(frame))
        return;

    memcpy(&frame, can->rx_buff, sizeof(frame));
    if ((frame.mode_and_heading >> 13) > CHASSIS_SPIN_STOPPING ||
        (frame.mode_and_heading & 0x1FFFu) > 7200u)
        return;

    received_motion = frame;
    DaemonReload(command_watchdog);
}

void ChassisInit(void)
{
    spin_rate_radps = Steering_SpinRateForRotorRpm(CHASSIS_SPIN_ROTOR_RPM);
    ChassisSwerveInit();
    Daemon_Init_Config_s watchdog_config = {.reload_count = 10}; // 100 ms
    command_watchdog = DaemonRegister(&watchdog_config);
    command_watchdog->temp_count = 0;
    CAN_Init_Config_s config = {
        .can_handle = &hcan1,
        .rx_id = CHASSIS_MOTION_CAN_ID,
        .can_module_callback = ReceiveMotion,
    };
    CANRegister(&config);
}

void ChassisTask(void)
{
    Chassis_Ctrl_Cmd_s command = {0};
    const float elapsed = DWT_GetDeltaT(&last_update);
    const float dt = elapsed > 0.0f && elapsed <= 0.02f ? elapsed : 0.005f;

    // Take one complete command snapshot while the CAN ISR is excluded.
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint8_t command_online = DaemonIsOnline(command_watchdog);
    const ChassisMotionFrame_s frame = received_motion;
    __set_PRIMASK(irq_state);

    if (command_online)
    {
        command.vx = frame.vx_mmps;
        command.vy = frame.vy_mmps;
        command.wz = (float)frame.wz_sixteenths_degps / 16.0f;
        command.offset_angle = ChassisMotionHeadingDeg(frame);
        command.chassis_mode = (chassis_mode_e)(frame.mode_and_heading >> 13);
    }

    const uint8_t motor_online_mask = ChassisSwerveMotorOnlineMask();
    chassis_rx_debug.mode = command.chassis_mode;
    chassis_rx_debug.vx_mmps = command.vx;
    chassis_rx_debug.vy_mmps = command.vy;
    chassis_rx_debug.wz_degps = command.wz;
    chassis_rx_debug.offset_deg = command.offset_angle;
    chassis_rx_debug.command_online = command_online;
    chassis_rx_debug.motor_online_mask = motor_online_mask;

    if (!command_online || motor_online_mask != CHASSIS_SWERVE_ALL_MOTORS_ONLINE ||
        !isfinite(command.vx) || !isfinite(command.vy) || !isfinite(command.wz) ||
        !isfinite(command.offset_angle) || command.chassis_mode < CHASSIS_ROTATE ||
        command.chassis_mode > CHASSIS_SPIN_STOPPING)
    {
        previous_manual = (Steering_In_s){0};
        spin_stop_remaining_s = 0.0f;
        ChassisSwerveStop();
        return;
    }

    Steering_In_s input = {.vx = command.vx, .vy = command.vy};
    if (command.chassis_mode == CHASSIS_ROTATE)
        spin_stop_remaining_s = CHASSIS_SPIN_STOP_DURATION_S;
    else if (command.chassis_mode == CHASSIS_SPIN_STOPPING)
        spin_stop_remaining_s = ChassisSpinStopRemaining(spin_stop_remaining_s, elapsed > 0.0f ? elapsed : dt);
    else
        spin_stop_remaining_s = 0.0f;

    input.w = spin_rate_radps * (spin_stop_remaining_s / CHASSIS_SPIN_STOP_DURATION_S);

    if (command.chassis_mode == CHASSIS_NAVIGATION)
    {
        input.w = command.wz * STEERING_DEG2RAD;
        previous_manual = (Steering_In_s){0};
    }
    else
    {
        // Ramp both joystick axes in the gimbal frame before rotating into the chassis frame.
        Steering_RampTranslation(&input, &previous_manual, dt);
        previous_manual = input;
    }
    Steering_ToBodyFrame(&input, command.offset_angle);
    ChassisSwerveUpdate(&input, dt);
}
