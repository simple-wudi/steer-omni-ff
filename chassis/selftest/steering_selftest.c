#include "steering.h"
#include "chassis_motion_can.h"
#include "yaw_link.h"
#include <math.h>
#include <stdio.h>
#if SWERVE_TEST_STAGE >= 2
#include "power_manager.h"
#endif

static int checks;
static int failures;

static void check(const char *name, float actual, float expected)
{
    ++checks;
    if (!(fabsf(actual - expected) < 0.02f))
    {
        ++failures;
        printf("FAIL %s: %.4f, expected %.4f\n", name, actual, expected);
    }
}

int main(void)
{
    const float zero[STEERING_MODULE_CNT] = {106.60928f, 102.69818f};
    Steering_WheelTarget_s target[STEERING_MODULE_CNT];
    Steering_In_s command = {.vx = 1000.0f};
    const float forward_rpm = 3001.26f;

    Steering_Solve(&command, zero, target);
    check("forward left angle", target[0].angle_deg, zero[0]);
    check("forward right angle", target[1].angle_deg, zero[1]);
    check("forward left speed", target[0].speed_rpm, forward_rpm);
    check("forward right speed", target[1].speed_rpm, -forward_rpm);

    command.vx = -1000.0f;
    Steering_Solve(&command, zero, target);
    check("reverse left angle", target[0].angle_deg, zero[0]);
    check("reverse right angle", target[1].angle_deg, zero[1]);
    check("reverse left speed", target[0].speed_rpm, -forward_rpm);
    check("reverse right speed", target[1].speed_rpm, forward_rpm);

    command = (Steering_In_s){.vx = 1000.0f, .w = 1.0f};
    Steering_ToBodyFrame(&command, 90.0f);
    check("gimbal +90 vx", command.vx, 0.0f);
    check("gimbal +90 vy", command.vy, 1000.0f);
    check("gimbal +90 w", command.w, 1.0f);
    Steering_ToBodyFrame(&command, -90.0f);
    check("gimbal -90 vx", command.vx, 1000.0f);
    check("gimbal -90 vy", command.vy, 0.0f);

    command = (Steering_In_s){.vy = 1000.0f};
    Steering_Solve(&command, zero, target);
    check("sideways left angle", target[0].angle_deg, zero[0] - 90.0f);
    check("sideways left speed at 90-degree error", target[0].speed_rpm, forward_rpm);
    check("sideways right speed at 90-degree error", target[1].speed_rpm, -forward_rpm);

    command = (Steering_In_s){.w = 1.0f};
    Steering_Solve(&command, zero, target);
    check("spin left angle", target[0].angle_deg, zero[0] + 49.3987f);
    check("spin right angle", target[1].angle_deg, zero[1] + 49.3987f);
    check("spin left speed", target[0].speed_rpm, -691.757f);
    check("spin right speed", target[1].speed_rpm, -691.757f);
    command.w = Steering_SpinRateForRotorRpm(3600.0f);
    Steering_Solve(&command, zero, target);
    check("pure spin first rotor follows rpm setting", fabsf(target[0].speed_rpm), 3600.0f);
    check("pure spin second rotor follows rpm setting", fabsf(target[1].speed_rpm), 3600.0f);
    command.w = -1.0f;
    Steering_Solve(&command, zero, target);
    check("reverse spin left speed", target[0].speed_rpm, 691.757f);
    check("reverse spin right speed", target[1].speed_rpm, 691.757f);

    const float continuous[STEERING_MODULE_CNT] = {zero[0] + 720.0f, zero[1] - 360.0f};
    command = (Steering_In_s){.vx = 5000.0f};
    Steering_Solve(&command, continuous, target);
    check("continuous left angle", target[0].angle_deg, continuous[0]);
    check("continuous right angle", target[1].angle_deg, continuous[1]);
    check("left rotor speed limit", target[0].speed_rpm, 9000.0f);
    check("right rotor speed limit", target[1].speed_rpm, -9000.0f);

    command.vx = 0.0f;
    Steering_Solve(&command, continuous, target);
    check("zero command left angle", target[0].angle_deg, continuous[0]);
    check("zero command right angle", target[1].angle_deg, continuous[1]);
    check("zero command left speed", target[0].speed_rpm, 0.0f);
    check("zero command right speed", target[1].speed_rpm, 0.0f);

    Steering_In_s previous = {0};
    command = (Steering_In_s){.vx = 19800.0f, .vy = 19800.0f, .w = 1.0f};
    Steering_RampTranslation(&command, &previous, 0.005f);
    check("diagonal first step magnitude", hypotf(command.vx, command.vy), 10.0f);
    check("rotation passes through the translation ramp", command.w, 1.0f);
    command = (Steering_In_s){.vx = 19800.0f};
    Steering_RampTranslation(&command, &previous, 1.5f);
    Steering_Solve(&command, zero, target);
    check("full stick rotor speed after ramp", target[0].speed_rpm, 9000.0f);
    previous = command;
    command = (Steering_In_s){0};
    Steering_RampTranslation(&command, &previous, 0.005f);
    check("deceleration starts on stick release", previous.vx - command.vx, 10.0f);

    previous = (Steering_In_s){0};
    command = (Steering_In_s){.vx = 1000.0f};
    Steering_RampTranslation(&command, &previous, 0.005f);
    Steering_ToBodyFrame(&command, 90.0f);
    check("gimbal forward first step vx", command.vx, 0.0f);
    check("gimbal forward first step vy", command.vy, 10.0f);
    command = (Steering_In_s){.vx = -1000.0f};
    Steering_RampTranslation(&command, &previous, 0.005f);
    Steering_ToBodyFrame(&command, 90.0f);
    check("gimbal reverse first step vx", command.vx, 0.0f);
    check("gimbal reverse first step vy", command.vy, -10.0f);

    command = (Steering_In_s){.vy = 1000.0f};
    Steering_RampTranslation(&command, &previous, 0.005f);
    Steering_ToBodyFrame(&command, 0.0f);
    Steering_Solve(&command, zero, target);
    check("gimbal lateral input turns steer0 sideways",
          fabsf(remainderf(target[0].angle_deg - zero[0], 180.0f)), 90.0f);
    check("gimbal lateral input turns steer1 sideways",
          fabsf(remainderf(target[1].angle_deg - zero[1], 180.0f)), 90.0f);
    Steering_ToBodyFrame(&command, 90.0f);
    Steering_Solve(&command, zero, target);
    check("gimbal yaw changes steer0 target", target[0].angle_deg, zero[0]);
    check("gimbal yaw changes steer1 target", target[1].angle_deg, zero[1]);

    ChassisMotionFrame_s motion = ChassisMotionEncode(2, -19800.0f, 18779.06f, -36.25f, 82.03f);
    check("single-frame mode", motion.mode_and_heading >> 13, 2.0f);
    check("single-frame forward speed", motion.vx_mmps, -19800.0f);
    check("single-frame lateral speed", motion.vy_mmps, 18779.0f);
    check("single-frame yaw rate", motion.wz_sixteenths_degps / 16.0f, -36.25f);
    check("single-frame yaw angle", ChassisMotionHeadingDeg(motion), 82.05f);
    motion = ChassisMotionEncode(4, 0.0f, 0.0f, 0.0f, 270.0f);
    check("single-frame wrapped heading", ChassisMotionHeadingDeg(motion), -90.0f);
    motion = ChassisMotionEncode(2, NAN, 0.0f, 0.0f, 0.0f);
    check("invalid command becomes zero force", motion.mode_and_heading >> 13, 0.0f);
    motion = ChassisMotionEncode(5, 0.0f, 0.0f, 0.0f, 0.0f);
    check("single-frame spin stop mode", motion.mode_and_heading >> 13, 5.0f);

    float spin_remaining_s = CHASSIS_SPIN_STOP_DURATION_S;
    command = (Steering_In_s){0};
    const float spin_rate = Steering_SpinRateForRotorRpm(3600.0f);
    for (int i = 1; i <= 200; ++i)
    {
        spin_remaining_s = ChassisSpinStopRemaining(spin_remaining_s, 0.005f);
        if (i == 100 || i == 200)
        {
            command.w = spin_rate * (spin_remaining_s / CHASSIS_SPIN_STOP_DURATION_S);
            Steering_Solve(&command, zero, target);
            check("spin stop rotor 0", fabsf(target[0].speed_rpm), i == 100 ? 1800.0f : 0.0f);
            check("spin stop rotor 1", fabsf(target[1].speed_rpm), i == 100 ? 1800.0f : 0.0f);
        }
    }
    check("spin stop does not go past zero", ChassisSpinStopRemaining(spin_remaining_s, 0.02f), 0.0f);

    check("blocked wheel has bounded forward target", Steering_LimitWheelSpeed(9000.0f, 0.0f), 1800.0f);
    check("blocked wheel has bounded reverse target", Steering_LimitWheelSpeed(-9000.0f, 0.0f), -1800.0f);
    check("wheel starts recovering as feedback rises", Steering_LimitWheelSpeed(9000.0f, 1200.0f), 3000.0f);
    check("tracking wheel can use full target", Steering_LimitWheelSpeed(9000.0f, 8000.0f), 9000.0f);
    check("braking keeps zero target", Steering_LimitWheelSpeed(0.0f, 3000.0f), 0.0f);
    check("opposite feedback cannot increase headroom", Steering_LimitWheelSpeed(-9000.0f, 3000.0f), -1800.0f);

    check("spin entry keeps current heading", YawLinkHeadingErrorDeg(40.0f, 40.0f), 0.0f);
    check("positive drift needs negative correction", YawLinkHeadingErrorDeg(40.0f, 55.0f), -15.0f);
    check("negative drift needs positive correction", YawLinkHeadingErrorDeg(40.0f, 25.0f), 15.0f);
    check("world heading wraps without a jump", YawLinkHeadingErrorDeg(179.0f, -179.0f), -2.0f);

#if SWERVE_TEST_STAGE >= 1
    command = (Steering_In_s){.vx = 1000.0f};
    Steering_Solve(&command, continuous, target);
    check("aligned multi-turn encoders keep full drive", Steering_AlignmentScale(target, continuous), 1.0f);
    const float uneven[STEERING_MODULE_CNT] = {continuous[0] + 60.0f, continuous[1]};
    Steering_Solve(&command, uneven, target);
    const float common_scale = Steering_AlignmentScale(target, uneven);
    check("slower steer limits both wheels", common_scale, 0.5f);
    check("common scale keeps right wheel sign", common_scale * target[1].speed_rpm, -0.5f * forward_rpm);
    command = (Steering_In_s){.vy = 1000.0f};
    Steering_Solve(&command, zero, target);
    check("perpendicular wheels suppress propulsion", Steering_AlignmentScale(target, zero), 0.0f);
    command = (Steering_In_s){.vx = -1000.0f};
    Steering_Solve(&command, continuous, target);
    check("reverse equivalence does not cut aligned drive", Steering_AlignmentScale(target, continuous), 1.0f);
#endif

#if SWERVE_TEST_STAGE >= 2
    PowerMotorModel_s motor_model;
    PowerMotorModelInitM3508(&motor_model);
    const float current[STEERING_MODULE_CNT] = {12000.0f, -6000.0f};
    const float rpm[STEERING_MODULE_CNT] = {4500.0f, 3000.0f};
    check("zero drive budget removes both drive requests",
          PowerCalcDriveScale(&motor_model, current, rpm, STEERING_MODULE_CNT, 0.0f), 0.0f);
    check("unconstrained current is passed through",
          PowerCalcDriveScale(&motor_model, current, rpm, STEERING_MODULE_CNT, 300.0f), 1.0f);
    for (int budget = 12; budget <= 100; budget += 4)
    {
        const float scale = PowerCalcDriveScale(&motor_model, current, rpm, STEERING_MODULE_CNT, (float)budget);
        const float first = truncf(current[0] * scale);
        const float second = truncf(current[1] * scale);
        const float predicted = fmaxf(0, PowerMotorPredictPower(&motor_model, first, rpm[0]))
                              + fmaxf(0, PowerMotorPredictPower(&motor_model, second, rpm[1]));
        check("mixed motoring/braking respects modeled budget", predicted <= budget, 1.0f);
        check("mixed motoring/braking uses available power", predicted, (float)budget);
        check("one scale preserves drive to brake current ratio", fabsf(first + 2.0f * second) <= 1.0f, 1.0f);
    }
#endif

    printf("%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
