#pragma once

#define STEERING_MODULE_CNT 2
#define STEERING_DEG2RAD 0.01745329252f

#ifndef SWERVE_TEST_STAGE
#define SWERVE_TEST_STAGE 0
#endif

/* x 向前，y 向左。线速度为 mm/s，逆时针角速度为 rad/s。 */
typedef struct
{
    float vx;
    float vy;
    float w;
} Steering_In_s;

typedef struct
{
    float angle_deg;  /* GM6020 连续角目标 */
    float speed_rpm;  /* M3508 转子转速目标 */
} Steering_WheelTarget_s;

void Steering_ToBodyFrame(Steering_In_s *command, float offset_deg);
float Steering_SpinRateForRotorRpm(float rotor_rpm);
void Steering_RampTranslation(Steering_In_s *command,
                              const Steering_In_s *previous, float dt);
void Steering_Solve(const Steering_In_s *command,
                    const float raw_angle[STEERING_MODULE_CNT],
                    Steering_WheelTarget_s target[STEERING_MODULE_CNT]);
float Steering_LimitWheelSpeed(float target_rpm, float measured_rpm);
float Steering_AlignmentScale(const Steering_WheelTarget_s target[STEERING_MODULE_CNT],
                              const float raw_angle[STEERING_MODULE_CNT]);
