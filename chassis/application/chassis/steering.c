#include "steering.h"
#include <math.h>
#include <stddef.h>

#define RAD2DEG 57.295779513f
#define WHEEL_RADIUS_MM 61.1f
#define DRIVE_GEAR_RATIO 19.2032f
#define DRIVE_MAX_RPM 9000.0f
#define MANUAL_ACCEL_MMPS2 2000.0f
#define DRIVE_SPEED_HEADROOM_RPM 1800.0f
/* Provisional correction in the GM6020 encoder frame. */
#define STEER_ZERO_TRIM_DEG (-90.0f)

static const float rpm_per_mmps = 60.0f * DRIVE_GEAR_RATIO / (6.28318530718f * WHEEL_RADIUS_MM);

static const struct
{
    float x_mm;
    float y_mm;
    float zero_deg;
    float angle_direction;
    float drive_direction;
} modules[STEERING_MODULE_CNT] = {
    {+175.0f, +150.0f, 196.60928f + STEER_ZERO_TRIM_DEG, -1.0f, +1.0f}, /* 左前 */
    {-175.0f, -150.0f, 192.69818f + STEER_ZERO_TRIM_DEG, -1.0f, -1.0f}, /* 右后 */
};

float Steering_SpinRateForRotorRpm(float rotor_rpm)
{
    float max_radius_mm = 0.0f;
    for (size_t i = 0; i < STEERING_MODULE_CNT; ++i)
        max_radius_mm = fmaxf(max_radius_mm, hypotf(modules[i].x_mm, modules[i].y_mm));

    const float bounded_rpm = fmaxf(-DRIVE_MAX_RPM, fminf(rotor_rpm, DRIVE_MAX_RPM));
    return bounded_rpm / (max_radius_mm * rpm_per_mmps);
}

void Steering_ToBodyFrame(Steering_In_s *command, float offset_deg)
{
    const float angle = offset_deg * STEERING_DEG2RAD;
    const float cs = cosf(angle);
    const float sn = sinf(angle);
    const float vx = command->vx;

    command->vx = vx * cs - command->vy * sn;
    command->vy = vx * sn + command->vy * cs;
}

void Steering_RampTranslation(Steering_In_s *command,
                              const Steering_In_s *previous, float dt)
{
    /* Limit the ramp target to the usable speed so it decelerates as soon as the stick is released. */
    const float max_speed = DRIVE_MAX_RPM / rpm_per_mmps;
    const float speed = hypotf(command->vx, command->vy);
    const float scale = max_speed / fmaxf(max_speed, speed);
    const float dvx = command->vx * scale - previous->vx;
    const float dvy = command->vy * scale - previous->vy;
    const float delta = hypotf(dvx, dvy);
    const float max_delta = MANUAL_ACCEL_MMPS2 * dt;
    const float step = delta > max_delta ? max_delta / delta : 1.0f;

    command->vx = previous->vx + dvx * step;
    command->vy = previous->vy + dvy * step;
}

void Steering_Solve(const Steering_In_s *command,
                    const float raw_angle[STEERING_MODULE_CNT],
                    Steering_WheelTarget_s target[STEERING_MODULE_CNT])
{
    for (size_t i = 0; i < STEERING_MODULE_CNT; ++i)
    {
        const float vx = command->vx - command->w * modules[i].y_mm;
        const float vy = command->vy + command->w * modules[i].x_mm;
        const float speed = hypotf(vx, vy);

        if (speed == 0.0f)
        {
            target[i] = (Steering_WheelTarget_s){.angle_deg = raw_angle[i]};
            continue;
        }

        const float angle = atan2f(vy, vx) * RAD2DEG;
        const float raw_target = modules[i].zero_deg + angle * modules[i].angle_direction;
        float delta = remainderf(raw_target - raw_angle[i], 360.0f);
        float rpm = fminf(speed * rpm_per_mmps, DRIVE_MAX_RPM) * modules[i].drive_direction;

        /* 选择转舵不超过 90° 的等效解。 */
        if (fabsf(delta) > 90.0f)
        {
            delta -= copysignf(180.0f, delta);
            rpm = -rpm;
        }

        target[i] = (Steering_WheelTarget_s){raw_angle[i] + delta, rpm};
    }
}

float Steering_LimitWheelSpeed(float target_rpm, float measured_rpm)
{
    const float direction = copysignf(1.0f, target_rpm);
    const float forward_rpm = fmaxf(0.0f, direction * measured_rpm);
    const float limited_rpm = fminf(fabsf(target_rpm), forward_rpm + DRIVE_SPEED_HEADROOM_RPM);
    return direction * limited_rpm;
}

float Steering_AlignmentScale(const Steering_WheelTarget_s target[STEERING_MODULE_CNT],
                              const float raw_angle[STEERING_MODULE_CNT])
{
    float max_error_deg = 0.0f;
    for (size_t i = 0; i < STEERING_MODULE_CNT; ++i)
        max_error_deg = fmaxf(max_error_deg, fabsf(target[i].angle_deg - raw_angle[i]));

    if (max_error_deg >= 90.0f)
        return 0.0f;
    return fmaxf(0.0f, cosf(max_error_deg * STEERING_DEG2RAD));
}
