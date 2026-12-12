#pragma once

#include <math.h>
#include <stdint.h>

#define CHASSIS_MOTION_CAN_ID 0x315u
#define CHASSIS_SPIN_STOP_DURATION_S 1.0f

/* Single standard CAN frame, shared by the two STM32 boards. */
typedef struct
{
    int16_t vx_mmps;
    int16_t vy_mmps;
    int16_t wz_sixteenths_degps;
    uint16_t mode_and_heading;
} ChassisMotionFrame_s;

_Static_assert(sizeof(ChassisMotionFrame_s) == 8, "Chassis motion must fit in one CAN frame");

static inline int16_t ChassisMotionQuantize(float value)
{
    return (int16_t)roundf(fmaxf(-32768.0f, fminf(value, 32767.0f)));
}

static inline ChassisMotionFrame_s ChassisMotionEncode(int mode, float vx, float vy,
                                                       float wz, float heading_deg)
{
    if (mode < 0 || mode > 5 || !isfinite(vx) || !isfinite(vy) ||
        !isfinite(wz) || !isfinite(heading_deg))
        return (ChassisMotionFrame_s){0};

    const uint16_t heading = (uint16_t)roundf((remainderf(heading_deg, 360.0f) + 180.0f) * 20.0f);
    return (ChassisMotionFrame_s){ChassisMotionQuantize(vx), ChassisMotionQuantize(vy),
                                  ChassisMotionQuantize(wz * 16.0f), (uint16_t)((mode << 13) | heading)};
}

static inline float ChassisMotionHeadingDeg(ChassisMotionFrame_s frame)
{
    return (float)(frame.mode_and_heading & 0x1FFFu) * 0.05f - 180.0f;
}

static inline float ChassisSpinStopRemaining(float remaining_s, float elapsed_s)
{
    const float next = remaining_s - elapsed_s;
    return next > 0.000001f ? next : 0.0f;
}
