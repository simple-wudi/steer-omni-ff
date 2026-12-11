#pragma once

#include <math.h>
#include <stdint.h>

enum
{
    YAW_LINK_DISABLED = 0,
    YAW_LINK_RELATIVE,
    YAW_LINK_WORLD_HOLD,
};

#define YAW_HOLD_MAX_ERROR_DEG 30.0f
#define YAW_HOLD_MAX_RATE_RADPS 2.5f

typedef struct
{
    float target_deg;      // Relative joystick target, or world heading error in motor coordinates
    float world_rate_radps;
    uint32_t mode;
} YawLinkCommand_s;

typedef struct
{
    float motor_angle_deg;
    uint32_t online;
    uint32_t world_hold_active;
} YawLinkFeedback_s;

_Static_assert(sizeof(YawLinkCommand_s) == 12 && sizeof(YawLinkFeedback_s) == 12,
               "Yaw CAN payload layout must match on both boards");

static inline float YawLinkHeadingErrorDeg(float entry_heading, float measured_heading)
{
    return remainderf(entry_heading - measured_heading, 360.0f);
}
