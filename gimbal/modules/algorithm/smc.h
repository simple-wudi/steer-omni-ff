#pragma once
/* C sliding-mode controller: rad, rad/s, rad/s^2, Nm.
 * Linear exponential SMC for terminal_gain=0; optional regularized terminal surface.
 * Reference derivatives are supplied by the application in physical units. */
typedef struct {
    float c, k, epsilon, boundary, inertia, max_torque;
    float terminal_gain, terminal_exponent, terminal_smoothing;
} SMCConfig;
float SMCTrackCalculate(const SMCConfig *cfg, float error, float error_velocity,
                        float reference_acceleration);
float SMCHoldCalculate(const SMCConfig *cfg, float error, float velocity);
