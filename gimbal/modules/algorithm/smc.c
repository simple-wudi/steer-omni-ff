#include "smc.h"
#include <math.h>

/* Sichuan Sliding: linear surface and exponential reaching law.
 * EGA: optional fractional terminal error, regularized here near zero.
 * No integrator, numerical target derivative, or position dead zone. */
float SMCTrackCalculate(const SMCConfig *cfg, float error, float error_velocity,
                        float reference_acceleration)
{
    if (!cfg || !isfinite(error) || !isfinite(error_velocity) ||
        !isfinite(reference_acceleration) ||
        !isfinite(cfg->c) || cfg->c <= 0 ||
        !isfinite(cfg->k) || cfg->k <= 0 ||
        !isfinite(cfg->epsilon) || cfg->epsilon < 0 ||
        !isfinite(cfg->boundary) || cfg->boundary <= 0 ||
        !isfinite(cfg->inertia) || cfg->inertia <= 0 ||
        !isfinite(cfg->max_torque) || cfg->max_torque <= 0 ||
        !isfinite(cfg->terminal_gain) || cfg->terminal_gain < 0)
        return 0;

    float surface_error = cfg->c * error;
    float surface_slope = cfg->c;
    if (cfg->terminal_gain > 0)
    {
        if (!isfinite(cfg->terminal_exponent) || cfg->terminal_exponent <= 0 ||
            cfg->terminal_exponent >= 1 || !isfinite(cfg->terminal_smoothing) ||
            cfg->terminal_smoothing <= 0)
            return 0;

        /* g(e)=e*(e^2+d^2)^((r-1)/2), analytic derivative stays finite at zero. */
        float error_squared = error * error;
        float smoothing_squared = cfg->terminal_smoothing * cfg->terminal_smoothing;
        float base = error_squared + smoothing_squared;
        if (!isfinite(base) || base <= 0)
            return 0;
        float power = powf(base, (cfg->terminal_exponent - 1) * 0.5f);
        float terminal_error = error * power;
        float terminal_slope = power *
            (smoothing_squared / base + cfg->terminal_exponent * (error_squared / base));
        surface_error += cfg->terminal_gain * terminal_error;
        surface_slope += cfg->terminal_gain * terminal_slope;
    }

    float sliding_surface = error_velocity + surface_error;
    if (!isfinite(sliding_surface) || !isfinite(surface_slope))
        return 0;

    /* Independent boundary width and switching gain; continuous at +/-boundary. */
    float switching_value;
    if (sliding_surface >= cfg->boundary)
        switching_value = 1;
    else if (sliding_surface <= -cfg->boundary)
        switching_value = -1;
    else
        switching_value = sliding_surface / cfg->boundary;

    float torque_ref = cfg->inertia * (reference_acceleration -
        surface_slope * error_velocity - cfg->k * sliding_surface -
        cfg->epsilon * switching_value);
    if (!isfinite(torque_ref))
        return 0;
    if (torque_ref > cfg->max_torque)
        torque_ref = cfg->max_torque;
    if (torque_ref < -cfg->max_torque)
        torque_ref = -cfg->max_torque;
    return torque_ref;
}

float SMCHoldCalculate(const SMCConfig *cfg, float error, float velocity)
{
    return SMCTrackCalculate(cfg, error, velocity, 0);
}
