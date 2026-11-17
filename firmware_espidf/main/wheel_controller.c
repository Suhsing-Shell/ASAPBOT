#include "wheel_controller.h"

#include <math.h>
#include <string.h>

void wheel_controller_reset(wheel_controller_state_t *state)
{
    memset(state, 0, sizeof(*state));
}

bool wheel_controller_step(wheel_controller_state_t *state, float error,
                           float feedforward, float dt_s,
                           float duty_limit,
                           const wheel_controller_config_t *config,
                           float *duty_output)
{
    if (state == NULL || config == NULL || duty_output == NULL
        || !isfinite(error) || !isfinite(feedforward) || !isfinite(dt_s)
        || !isfinite(duty_limit) || dt_s <= 0.0f || duty_limit <= 0.0f
        || !isfinite(config->kp) || !isfinite(config->ki)
        || !isfinite(config->kd)
        || !isfinite(config->derivative_filter_tau_s)
        || config->derivative_filter_tau_s <= 0.0f
        || !isfinite(config->anti_windup_gain)
        || config->anti_windup_gain < 0.0f
        || config->anti_windup_gain > 1.0f
        || !isfinite(config->integral_output_limit)
        || config->integral_output_limit <= 0.0f) {
        return false;
    }

    const float integral_candidate = state->integral_output
        + 0.5f * config->ki * dt_s
            * (error + state->previous_error);
    /* Bilinear discretization of a first-order filtered derivative. */
    const float derivative_a =
        (2.0f * config->derivative_filter_tau_s - dt_s)
        / (2.0f * config->derivative_filter_tau_s + dt_s);
    const float derivative_b =
        2.0f * config->kd
        / (2.0f * config->derivative_filter_tau_s + dt_s);
    const float derivative_output = derivative_a * state->derivative_output
        + derivative_b * (error - state->previous_error);
    const float unsaturated = feedforward + config->kp * error
        + integral_candidate + derivative_output;
    const float saturated = fminf(fmaxf(unsaturated, 0.0f), duty_limit);

    /* Back-calculation corrects the integral state in duty-cycle units. */
    state->integral_output = integral_candidate
        + config->anti_windup_gain * (saturated - unsaturated);
    state->integral_output = fminf(
        fmaxf(state->integral_output, -config->integral_output_limit),
        config->integral_output_limit
    );
    state->derivative_output = derivative_output;
    state->previous_error = error;
    *duty_output = saturated;
    return true;
}
