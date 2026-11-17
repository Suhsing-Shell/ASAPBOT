#pragma once

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float derivative_filter_tau_s;
    float anti_windup_gain;
    float integral_output_limit;
} wheel_controller_config_t;

typedef struct {
    float integral_output;
    float derivative_output;
    float previous_error;
    int direction;
} wheel_controller_state_t;

void wheel_controller_reset(wheel_controller_state_t *state);
bool wheel_controller_step(wheel_controller_state_t *state, float error,
                           float feedforward, float dt_s,
                           float duty_limit,
                           const wheel_controller_config_t *config,
                           float *duty_output);
