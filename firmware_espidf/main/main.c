#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bmi160.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2cdev.h"
#include "navigation_math.h"
#include "robot_config.h"
#include "trajectory_planner.h"
#include "vl53l0x.h"
#include "wheel_controller.h"

#define TAG "asapbot"
#define PI_F 3.14159265358979323846f
#define RAD_PER_DEG (PI_F / 180.0f)
#define MAX_MOTOR_DUTY 8191U
#define ENCODER_COUNT 2U

typedef enum {
    WHEEL_LEFT = 0,
    WHEEL_RIGHT = 1,
} wheel_id_t;

typedef struct {
    int64_t timestamp_us;
    float gyro_z_rad_s;
    float accel_x_m_s2;
    float accel_y_m_s2;
    float accel_z_m_s2;
    bool valid;
    bool impact;
} imu_sample_t;

typedef struct {
    int64_t left_timestamp_us;
    int64_t right_timestamp_us;
    int64_t forward_timestamp_us;
    float left_clearance_m;
    float right_clearance_m;
    float forward_range_m;
    float head_angle_rad;
    float wall_range_m[2];
    float wall_beam_angle_rad[2];
    int64_t wall_measurement_timestamp_us[2];
    nav_line_t wall_lines[2];
    float preview_curvature[TOF_SCAN_PREVIEW_BINS];
    bool preview_valid[TOF_SCAN_PREVIEW_BINS];
    float lateral_error_m;
    float heading_error_rad;
    size_t scan_point_count;
    bool left_valid;
    bool right_valid;
    bool forward_valid;
    bool navigation_valid;
    bool fault;
} sensor_state_t;

typedef struct {
    nav_point_t point;
    int64_t timestamp_us;
} scan_point_entry_t;

typedef struct {
    gpio_num_t pin_a;
    gpio_num_t pin_b;
    int sign;
} encoder_config_t;

static const encoder_config_t s_encoder_config[ENCODER_COUNT] = {
    [WHEEL_LEFT] = {
        .pin_a = GPIO_ENCODER_LEFT_A,
        .pin_b = GPIO_ENCODER_LEFT_B,
        .sign = ENCODER_LEFT_SIGN,
    },
    [WHEEL_RIGHT] = {
        .pin_a = GPIO_ENCODER_RIGHT_A,
        .pin_b = GPIO_ENCODER_RIGHT_B,
        .sign = ENCODER_RIGHT_SIGN,
    },
};

static const gpio_num_t s_stepper_pins[4] = {
    GPIO_STEPPER_IN1,
    GPIO_STEPPER_IN2,
    GPIO_STEPPER_IN3,
    GPIO_STEPPER_IN4,
};

static const uint8_t s_half_step_sequence[8] = {
    0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9,
};

static const int8_t s_quadrature_delta[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0,
};

static bmi160_t s_imu;
static i2c_master_bus_handle_t s_tof_bus;
static vl53l0x_handle_t s_tof_front;
static vl53l0x_handle_t s_tof_rear;
static QueueHandle_t s_imu_queue;
static QueueHandle_t s_sensor_queue;
static portMUX_TYPE s_encoder_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_pose_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t s_encoder_count[ENCODER_COUNT];
static volatile uint8_t s_encoder_state[ENCODER_COUNT];
static volatile int32_t s_stepper_position_steps;
static volatile bool s_stepper_fault;
static nav_pose_t s_pose;
static nav_track_t s_track;
static scan_point_entry_t s_scan_points[TOF_SCAN_POINT_CAPACITY];
static nav_point_t s_left_fit_points[TOF_SCAN_POINT_CAPACITY];
static nav_point_t s_right_fit_points[TOF_SCAN_POINT_CAPACITY];
static size_t s_scan_point_count;
static size_t s_scan_write_index;
static bool s_motor_stop_error_reported;
static const ledc_channel_t s_left_motor_channel = LEDC_CHANNEL_0;
static const ledc_channel_t s_right_motor_channel = LEDC_CHANNEL_1;
static const wheel_controller_config_t s_wheel_controller_config[2] = {
    [WHEEL_LEFT] = {
        .kp = MOTOR_LEFT_SPEED_KP,
        .ki = MOTOR_LEFT_SPEED_KI,
        .kd = MOTOR_LEFT_SPEED_KD,
        .derivative_filter_tau_s = MOTOR_DERIVATIVE_FILTER_TAU_S,
        .anti_windup_gain = MOTOR_ANTI_WINDUP_GAIN,
        .integral_output_limit = MOTOR_SPEED_INTEGRAL_OUTPUT_LIMIT,
    },
    [WHEEL_RIGHT] = {
        .kp = MOTOR_RIGHT_SPEED_KP,
        .ki = MOTOR_RIGHT_SPEED_KI,
        .kd = MOTOR_RIGHT_SPEED_KD,
        .derivative_filter_tau_s = MOTOR_DERIVATIVE_FILTER_TAU_S,
        .anti_windup_gain = MOTOR_ANTI_WINDUP_GAIN,
        .integral_output_limit = MOTOR_SPEED_INTEGRAL_OUTPUT_LIMIT,
    },
};

static int32_t stepper_scan_limit_steps(void)
{
    const float steps = STEPPER_SCAN_LIMIT_DEG
        * STEPPER_HALF_STEPS_PER_OUTPUT_REV / 360.0f;
    return (int32_t)lroundf(steps);
}

static float encoder_counts_per_wheel_revolution(void)
{
    return ENCODER_LINES_PER_MOTOR_REV
        * ENCODER_COUNTS_PER_LINE_REVOLUTION
        * ENCODER_MOTOR_TO_WHEEL_RATIO;
}

static nav_pose_t pose_snapshot(void)
{
    nav_pose_t pose;
    portENTER_CRITICAL(&s_pose_mux);
    pose = s_pose;
    portEXIT_CRITICAL(&s_pose_mux);
    return pose;
}

static void pose_publish(const nav_pose_t *pose)
{
    portENTER_CRITICAL(&s_pose_mux);
    s_pose = *pose;
    portEXIT_CRITICAL(&s_pose_mux);
}

static void append_scan_point(float x_m, float y_m, int64_t timestamp_us)
{
    scan_point_entry_t *entry = &s_scan_points[s_scan_write_index];
    entry->point.x_m = x_m;
    entry->point.y_m = y_m;
    entry->timestamp_us = timestamp_us;
    s_scan_write_index = (s_scan_write_index + 1U)
        % TOF_SCAN_POINT_CAPACITY;
    if (s_scan_point_count < TOF_SCAN_POINT_CAPACITY) {
        ++s_scan_point_count;
    }
}

static void fit_scan_walls(sensor_state_t *state, const nav_pose_t *pose,
                           int64_t now_us)
{
    size_t left_count = 0;
    size_t right_count = 0;
    float left_bin_sum[TOF_SCAN_PREVIEW_BINS] = {0.0f};
    float right_bin_sum[TOF_SCAN_PREVIEW_BINS] = {0.0f};
    uint16_t left_bin_count[TOF_SCAN_PREVIEW_BINS] = {0};
    uint16_t right_bin_count[TOF_SCAN_PREVIEW_BINS] = {0};
    const float cosine = cosf(pose->theta_rad);
    const float sine = sinf(pose->theta_rad);
    const int64_t max_age_us =
        (int64_t)TOF_SCAN_POINT_MAX_AGE_MS * 1000;

    for (size_t i = 0; i < s_scan_point_count; ++i) {
        const size_t index = (s_scan_write_index
            + TOF_SCAN_POINT_CAPACITY - s_scan_point_count + i)
            % TOF_SCAN_POINT_CAPACITY;
        const scan_point_entry_t *entry = &s_scan_points[index];
        const int64_t age_us = now_us - entry->timestamp_us;
        if (age_us < 0 || age_us > max_age_us) {
            continue;
        }

        const float dx = entry->point.x_m - pose->x_m;
        const float dy = entry->point.y_m - pose->y_m;
        const float local_x = cosine * dx + sine * dy;
        const float local_y = -sine * dx + cosine * dy;
        if (fabsf(local_x) > TOF_SCAN_FIT_WINDOW_X_M) {
            continue;
        }

        if (local_y > TOF_SCAN_FIT_MIN_SIDE_M
            && left_count < TOF_SCAN_POINT_CAPACITY) {
            s_left_fit_points[left_count++] = (nav_point_t) {
                .x_m = local_x,
                .y_m = local_y,
            };
        } else if (local_y < -TOF_SCAN_FIT_MIN_SIDE_M
                   && right_count < TOF_SCAN_POINT_CAPACITY) {
            s_right_fit_points[right_count++] = (nav_point_t) {
                .x_m = local_x,
                .y_m = local_y,
            };
        }

        const float preview_position =
            (local_x - TOF_SCAN_PREVIEW_START_M)
            / TOF_SCAN_PREVIEW_STEP_M;
        if (preview_position >= 0.0f
            && preview_position < TOF_SCAN_PREVIEW_BINS) {
            const size_t bin = (size_t)preview_position;
            if (local_y > TOF_SCAN_FIT_MIN_SIDE_M) {
                left_bin_sum[bin] += local_y;
                ++left_bin_count[bin];
            } else if (local_y < -TOF_SCAN_FIT_MIN_SIDE_M) {
                right_bin_sum[bin] += local_y;
                ++right_bin_count[bin];
            }
        }
    }

    nav_line_t left_local = {0};
    nav_line_t right_local = {0};
    float left_rms = 0.0f;
    float right_rms = 0.0f;
    const bool left_fitted = nav_fit_tls(
        s_left_fit_points, left_count, TOF_SCAN_FIT_MIN_POINTS,
        TOF_SCAN_FIT_MAX_RMS_M, &left_local, &left_rms
    );
    const bool right_fitted = nav_fit_tls(
        s_right_fit_points, right_count, TOF_SCAN_FIT_MIN_POINTS,
        TOF_SCAN_FIT_MAX_RMS_M, &right_local, &right_rms
    );
    (void)left_rms;
    (void)right_rms;

    state->wall_lines[0] = (nav_line_t) {0};
    state->wall_lines[1] = (nav_line_t) {0};
    if (left_fitted) {
        nav_line_local_to_global(
            &left_local, pose, &state->wall_lines[0]
        );
    }
    if (right_fitted) {
        nav_line_local_to_global(
            &right_local, pose, &state->wall_lines[1]
        );
    }

    nav_geometry_t geometry = {0};
    state->navigation_valid = left_fitted && right_fitted
        && nav_compute_geometry(&left_local, &right_local, &geometry);
    if (state->navigation_valid) {
        state->lateral_error_m = geometry.lateral_error_m;
        state->heading_error_rad = geometry.heading_error_rad;
    }

    float centerline[TOF_SCAN_PREVIEW_BINS] = {0.0f};
    bool centerline_valid[TOF_SCAN_PREVIEW_BINS] = {false};
    for (size_t i = 0; i < TOF_SCAN_PREVIEW_BINS; ++i) {
        if (left_bin_count[i] >= 2 && right_bin_count[i] >= 2) {
            const float left_y = left_bin_sum[i] / left_bin_count[i];
            const float right_y = right_bin_sum[i] / right_bin_count[i];
            centerline[i] = 0.5f * (left_y + right_y);
            centerline_valid[i] = true;
        } else if (left_fitted && right_fitted
                   && fabsf(left_local.b) >= 0.2f
                   && fabsf(right_local.b) >= 0.2f) {
            const float x = TOF_SCAN_PREVIEW_START_M
                + i * TOF_SCAN_PREVIEW_STEP_M;
            const float left_y = -(left_local.a * x + left_local.c)
                / left_local.b;
            const float right_y = -(right_local.a * x + right_local.c)
                / right_local.b;
            centerline[i] = 0.5f * (left_y + right_y);
        }
        state->preview_valid[i] = false;
        state->preview_curvature[i] = 0.0f;
    }

    for (size_t i = 1; i + 1 < TOF_SCAN_PREVIEW_BINS; ++i) {
        if (!centerline_valid[i - 1] || !centerline_valid[i]
            || !centerline_valid[i + 1]) {
            continue;
        }
        const float x0 = TOF_SCAN_PREVIEW_START_M
            + (i - 1) * TOF_SCAN_PREVIEW_STEP_M;
        const float x1 = x0 + TOF_SCAN_PREVIEW_STEP_M;
        const float x2 = x1 + TOF_SCAN_PREVIEW_STEP_M;
        state->preview_curvature[i] = nav_curvature_three_points(
            (nav_point_t) {.x_m = x0, .y_m = centerline[i - 1]},
            (nav_point_t) {.x_m = x1, .y_m = centerline[i]},
            (nav_point_t) {.x_m = x2, .y_m = centerline[i + 1]}
        );
        state->preview_valid[i] =
            isfinite(state->preview_curvature[i]);
    }

    state->scan_point_count = s_scan_point_count;
}

static void motor_stop(void)
{
    bool failed = false;
    if (ledc_set_duty(LEDC_LOW_SPEED_MODE, s_left_motor_channel, 0) != ESP_OK) {
        failed = true;
    }
    if (ledc_update_duty(LEDC_LOW_SPEED_MODE, s_left_motor_channel) != ESP_OK) {
        failed = true;
    }
    if (ledc_set_duty(LEDC_LOW_SPEED_MODE, s_right_motor_channel, 0) != ESP_OK) {
        failed = true;
    }
    if (ledc_update_duty(LEDC_LOW_SPEED_MODE, s_right_motor_channel) != ESP_OK) {
        failed = true;
    }
    if (gpio_set_level(GPIO_MOTOR_STBY, 0) != ESP_OK) {
        failed = true;
    }

    if (failed && !s_motor_stop_error_reported) {
        ESP_LOGE(TAG, "Failed to command TB6612 stop");
        s_motor_stop_error_reported = true;
    } else if (!failed) {
        s_motor_stop_error_reported = false;
    }
}

static esp_err_t set_motor_output(wheel_id_t wheel, float target_m_s,
                                  float measured_m_s, float dt_s,
                                  wheel_controller_state_t *controller)
{
    const bool left = wheel == WHEEL_LEFT;
    const ledc_channel_t channel = left
        ? s_left_motor_channel : s_right_motor_channel;
    const gpio_num_t pin_a = left ? GPIO_MOTOR_LEFT_IN1 : GPIO_MOTOR_RIGHT_IN1;
    const gpio_num_t pin_b = left ? GPIO_MOTOR_LEFT_IN2 : GPIO_MOTOR_RIGHT_IN2;
    const float magnitude = fabsf(target_m_s);

    if (magnitude < 0.001f) {
        wheel_controller_reset(controller);
        ESP_RETURN_ON_ERROR(gpio_set_level(pin_a, 0), TAG, "motor direction A");
        ESP_RETURN_ON_ERROR(gpio_set_level(pin_b, 0), TAG, "motor direction B");
        ESP_RETURN_ON_ERROR(ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, 0),
                            TAG, "motor PWM");
        return ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
    }

    const float direction = target_m_s > 0.0f ? 1.0f : -1.0f;
    if (controller->direction != (int)direction) {
        wheel_controller_reset(controller);
        controller->direction = (int)direction;
    }
    const float error = magnitude - direction * measured_m_s;
    const float speed_per_duty = left
        ? MOTOR_LEFT_K_ESC_MPS_PER_DUTY
        : MOTOR_RIGHT_K_ESC_MPS_PER_DUTY;
    const float deadzone = left
        ? MOTOR_LEFT_DEADZONE_FRACTION
        : MOTOR_RIGHT_DEADZONE_FRACTION;
    const float feedforward = deadzone + magnitude / speed_per_duty;
    float duty_fraction = 0.0f;
    if (!wheel_controller_step(
            controller, error, feedforward, dt_s,
            MOTOR_PWM_MAX_FRACTION, &s_wheel_controller_config[wheel],
            &duty_fraction)) {
        ESP_LOGE(TAG, "Invalid wheel PID input or configuration");
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t duty = (uint32_t)lroundf(
        duty_fraction * MAX_MOTOR_DUTY
    );

    const int level_a = direction > 0.0f ? 1 : 0;
    const int level_b = direction > 0.0f ? 0 : 1;
    ESP_RETURN_ON_ERROR(gpio_set_level(pin_a, level_a), TAG, "motor direction A");
    ESP_RETURN_ON_ERROR(gpio_set_level(pin_b, level_b), TAG, "motor direction B");
    ESP_RETURN_ON_ERROR(ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty),
                        TAG, "motor PWM");
    return ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}

static esp_err_t motor_init(void)
{
    const gpio_config_t output_config = {
        .pin_bit_mask = (1ULL << GPIO_MOTOR_STBY)
            | (1ULL << GPIO_MOTOR_LEFT_IN1)
            | (1ULL << GPIO_MOTOR_LEFT_IN2)
            | (1ULL << GPIO_MOTOR_RIGHT_IN1)
            | (1ULL << GPIO_MOTOR_RIGHT_IN2),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&output_config), TAG, "motor GPIO");
    ESP_RETURN_ON_ERROR(gpio_set_level(GPIO_MOTOR_STBY, 0), TAG, "TB6612 standby");

    const ledc_timer_config_t motor_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_13_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = MOTOR_PWM_FREQUENCY_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&motor_timer), TAG, "motor PWM timer");

    const ledc_channel_config_t channels[2] = {
        {
            .gpio_num = GPIO_MOTOR_LEFT_PWM,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_left_motor_channel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        },
        {
            .gpio_num = GPIO_MOTOR_RIGHT_PWM,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_right_motor_channel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        },
    };
    for (size_t i = 0; i < sizeof(channels) / sizeof(channels[0]); ++i) {
        ESP_RETURN_ON_ERROR(ledc_channel_config(&channels[i]), TAG, "motor PWM channel");
    }

    motor_stop();
    return ESP_OK;
}

static esp_err_t stepper_init(void)
{
    uint64_t pin_mask = 0;
    for (size_t i = 0; i < 4; ++i) {
        pin_mask |= 1ULL << s_stepper_pins[i];
    }

    const gpio_config_t output_config = {
        .pin_bit_mask = pin_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&output_config), TAG, "stepper GPIO");
    for (size_t i = 0; i < 4; ++i) {
        ESP_RETURN_ON_ERROR(gpio_set_level(s_stepper_pins[i], 0), TAG, "stepper coil");
    }
    return ESP_OK;
}

static esp_err_t emergency_stop_init(void)
{
#if ROBOT_ESTOP_ENABLE
    const gpio_config_t input_config = {
        .pin_bit_mask = 1ULL << GPIO_ESTOP,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&input_config);
#else
    return ESP_OK;
#endif
}

static bool emergency_stop_active(void)
{
#if ROBOT_ESTOP_ENABLE
    return gpio_get_level(GPIO_ESTOP) == ROBOT_ESTOP_ACTIVE_LEVEL;
#else
    return false;
#endif
}

static void encoder_gpio_isr(void *arg)
{
    const wheel_id_t wheel = (wheel_id_t)(uintptr_t)arg;
    const encoder_config_t *config = &s_encoder_config[wheel];
    const uint8_t new_state = (uint8_t)(
        (gpio_get_level(config->pin_a) << 1)
        | gpio_get_level(config->pin_b)
    );

    portENTER_CRITICAL_ISR(&s_encoder_mux);
    const uint8_t old_state = s_encoder_state[wheel];
    const uint8_t transition = (uint8_t)((old_state << 2) | new_state);
    s_encoder_state[wheel] = new_state;
    s_encoder_count[wheel] += s_quadrature_delta[transition] * config->sign;
    portEXIT_CRITICAL_ISR(&s_encoder_mux);
}

static esp_err_t encoders_init(void)
{
    const uint64_t pin_mask = (1ULL << GPIO_ENCODER_LEFT_A)
        | (1ULL << GPIO_ENCODER_LEFT_B)
        | (1ULL << GPIO_ENCODER_RIGHT_A)
        | (1ULL << GPIO_ENCODER_RIGHT_B);
    const gpio_config_t input_config = {
        .pin_bit_mask = pin_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&input_config), TAG, "encoder GPIO");
    ESP_RETURN_ON_ERROR(gpio_install_isr_service(0),
                        TAG, "encoder ISR service");

    for (size_t i = 0; i < ENCODER_COUNT; ++i) {
        s_encoder_state[i] = (uint8_t)(
            (gpio_get_level(s_encoder_config[i].pin_a) << 1)
            | gpio_get_level(s_encoder_config[i].pin_b)
        );
        ESP_RETURN_ON_ERROR(
            gpio_isr_handler_add(
                s_encoder_config[i].pin_a,
                encoder_gpio_isr,
                (void *)(uintptr_t)i
            ),
            TAG, "encoder A ISR"
        );
        ESP_RETURN_ON_ERROR(
            gpio_isr_handler_add(
                s_encoder_config[i].pin_b,
                encoder_gpio_isr,
                (void *)(uintptr_t)i
            ),
            TAG, "encoder B ISR"
        );
    }
    return ESP_OK;
}

static int64_t encoder_snapshot(wheel_id_t wheel)
{
    int64_t count;
    portENTER_CRITICAL(&s_encoder_mux);
    count = s_encoder_count[wheel];
    portEXIT_CRITICAL(&s_encoder_mux);
    return count;
}

static esp_err_t stepper_write_phase(uint8_t phase)
{
    for (size_t i = 0; i < 4; ++i) {
        const esp_err_t err = gpio_set_level(
            s_stepper_pins[i], (phase >> i) & 1U
        );
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static void stepper_task(void *arg)
{
    (void)arg;
    const int32_t scan_limit = stepper_scan_limit_steps();
    int direction = 1;
    int phase = 0;

    ESP_LOGW(TAG,
             "Sensor head starts at software zero; center the head before power-up");

    for (;;) {
        const int32_t position = s_stepper_position_steps;
        if (position >= scan_limit) {
            direction = -1;
        } else if (position <= -scan_limit) {
            direction = 1;
        }

        phase = (phase + direction + 8) % 8;
        const esp_err_t err = stepper_write_phase(s_half_step_sequence[phase]);
        if (err != ESP_OK) {
            if (!s_stepper_fault) {
                ESP_LOGE(TAG, "Stepper GPIO output failed: %s",
                         esp_err_to_name(err));
            }
            s_stepper_fault = true;
        } else {
            s_stepper_position_steps += direction * STEPPER_DIRECTION_SIGN;
        }
        vTaskDelay(pdMS_TO_TICKS(ROBOT_STEPPER_PERIOD_MS));
    }
}

static esp_err_t imu_init(void)
{
    ESP_RETURN_ON_ERROR(i2cdev_init(), TAG, "BMI160 I2C helper");
    memset(&s_imu, 0, sizeof(s_imu));
    ESP_RETURN_ON_ERROR(
        bmi160_init(
            &s_imu,
            BMI160_I2C_ADDRESS,
            I2C_NUM_0,
            GPIO_IMU_SDA,
            GPIO_IMU_SCL
        ),
        TAG, "BMI160 init"
    );

    const bmi160_conf_t config = {
        .accRange = BMI160_ACC_RANGE_4G,
        .accOdr = BMI160_ACC_ODR_100HZ,
        .accMode = BMI160_PMU_ACC_NORMAL,
        .accAvg = BMI160_ACC_LP_AVG_2,
        .accUs = 0,
        .gyrRange = BMI160_GYR_RANGE_250DPS,
        .gyrOdr = BMI160_GYR_ODR_100HZ,
        .gyrMode = BMI160_PMU_GYR_NORMAL,
    };
    return bmi160_start(&s_imu, &config);
}

static esp_err_t tof_sensor_configure(vl53l0x_handle_t sensor)
{
    ESP_RETURN_ON_ERROR(
        vl53l0x_set_profile(sensor, VL53L0X_PROFILE_HIGH_SPEED),
        TAG, "ToF profile"
    );
    ESP_RETURN_ON_ERROR(
        vl53l0x_set_mode(sensor, VL53L0X_MODE_CONTINUOUS_TIMED),
        TAG, "ToF mode"
    );
    ESP_RETURN_ON_ERROR(
        vl53l0x_set_timing_budget(sensor, TOF_TIMING_BUDGET_US),
        TAG, "ToF timing budget"
    );
    ESP_RETURN_ON_ERROR(
        vl53l0x_set_inter_measurement(sensor, TOF_INTER_MEASUREMENT_MS),
        TAG, "ToF interval"
    );
    return vl53l0x_start_measurement(sensor);
}

static esp_err_t tof_init(void)
{
    const gpio_config_t xshut_config = {
        .pin_bit_mask = (1ULL << GPIO_TOF_FRONT_XSHUT)
            | (1ULL << GPIO_TOF_REAR_XSHUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&xshut_config), TAG, "ToF XSHUT GPIO");
    ESP_RETURN_ON_ERROR(gpio_set_level(GPIO_TOF_FRONT_XSHUT, 0), TAG, "front XSHUT");
    ESP_RETURN_ON_ERROR(gpio_set_level(GPIO_TOF_REAR_XSHUT, 0), TAG, "rear XSHUT");
    vTaskDelay(pdMS_TO_TICKS(10));

    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = GPIO_TOF_SDA,
        .scl_io_num = GPIO_TOF_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_RETURN_ON_ERROR(
        i2c_new_master_bus(&bus_config, &s_tof_bus),
        TAG, "ToF I2C bus"
    );

    ESP_RETURN_ON_ERROR(gpio_set_level(GPIO_TOF_FRONT_XSHUT, 1), TAG, "front wake");
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(
        vl53l0x_create(&s_tof_front, s_tof_bus),
        TAG, "front create"
    );
    ESP_RETURN_ON_ERROR(vl53l0x_init(s_tof_front), TAG, "front init");
    ESP_RETURN_ON_ERROR(
        vl53l0x_set_address(s_tof_front, s_tof_bus, TOF_FRONT_I2C_ADDRESS),
        TAG, "front address"
    );
    ESP_RETURN_ON_ERROR(
        tof_sensor_configure(s_tof_front),
        TAG, "front ranging"
    );

    ESP_RETURN_ON_ERROR(gpio_set_level(GPIO_TOF_REAR_XSHUT, 1), TAG, "rear wake");
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(
        vl53l0x_create(&s_tof_rear, s_tof_bus),
        TAG, "rear create"
    );
    ESP_RETURN_ON_ERROR(vl53l0x_init(s_tof_rear), TAG, "rear init");
    return tof_sensor_configure(s_tof_rear);
}

static void imu_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(ROBOT_IMU_PERIOD_MS);

    for (;;) {
        bmi160_result_t result = {0};
        const esp_err_t err = bmi160_read_data(&s_imu, &result);
        if (err == ESP_OK) {
            const float ax = IMU_ACCEL_X_SIGN * result.accX * IMU_GRAVITY_M_S2;
            const float ay = IMU_ACCEL_Y_SIGN * result.accY * IMU_GRAVITY_M_S2;
            const float az = IMU_ACCEL_Z_SIGN * result.accZ * IMU_GRAVITY_M_S2;
            const float accel_delta = fabsf(
                sqrtf(ax * ax + ay * ay + az * az) - IMU_GRAVITY_M_S2
            );
            const imu_sample_t sample = {
                .timestamp_us = esp_timer_get_time(),
                .gyro_z_rad_s = IMU_GYRO_Z_SIGN
                    * result.gyroZ * RAD_PER_DEG,
                .accel_x_m_s2 = ax,
                .accel_y_m_s2 = ay,
                .accel_z_m_s2 = az,
                .valid = true,
                .impact = accel_delta >= IMU_COLLISION_DELTA_M_S2,
            };
            xQueueOverwrite(s_imu_queue, &sample);
        } else {
            ESP_LOGE(TAG, "BMI160 read failed: %s", esp_err_to_name(err));
        }
        vTaskDelayUntil(&last_wake, period);
    }
}

static bool read_tof_if_ready(vl53l0x_handle_t sensor,
                              vl53l0x_data_t *data,
                              bool *valid)
{
    bool ready = false;
    esp_err_t err = vl53l0x_get_ready(sensor, &ready);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ToF ready check failed: %s", esp_err_to_name(err));
        return false;
    }
    if (!ready) {
        return true;
    }

    err = vl53l0x_get_data(sensor, data);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ToF read failed: %s", esp_err_to_name(err));
        return false;
    }
    *valid = data->valid
        && data->range_status == 0
        && data->distance_mm >= TOF_FILTER_MIN_DISTANCE_M * 1000.0f
        && data->distance_mm <= TOF_FILTER_MAX_DISTANCE_M * 1000.0f;
    return true;
}

static void update_side_range(sensor_state_t *state, bool left, float distance_m,
                              int64_t timestamp_us)
{
    float *clearance = left
        ? &state->left_clearance_m : &state->right_clearance_m;
    int64_t *timestamp = left
        ? &state->left_timestamp_us : &state->right_timestamp_us;
    *clearance = isfinite(*clearance)
        ? (1.0f - TOF_FILTER_ALPHA) * *clearance
            + TOF_FILTER_ALPHA * distance_m
        : distance_m;
    *timestamp = timestamp_us;
}

static void process_tof_sample(sensor_state_t *state, bool valid,
                               const vl53l0x_data_t *data,
                               float sensor_mount_angle_rad,
                               const nav_pose_t *pose,
                               int64_t timestamp_us)
{
    if (!valid) {
        return;
    }

    const float beam_angle = nav_wrap_angle(
        state->head_angle_rad + sensor_mount_angle_rad
    );
    const float beam_angle_global = pose->theta_rad + beam_angle;
    const float distance_m = data->distance_mm * 0.001f;
    const float forward_component = cosf(beam_angle);
    const float left_component = sinf(beam_angle);
    append_scan_point(
        pose->x_m + (TOF_SENSOR_OFFSET_M + distance_m)
            * cosf(beam_angle_global),
        pose->y_m + (TOF_SENSOR_OFFSET_M + distance_m)
            * sinf(beam_angle_global),
        timestamp_us
    );

    if (fabsf(beam_angle) <= TOF_FORWARD_CONE_DEG * RAD_PER_DEG
        && forward_component > 0.0f) {
        const float forward_distance = distance_m * forward_component;
        if (!state->forward_valid
            || forward_distance < state->forward_range_m
            || timestamp_us - state->forward_timestamp_us
                > (int64_t)TOF_FORWARD_MAX_AGE_MS * 1000) {
            state->forward_range_m = forward_distance;
            state->forward_timestamp_us = timestamp_us;
            state->forward_valid = true;
        }
    }

    const float absolute_beam_angle = fabsf(beam_angle);
    const float side_limit = PI_F
        - TOF_SIDE_MIN_ANGLE_DEG * RAD_PER_DEG;
    if (absolute_beam_angle >= TOF_SIDE_MIN_ANGLE_DEG * RAD_PER_DEG
        && absolute_beam_angle <= side_limit
        && fabsf(left_component) > 0.0f) {
        const bool left = left_component > 0.0f;
        const size_t side = left ? 0U : 1U;
        const float side_clearance =
            (TOF_SENSOR_OFFSET_M + distance_m) * fabsf(left_component);
        update_side_range(state, left, side_clearance, timestamp_us);
        state->wall_range_m[side] = distance_m;
        state->wall_beam_angle_rad[side] = beam_angle;
        state->wall_measurement_timestamp_us[side] = timestamp_us;
    }
}

static void tof_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(ROBOT_TOF_PERIOD_MS);
    sensor_state_t state = {
        .left_clearance_m = NAN,
        .right_clearance_m = NAN,
        .forward_range_m = NAN,
    };

    for (;;) {
        state.head_angle_rad = s_stepper_position_steps
            * (2.0f * PI_F / STEPPER_HALF_STEPS_PER_OUTPUT_REV);
        state.fault = s_stepper_fault;

        vl53l0x_data_t front_data = {0};
        vl53l0x_data_t rear_data = {0};
        bool front_valid = false;
        bool rear_valid = false;
        const bool front_ok = read_tof_if_ready(
            s_tof_front, &front_data, &front_valid
        );
        const bool rear_ok = read_tof_if_ready(
            s_tof_rear, &rear_data, &rear_valid
        );
        if (!front_ok || !rear_ok) {
            state.fault = true;
        }

        const int64_t now_us = esp_timer_get_time();
        const nav_pose_t pose = pose_snapshot();
        process_tof_sample(
            &state,
            front_valid,
            &front_data,
            TOF_FRONT_MOUNT_ANGLE_DEG * RAD_PER_DEG,
            &pose,
            now_us
        );
        process_tof_sample(
            &state,
            rear_valid,
            &rear_data,
            TOF_REAR_MOUNT_ANGLE_DEG * RAD_PER_DEG,
            &pose,
            now_us
        );

        fit_scan_walls(&state, &pose, now_us);
        state.left_valid = state.left_timestamp_us > 0;
        state.right_valid = state.right_timestamp_us > 0;
        xQueueOverwrite(s_sensor_queue, &state);
        vTaskDelayUntil(&last_wake, period);
    }
}

static float wheel_distance_from_delta(int64_t delta_counts)
{
    const float wheel_circumference_m = PI_F * WHEEL_DIAMETER_M;
    return ((float)delta_counts / encoder_counts_per_wheel_revolution())
        * wheel_circumference_m;
}

static float wheel_speed_from_delta(int64_t delta_counts, float dt_s)
{
    return dt_s > 0.0f
        ? wheel_distance_from_delta(delta_counts) / dt_s : 0.0f;
}

static float planned_speed_from_scan(const sensor_state_t *sensors,
                                    float current_speed, float dt_s,
                                    float forward_distance_m,
                                    bool full_track_profile_ready)
{
    float speed_profile[TOF_SCAN_PREVIEW_BINS];
    const float lateral_acceleration = NAV_LATERAL_ACCEL_MARGIN
        * NAV_FRICTION_COEFFICIENT * NAV_GRAVITY_M_S2;
    const float unconstrained_speed = full_track_profile_ready
        ? ROBOT_MAX_LINEAR_SPEED_MPS : ROBOT_INITIAL_LINEAR_SPEED_MPS;

    for (size_t i = 0; i < TOF_SCAN_PREVIEW_BINS; ++i) {
        float curvature = sensors->preview_valid[i]
            ? sensors->preview_curvature[i] : 0.0f;
        float curve_speed = unconstrained_speed;
        if (sensors->preview_valid[i] && isfinite(curvature)
            && fabsf(curvature) > NAV_CURVATURE_MIN_M_INV) {
            curve_speed = sqrtf(lateral_acceleration / fabsf(curvature));
        }
        speed_profile[i] = fminf(
            curve_speed, ROBOT_MAX_LINEAR_SPEED_MPS
        );
    }

    for (size_t i = TOF_SCAN_PREVIEW_BINS - 1; i > 0; --i) {
        const float allowed_speed = sqrtf(
            speed_profile[i] * speed_profile[i]
            + 2.0f * NAV_MAX_BRAKE_M_S2 * TOF_SCAN_PREVIEW_STEP_M
        );
        speed_profile[i - 1] = fminf(speed_profile[i - 1], allowed_speed);
    }

    speed_profile[0] = fminf(
        speed_profile[0],
        fmaxf(0.0f, current_speed + NAV_MAX_ACCEL_M_S2 * dt_s)
    );
    for (size_t i = 1; i < TOF_SCAN_PREVIEW_BINS; ++i) {
        const float allowed_speed = sqrtf(
            speed_profile[i - 1] * speed_profile[i - 1]
            + 2.0f * NAV_MAX_ACCEL_M_S2 * TOF_SCAN_PREVIEW_STEP_M
        );
        speed_profile[i] = fminf(speed_profile[i], allowed_speed);
    }

    if (forward_distance_m < TOF_SLOW_DISTANCE_M) {
        const float stopping_distance = fmaxf(
            0.0f, forward_distance_m - TOF_STOP_DISTANCE_M
        );
        speed_profile[0] = fminf(
            speed_profile[0],
            sqrtf(2.0f * NAV_MAX_BRAKE_M_S2 * stopping_distance)
        );
    }
    return speed_profile[0];
}

static void control_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(ROBOT_CONTROL_PERIOD_MS);
    int64_t previous_left_count = encoder_snapshot(WHEEL_LEFT);
    int64_t previous_right_count = encoder_snapshot(WHEEL_RIGHT);
    int64_t previous_update_us = esp_timer_get_time();
    int64_t last_wall_measurement_us[2] = {0, 0};
    wheel_controller_state_t left_controller = {0};
    wheel_controller_state_t right_controller = {0};
    float previous_linear_speed = 0.0f;
    float filtered_curvature = 0.0f;
    nav_point_t center_history[3] = {0};
    size_t center_history_count = 0;
    bool track_capture_started = false;
    bool track_capture_failed = false;
    float track_distance_m = 0.0f;
    float start_heading_rad = 0.0f;
    size_t track_cursor = 0;
    nav_pose_t pose = pose_snapshot();
    bool impact_latched = false;
    bool estop_was_active = false;

    for (;;) {
        imu_sample_t imu = {0};
        sensor_state_t sensors = {0};
        const int64_t now_us = esp_timer_get_time();
        const bool have_imu = xQueuePeek(s_imu_queue, &imu, 0) == pdTRUE;
        const bool have_sensors = xQueuePeek(
            s_sensor_queue, &sensors, 0
        ) == pdTRUE;

        const int64_t left_count = encoder_snapshot(WHEEL_LEFT);
        const int64_t right_count = encoder_snapshot(WHEEL_RIGHT);
        const int64_t elapsed_us = now_us - previous_update_us;
        const float dt_s = elapsed_us >= 1000
            ? (float)elapsed_us * 1.0e-6f
            : ROBOT_CONTROL_PERIOD_MS * 0.001f;
        previous_update_us = now_us;

        const int64_t delta_left_counts = left_count - previous_left_count;
        const int64_t delta_right_counts = right_count - previous_right_count;
        const float left_speed = wheel_speed_from_delta(
            delta_left_counts, dt_s
        );
        const float right_speed = wheel_speed_from_delta(
            delta_right_counts, dt_s
        );
        previous_left_count = left_count;
        previous_right_count = right_count;

        const bool imu_fresh = have_imu && imu.valid
            && now_us - imu.timestamp_us <= 50000;
        const float left_delta_m = wheel_distance_from_delta(delta_left_counts);
        const float right_delta_m =
            wheel_distance_from_delta(delta_right_counts);
        const float distance_delta_m =
            0.5f * (left_delta_m + right_delta_m);
        const float encoder_angle_delta =
            (right_delta_m - left_delta_m) / WHEEL_BASE_M;
        const float distance_std = NAV_ENCODER_DISTANCE_STD_M
            + NAV_ENCODER_DISTANCE_STD_RATIO * fabsf(distance_delta_m);
        const nav_prediction_t prediction = {
            .distance_m = distance_delta_m,
            .encoder_angle_rad = encoder_angle_delta,
            .gyro_z_rad_s = imu_fresh ? imu.gyro_z_rad_s : 0.0f,
            .dt_s = dt_s,
            .gyro_weight = NAV_GYRO_FUSION_WEIGHT,
            .sigma_distance_m = distance_std,
            .sigma_encoder_angle_rad = NAV_ENCODER_ANGLE_STD_RAD
                + 0.02f * fabsf(encoder_angle_delta),
            .sigma_gyro_rate_rad_s = NAV_GYRO_RATE_STD_RAD_S,
            .sigma_bias_random_walk_rad_s_sqrt_s =
                NAV_GYRO_BIAS_RANDOM_WALK_RAD_S_SQRT_S,
            .gyro_valid = imu_fresh,
        };
        nav_predict(&pose, &prediction);

        bool wall_measurements_valid[2] = {false, false};
        for (size_t side = 0; side < 2; ++side) {
            const int64_t sample_time =
                sensors.wall_measurement_timestamp_us[side];
            wall_measurements_valid[side] = have_sensors
                && sensors.wall_lines[side].valid
                && sample_time > last_wall_measurement_us[side]
                && now_us - sample_time
                    <= (int64_t)TOF_RANGE_MAX_AGE_MS * 1000;
            if (wall_measurements_valid[side]) {
                last_wall_measurement_us[side] = sample_time;
            }
        }
        (void)nav_ekf_update_walls(
            &pose, sensors.wall_lines, sensors.wall_range_m,
            sensors.wall_beam_angle_rad, wall_measurements_valid,
            TOF_SENSOR_OFFSET_M, TOF_RANGE_SIGMA_M * TOF_RANGE_SIGMA_M
        );
        pose_publish(&pose);

        const bool estop_active = emergency_stop_active();
        const bool sides_fresh = have_sensors && !sensors.fault
            && sensors.left_valid && sensors.right_valid
            && now_us - sensors.left_timestamp_us
                <= (int64_t)TOF_SIDE_MAX_AGE_MS * 1000
            && now_us - sensors.right_timestamp_us
                <= (int64_t)TOF_SIDE_MAX_AGE_MS * 1000;
        const bool forward_fresh = have_sensors && !sensors.fault
            && sensors.forward_valid
            && now_us - sensors.forward_timestamp_us
                <= (int64_t)TOF_FORWARD_MAX_AGE_MS * 1000;
        const bool navigation_fresh = have_sensors
            && sensors.navigation_valid;

        if (imu_fresh && imu.impact) {
            impact_latched = true;
            ESP_LOGE(TAG, "Impact detected; wheel motors latched off until reboot");
        }

        if (!ROBOT_MOTOR_ENABLE || estop_active
            || !imu_fresh || !sides_fresh || !forward_fresh
            || !navigation_fresh || impact_latched) {
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            motor_stop();
            if (ROBOT_MOTOR_ENABLE && estop_active && !estop_was_active) {
                ESP_LOGW(TAG, "Emergency stop active; TB6612 disabled");
            }
        } else if (sensors.forward_range_m <= TOF_STOP_DISTANCE_M
                   || sensors.left_clearance_m <= TOF_STOP_DISTANCE_M
                   || sensors.right_clearance_m <= TOF_STOP_DISTANCE_M) {
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            motor_stop();
        } else {
            const nav_point_t center_point = {
                .x_m = pose.x_m
                    + sensors.lateral_error_m * sinf(pose.theta_rad),
                .y_m = pose.y_m
                    - sensors.lateral_error_m * cosf(pose.theta_rad),
            };

            if (!track_capture_started && !track_capture_failed) {
                nav_track_reset(&s_track);
                if (!nav_track_append(
                        &s_track, center_point, NAV_TRACK_MAP_SPACING_M)) {
                    track_capture_failed = true;
                    ESP_LOGE(TAG, "Failed to start full-track map capture");
                } else {
                    track_capture_started = true;
                    start_heading_rad = pose.theta_rad;
                }
            } else if (track_capture_started && !s_track.closed
                       && !track_capture_failed) {
                track_distance_m += fabsf(distance_delta_m);
                const float distance_to_start = hypotf(
                    center_point.x_m - s_track.nodes[0].point.x_m,
                    center_point.y_m - s_track.nodes[0].point.y_m
                );
                const float heading_difference = fabsf(nav_wrap_angle(
                    pose.theta_rad - start_heading_rad
                ));
                const bool loop_closed =
                    track_distance_m >= NAV_TRACK_LOOP_MIN_LENGTH_M
                    && distance_to_start
                        <= NAV_TRACK_LOOP_CLOSURE_DISTANCE_M
                    && heading_difference <= NAV_TRACK_LOOP_HEADING_TOL_RAD;

                if (loop_closed) {
                    const bool profile_ready = nav_track_finalize(
                        &s_track, center_point,
                        NAV_TRACK_LOOP_CLOSURE_DISTANCE_M,
                        NAV_LATERAL_ACCEL_MARGIN
                            * NAV_FRICTION_COEFFICIENT * NAV_GRAVITY_M_S2,
                        NAV_MAX_ACCEL_M_S2, NAV_MAX_BRAKE_M_S2,
                        ROBOT_MAX_LINEAR_SPEED_MPS,
                        NAV_TRACK_PROFILE_ITERATIONS
                    );
                    if (profile_ready) {
                        track_cursor = 0;
                        ESP_LOGI(
                            TAG,
                            "Closed track map: %u nodes, %.2f m; "
                            "cyclic speed profile ready",
                            (unsigned)s_track.count, s_track.length_m
                        );
                    } else {
                        track_capture_failed = true;
                        ESP_LOGE(TAG,
                                 "Track loop closure/profile calculation failed");
                    }
                } else if (!nav_track_append(
                               &s_track, center_point,
                               NAV_TRACK_MAP_SPACING_M)) {
                    track_capture_failed = true;
                    ESP_LOGE(TAG, "%s",
                             s_track.full
                                 ? "Track map capacity reached before closure"
                                 : "Track map rejected a non-finite center point");
                }
            }

            if (navigation_fresh) {
                const bool new_point = center_history_count == 0
                    || hypotf(
                        center_point.x_m
                            - center_history[center_history_count - 1].x_m,
                        center_point.y_m
                            - center_history[center_history_count - 1].y_m
                    ) >= NAV_CURVATURE_SAMPLE_SPACING_M;
                if (new_point) {
                    if (center_history_count < 3) {
                        center_history[center_history_count++] = center_point;
                    } else {
                        center_history[0] = center_history[1];
                        center_history[1] = center_history[2];
                        center_history[2] = center_point;
                    }
                    if (center_history_count == 3) {
                        const float curvature = nav_curvature_three_points(
                            center_history[0], center_history[1],
                            center_history[2]
                        );
                        if (isfinite(curvature)) {
                            filtered_curvature =
                                NAV_CURVATURE_FILTER_ALPHA * curvature
                                + (1.0f - NAV_CURVATURE_FILTER_ALPHA)
                                    * filtered_curvature;
                        }
                    }
                }
            }

            const float local_speed = planned_speed_from_scan(
                &sensors, previous_linear_speed, dt_s,
                sensors.forward_range_m, s_track.closed
            );
            float linear_speed = local_speed;
            bool planner_ok = true;
            if (s_track.closed) {
                float track_speed = 0.0f;
                if (!nav_track_speed_at(
                        &s_track, center_point, &track_cursor,
                        NAV_TRACK_LOOKAHEAD_NODES, &track_speed)) {
                    ESP_LOGE(TAG, "Full-track speed lookup failed; stopping");
                    planner_ok = false;
                } else {
                    linear_speed = fminf(local_speed, track_speed);
                }
            }
            if (!planner_ok) {
                wheel_controller_reset(&left_controller);
                wheel_controller_reset(&right_controller);
                previous_linear_speed = 0.0f;
                motor_stop();
            } else {
                previous_linear_speed = linear_speed;
                const float psi = sensors.heading_error_rad;
                const float sinc_psi = fabsf(psi) > 1.0e-4f
                    ? sinf(psi) / psi : 1.0f;
                const float curvature =
                    sensors.preview_valid[0]
                        ? sensors.preview_curvature[0]
                        : filtered_curvature;
                float angular_speed = curvature * linear_speed * cosf(psi)
                    - NAV_TRACK_K1 * linear_speed * sinc_psi
                        * sensors.lateral_error_m
                    - NAV_TRACK_K2 * psi;
                angular_speed = fminf(
                    fmaxf(angular_speed,
                          -ROBOT_MAX_ANGULAR_SPEED_RAD_S),
                    ROBOT_MAX_ANGULAR_SPEED_RAD_S
                );

                const float left_target = fminf(
                    fmaxf(linear_speed
                              - angular_speed * WHEEL_BASE_M * 0.5f,
                          -ROBOT_MAX_LINEAR_SPEED_MPS),
                    ROBOT_MAX_LINEAR_SPEED_MPS
                );
                const float right_target = fminf(
                    fmaxf(linear_speed
                              + angular_speed * WHEEL_BASE_M * 0.5f,
                          -ROBOT_MAX_LINEAR_SPEED_MPS),
                    ROBOT_MAX_LINEAR_SPEED_MPS
                );

                const esp_err_t left_err = set_motor_output(
                    WHEEL_LEFT, left_target, left_speed, dt_s,
                    &left_controller
                );
                const esp_err_t right_err = set_motor_output(
                    WHEEL_RIGHT, right_target, right_speed, dt_s,
                    &right_controller
                );
                if (left_err != ESP_OK || right_err != ESP_OK) {
                    ESP_LOGE(TAG,
                             "Wheel motor output failed; disabling TB6612");
                    motor_stop();
                } else if (gpio_set_level(GPIO_MOTOR_STBY, 1) != ESP_OK) {
                    ESP_LOGE(TAG, "TB6612 standby control failed");
                    motor_stop();
                }
            }
        }

        estop_was_active = estop_active;
        vTaskDelayUntil(&last_wake, period);
    }
}

static void telemetry_task(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(ROBOT_TELEMETRY_PERIOD_MS);

    for (;;) {
        imu_sample_t imu = {0};
        sensor_state_t sensors = {0};
        if (xQueuePeek(s_imu_queue, &imu, 0) == pdTRUE
            && xQueuePeek(s_sensor_queue, &sensors, 0) == pdTRUE) {
            const nav_pose_t pose = pose_snapshot();
            ESP_LOGI(
                TAG,
                "pose=(%.2f,%.2f,%.2f) e=%.3f psi=%.3f "
                "head=%.1f deg k=%.2f points=%u "
                "gyro_z=%.3f bias=%.4f left=%.3f right=%.3f front=%.3f "
                "nav=%d imu_ok=%d tof_fault=%d enc_L=%lld enc_R=%lld",
                pose.x_m,
                pose.y_m,
                pose.theta_rad,
                sensors.lateral_error_m,
                sensors.heading_error_rad,
                sensors.head_angle_rad / RAD_PER_DEG,
                sensors.preview_valid[1]
                    ? sensors.preview_curvature[1] : NAN,
                (unsigned)sensors.scan_point_count,
                imu.gyro_z_rad_s,
                pose.gyro_bias_rad_s,
                sensors.left_clearance_m,
                sensors.right_clearance_m,
                sensors.forward_range_m,
                sensors.navigation_valid,
                imu.valid,
                sensors.fault,
                (long long)encoder_snapshot(WHEEL_LEFT),
                (long long)encoder_snapshot(WHEEL_RIGHT)
            );
        }
        vTaskDelay(period);
    }
}

static void create_task_or_abort(TaskFunction_t task, const char *name,
                                 uint32_t stack_size, UBaseType_t priority,
                                 BaseType_t core)
{
    const BaseType_t result = xTaskCreatePinnedToCore(
        task, name, stack_size, NULL, priority, NULL, core
    );
    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create task %s", name);
        motor_stop();
        ESP_ERROR_CHECK(ESP_FAIL);
    }
}

static bool robot_parameters_valid(void)
{
    return WHEEL_DIAMETER_M > 0.0f
        && WHEEL_BASE_M > 0.0f
        && ROBOT_CONTROL_PERIOD_MS > 0
        && ENCODER_LINES_PER_MOTOR_REV > 0.0f
        && ENCODER_MOTOR_TO_WHEEL_RATIO > 0.0f
        && ENCODER_COUNTS_PER_LINE_REVOLUTION > 0.0f
        && ROBOT_MAX_LINEAR_SPEED_MPS > 0.0f
        && ROBOT_INITIAL_LINEAR_SPEED_MPS > 0.0f
        && ROBOT_INITIAL_LINEAR_SPEED_MPS <= ROBOT_MAX_LINEAR_SPEED_MPS
        && MOTOR_PWM_MAX_FRACTION > 0.0f
        && MOTOR_PWM_MAX_FRACTION <= 1.0f
        && MOTOR_LEFT_DEADZONE_FRACTION >= 0.0f
        && MOTOR_LEFT_DEADZONE_FRACTION < MOTOR_PWM_MAX_FRACTION
        && MOTOR_RIGHT_DEADZONE_FRACTION >= 0.0f
        && MOTOR_RIGHT_DEADZONE_FRACTION < MOTOR_PWM_MAX_FRACTION
        && MOTOR_LEFT_K_ESC_MPS_PER_DUTY > 0.0f
        && MOTOR_RIGHT_K_ESC_MPS_PER_DUTY > 0.0f
        && MOTOR_LEFT_SPEED_KI > 0.0f
        && MOTOR_LEFT_SPEED_KP >= 0.0f
        && MOTOR_LEFT_SPEED_KD >= 0.0f
        && MOTOR_RIGHT_SPEED_KI > 0.0f
        && MOTOR_RIGHT_SPEED_KP >= 0.0f
        && MOTOR_RIGHT_SPEED_KD >= 0.0f
        && MOTOR_DERIVATIVE_FILTER_TAU_S > 0.0f
        && MOTOR_ANTI_WINDUP_GAIN >= 0.0f
        && MOTOR_ANTI_WINDUP_GAIN <= 1.0f
        && MOTOR_SPEED_INTEGRAL_OUTPUT_LIMIT > 0.0f
        && STEPPER_HALF_STEPS_PER_OUTPUT_REV > 0.0f
        && STEPPER_SCAN_LIMIT_DEG > 0.0f
        && STEPPER_SCAN_LIMIT_DEG < 180.0f
        && TOF_SCAN_POINT_CAPACITY >= TOF_SCAN_FIT_MIN_POINTS
        && TOF_SCAN_PREVIEW_BINS >= 3
        && TOF_SCAN_PREVIEW_STEP_M > 0.0f
        && TOF_SENSOR_OFFSET_M >= 0.0f
        && NAV_INITIAL_GYRO_BIAS_STD_RAD_S > 0.0f
        && NAV_GYRO_RATE_STD_RAD_S > 0.0f
        && NAV_GYRO_BIAS_RANDOM_WALK_RAD_S_SQRT_S >= 0.0f
        && NAV_GYRO_FUSION_WEIGHT >= 0.0f
        && NAV_GYRO_FUSION_WEIGHT <= 1.0f
        && NAV_TRACK_MAP_CAPACITY >= 4
        && NAV_TRACK_MAP_SPACING_M > 0.0f
        && NAV_TRACK_LOOP_MIN_LENGTH_M > 0.0f
        && NAV_TRACK_LOOP_CLOSURE_DISTANCE_M > 0.0f
        && NAV_TRACK_LOOP_HEADING_TOL_RAD > 0.0f
        && NAV_TRACK_PROFILE_ITERATIONS > 0
        && (STEPPER_DIRECTION_SIGN == 1 || STEPPER_DIRECTION_SIGN == -1)
        && (ROBOT_ESTOP_ACTIVE_LEVEL == 0 || ROBOT_ESTOP_ACTIVE_LEVEL == 1);
}

void app_main(void)
{
    if (!robot_parameters_valid()) {
        ESP_LOGE(TAG, "Invalid reference values in robot_config.h");
        ESP_ERROR_CHECK(ESP_ERR_INVALID_ARG);
    }

    nav_pose_init(
        &s_pose,
        NAV_INITIAL_X_M,
        NAV_INITIAL_Y_M,
        NAV_INITIAL_HEADING_RAD,
        NAV_INITIAL_POSITION_STD_M,
        NAV_INITIAL_HEADING_STD_RAD,
        IMU_GYRO_Z_BIAS_RAD_S,
        NAV_INITIAL_GYRO_BIAS_STD_RAD_S
    );
    nav_track_reset(&s_track);

    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(stepper_init());
    ESP_ERROR_CHECK(emergency_stop_init());
    ESP_ERROR_CHECK(encoders_init());
    ESP_ERROR_CHECK(imu_init());
    ESP_ERROR_CHECK(tof_init());

    s_imu_queue = xQueueCreate(1, sizeof(imu_sample_t));
    s_sensor_queue = xQueueCreate(1, sizeof(sensor_state_t));
    if (s_imu_queue == NULL || s_sensor_queue == NULL) {
        motor_stop();
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    create_task_or_abort(
        imu_task, "imu_100hz", 4096, ROBOT_PRIORITY_IMU, ROBOT_CORE_CONTROL
    );
    create_task_or_abort(
        tof_task, "tof_scan_100hz", 6144, ROBOT_PRIORITY_TOF, ROBOT_CORE_SENSORS
    );
    create_task_or_abort(
        stepper_task, "stepper_scan", 3072,
        ROBOT_PRIORITY_STEPPER, ROBOT_CORE_SENSORS
    );
    create_task_or_abort(
        control_task, "control_100hz", 8192,
        ROBOT_PRIORITY_CONTROL, ROBOT_CORE_CONTROL
    );
    create_task_or_abort(
        telemetry_task, "telemetry_5hz", 3072,
        ROBOT_PRIORITY_TELEMETRY, ROBOT_CORE_SENSORS
    );

    ESP_LOGW(TAG, "Wheel motors are %s",
             ROBOT_MOTOR_ENABLE ? "enabled" : "disabled by default");
#if ROBOT_ESTOP_ENABLE
    ESP_LOGW(TAG, "Wire the normally-closed emergency stop from GPIO_ESTOP to GND");
#endif
}
