#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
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
#define MAX_SERVO_DUTY \
    ((1U << HEAD_SERVO_PWM_RESOLUTION) - 1U)
#define ENCODER_COUNT 3U

typedef enum {
    WHEEL_LEFT = 0,
    WHEEL_RIGHT = 1,
} wheel_id_t;

typedef enum {
    ENCODER_LEFT = 0,
    ENCODER_RIGHT = 1,
    ENCODER_HEAD = 2,
} encoder_id_t;

typedef enum {
    ROBOT_STATE_INITIALIZING = 0,
    ROBOT_STATE_SELF_TEST,
    ROBOT_STATE_IMU_BIAS,
    ROBOT_STATE_HEAD_REFERENCE,
    ROBOT_STATE_INITIAL_SCAN,
    ROBOT_STATE_WAITING_FOR_SENSORS,
    ROBOT_STATE_START_RAMP,
    ROBOT_STATE_ADVANCING,
    ROBOT_STATE_TURNING,
    ROBOT_STATE_ROUTE_FALLBACK,
    ROBOT_STATE_CORNER_SCAN,
    ROBOT_STATE_CORNER_VALIDATE,
    ROBOT_STATE_REDUCING,
    ROBOT_STATE_DEGRADED,
    ROBOT_STATE_OBSTACLE_STOP,
    ROBOT_STATE_EMERGENCY,
    ROBOT_STATE_FAULT,
} robot_state_t;

typedef enum {
    CORNER_PHASE_FOLLOWING = 0,
    CORNER_PHASE_SCANNING,
    CORNER_PHASE_TURNING,
    CORNER_PHASE_REACQUIRING,
    CORNER_PHASE_BLOCKED,
} corner_phase_t;

typedef struct {
    bool complete;
    bool valid;
    float left_clearance_m;
    float right_clearance_m;
} corner_scan_result_t;

typedef struct {
    int64_t timestamp_us;
    float gyro_x_rad_s;
    float gyro_y_rad_s;
    float gyro_z_rad_s;
    float accel_x_m_s2;
    float accel_y_m_s2;
    float accel_z_m_s2;
    float roll_deg;
    float pitch_deg;
    bool valid;
    bool impact;
} imu_sample_t;

typedef struct {
    float gyro_bias_rad_s[3];
    float accel_mean_m_s2[3];
} imu_calibration_t;

typedef struct {
    int64_t left_timestamp_us;
    int64_t right_timestamp_us;
    int64_t forward_timestamp_us;
    float left_clearance_m;
    float right_clearance_m;
    float forward_range_m;
    float corner_scan_clearance_m[2];
    int64_t corner_scan_timestamp_us[2];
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
    bool degraded;
    bool front_sensor_fault;
    bool rear_sensor_fault;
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

typedef struct {
    int64_t last_pulse_us;
    float filtered_speed_m_s;
} wheel_speed_estimator_t;

typedef struct {
    float length_m;
    int turn_after;
} route_leg_definition_t;

typedef struct {
    nav_point_t start;
    nav_point_t end;
    float heading_rad;
    float length_m;
    int turn_after;
} route_leg_t;

#define ROUTE_LEG_COUNT 16U

static const route_leg_definition_t s_route_definition[ROUTE_LEG_COUNT] = {
    {1.765f,  1},
    {0.570f,  1},
    {1.750f, -1},
    {0.575f, -1},
    {0.575f, -1},
    {0.590f,  1},
    {0.575f,  1},
    {0.890f,  1},
    {0.870f, -1},
    {0.570f, -1},
    {1.160f, -1},
    {1.180f,  1},
    {0.575f,  1},
    {1.180f, -1},
    {0.570f, -1},
    {1.180f,  0},
};

static const encoder_config_t s_encoder_config[ENCODER_COUNT] = {
    [ENCODER_LEFT] = {
        .pin_a = GPIO_ENCODER_LEFT_A,
        .pin_b = GPIO_ENCODER_LEFT_B,
        .sign = ENCODER_LEFT_SIGN,
    },
    [ENCODER_RIGHT] = {
        .pin_a = GPIO_ENCODER_RIGHT_A,
        .pin_b = GPIO_ENCODER_RIGHT_B,
        .sign = ENCODER_RIGHT_SIGN,
    },
    [ENCODER_HEAD] = {
        .pin_a = GPIO_HEAD_ENCODER_A,
        .pin_b = GPIO_HEAD_ENCODER_B,
        .sign = HEAD_ENCODER_SIGN,
    },
};

static const int8_t s_quadrature_delta[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0,
};

static bmi160_t s_imu;
static i2c_master_bus_handle_t s_tof_front_bus;
static i2c_master_bus_handle_t s_tof_rear_bus;
static vl53l0x_handle_t s_tof_front;
static vl53l0x_handle_t s_tof_rear;
static QueueHandle_t s_imu_queue;
static QueueHandle_t s_sensor_queue;
static portMUX_TYPE s_encoder_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_pose_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t s_encoder_count[ENCODER_COUNT];
static volatile uint8_t s_encoder_state[ENCODER_COUNT];
static volatile bool s_head_fault;
static volatile bool s_initial_scan_complete;
static volatile float s_current_linear_speed_m_s;
static volatile float s_commanded_angular_speed_rad_s;
static nav_pose_t s_pose;
static nav_track_t s_track;
static scan_point_entry_t s_scan_points[TOF_SCAN_POINT_CAPACITY];
static nav_point_t s_left_fit_points[TOF_SCAN_POINT_CAPACITY];
static nav_point_t s_right_fit_points[TOF_SCAN_POINT_CAPACITY];
static size_t s_scan_point_count;
static size_t s_scan_write_index;
static bool s_motor_stop_error_reported;
static bool s_tof_front_ready;
static bool s_tof_rear_ready;
static bool s_tof_front_startup_valid;
static bool s_tof_rear_startup_valid;
static float s_startup_front_median_m = NAN;
static bool s_startup_front_obstacle;
static imu_calibration_t s_imu_calibration;
static portMUX_TYPE s_robot_state_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_corner_mux = portMUX_INITIALIZER_UNLOCKED;
static robot_state_t s_robot_state = ROBOT_STATE_INITIALIZING;
static bool s_corner_scan_requested;
static bool s_corner_scan_complete;
static bool s_corner_scan_valid;
static float s_corner_left_clearance_m = NAN;
static float s_corner_right_clearance_m = NAN;
static bool s_head_hold_center;
static bool s_scan_reset_requested;
static bool s_scan_reset_acknowledged;
static const ledc_channel_t s_left_motor_channel = LEDC_CHANNEL_0;
static const ledc_channel_t s_right_motor_channel = LEDC_CHANNEL_1;
static const ledc_channel_t s_head_servo_channel = LEDC_CHANNEL_2;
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

static const char *robot_state_name(robot_state_t state)
{
    switch (state) {
    case ROBOT_STATE_INITIALIZING:
        return "INICIALIZANDO";
    case ROBOT_STATE_SELF_TEST:
        return "AUTOTESTE";
    case ROBOT_STATE_IMU_BIAS:
        return "BIAS_IMU";
    case ROBOT_STATE_HEAD_REFERENCE:
        return "REFERENCIA_CABECA";
    case ROBOT_STATE_INITIAL_SCAN:
        return "VARREDURA_INICIAL";
    case ROBOT_STATE_WAITING_FOR_SENSORS:
        return "AGUARDANDO_SENSORES";
    case ROBOT_STATE_START_RAMP:
        return "PARTIDA_COM_RAMPA";
    case ROBOT_STATE_ADVANCING:
        return "AVANCANDO";
    case ROBOT_STATE_TURNING:
        return "CURVANDO";
    case ROBOT_STATE_ROUTE_FALLBACK:
        return "ROTA_RESERVA";
    case ROBOT_STATE_CORNER_SCAN:
        return "VARREDURA_CURVA";
    case ROBOT_STATE_CORNER_VALIDATE:
        return "VALIDANDO_CURVA";
    case ROBOT_STATE_REDUCING:
        return "REDUZINDO";
    case ROBOT_STATE_DEGRADED:
        return "MODO_DEGRADADO";
    case ROBOT_STATE_OBSTACLE_STOP:
        return "OBSTACULO_PARADA";
    case ROBOT_STATE_EMERGENCY:
        return "EMERGENCIA";
    case ROBOT_STATE_FAULT:
        return "FALHA";
    default:
        return "ESTADO_DESCONHECIDO";
    }
}

static void robot_state_set(robot_state_t state)
{
    robot_state_t previous_state;
    portENTER_CRITICAL(&s_robot_state_mux);
    previous_state = s_robot_state;
    s_robot_state = state;
    portEXIT_CRITICAL(&s_robot_state_mux);

    if (previous_state != state) {
        ESP_LOGI(TAG, "STATE: %s -> %s",
                 robot_state_name(previous_state), robot_state_name(state));
    }
}

static robot_state_t robot_state_snapshot(void)
{
    robot_state_t state;
    portENTER_CRITICAL(&s_robot_state_mux);
    state = s_robot_state;
    portEXIT_CRITICAL(&s_robot_state_mux);
    return state;
}

static void corner_scan_request(void)
{
    portENTER_CRITICAL(&s_corner_mux);
    s_corner_scan_requested = true;
    s_corner_scan_complete = false;
    s_corner_scan_valid = false;
    s_head_hold_center = false;
    portEXIT_CRITICAL(&s_corner_mux);
}

static bool corner_scan_take_request(void)
{
    bool requested;
    portENTER_CRITICAL(&s_corner_mux);
    requested = s_corner_scan_requested;
    s_corner_scan_requested = false;
    portEXIT_CRITICAL(&s_corner_mux);
    return requested;
}

static void corner_scan_publish(bool valid, float left_clearance_m,
                                float right_clearance_m)
{
    portENTER_CRITICAL(&s_corner_mux);
    s_corner_scan_valid = valid;
    s_corner_left_clearance_m = left_clearance_m;
    s_corner_right_clearance_m = right_clearance_m;
    s_corner_scan_complete = true;
    s_head_hold_center = true;
    portEXIT_CRITICAL(&s_corner_mux);
}

static corner_scan_result_t corner_scan_snapshot(void)
{
    corner_scan_result_t result;
    portENTER_CRITICAL(&s_corner_mux);
    result.complete = s_corner_scan_complete;
    result.valid = s_corner_scan_valid;
    result.left_clearance_m = s_corner_left_clearance_m;
    result.right_clearance_m = s_corner_right_clearance_m;
    portEXIT_CRITICAL(&s_corner_mux);
    return result;
}

static bool head_hold_center_snapshot(void)
{
    bool hold_center;
    portENTER_CRITICAL(&s_corner_mux);
    hold_center = s_head_hold_center;
    portEXIT_CRITICAL(&s_corner_mux);
    return hold_center;
}

static void head_hold_center_set(bool hold_center)
{
    portENTER_CRITICAL(&s_corner_mux);
    s_head_hold_center = hold_center;
    portEXIT_CRITICAL(&s_corner_mux);
}

static void scan_point_reset_request(void)
{
    portENTER_CRITICAL(&s_corner_mux);
    s_scan_reset_requested = true;
    s_scan_reset_acknowledged = false;
    portEXIT_CRITICAL(&s_corner_mux);
}

static bool scan_point_reset_take_request(void)
{
    bool requested;
    portENTER_CRITICAL(&s_corner_mux);
    requested = s_scan_reset_requested;
    s_scan_reset_requested = false;
    portEXIT_CRITICAL(&s_corner_mux);
    return requested;
}

static void scan_point_reset_acknowledge(void)
{
    portENTER_CRITICAL(&s_corner_mux);
    s_scan_reset_acknowledged = true;
    portEXIT_CRITICAL(&s_corner_mux);
}

static bool scan_point_reset_was_acknowledged(void)
{
    bool acknowledged;
    portENTER_CRITICAL(&s_corner_mux);
    acknowledged = s_scan_reset_acknowledged;
    portEXIT_CRITICAL(&s_corner_mux);
    return acknowledged;
}

static int corner_select_turn_direction(
    const corner_scan_result_t *scan)
{
    if (scan == NULL || !scan->complete || !scan->valid
        || !isfinite(scan->left_clearance_m)
        || !isfinite(scan->right_clearance_m)) {
        return 0;
    }

    const float minimum_opening_m = fmaxf(
        CORNER_TURN_OPENING_MIN_M, ROBOT_BODY_WIDTH_M + 0.05f
    );
    const bool left_open =
        scan->left_clearance_m >= minimum_opening_m;
    const bool right_open =
        scan->right_clearance_m >= minimum_opening_m;
    if (left_open && !right_open) {
        return 1;
    }
    if (right_open && !left_open) {
        return -1;
    }
    if (left_open && right_open) {
        return scan->left_clearance_m > scan->right_clearance_m ? 1 : -1;
    }
    return 0;
}

static bool route_build(route_leg_t *legs, const nav_pose_t *start_pose)
{
    if (legs == NULL || start_pose == NULL) {
        return false;
    }

    nav_point_t position = {
        .x_m = start_pose->x_m,
        .y_m = start_pose->y_m,
    };
    float heading = start_pose->theta_rad;
    for (size_t i = 0; i < ROUTE_LEG_COUNT; ++i) {
        const route_leg_definition_t *definition = &s_route_definition[i];
        if (!isfinite(definition->length_m) || definition->length_m <= 0.0f
            || (definition->turn_after < -1
                || definition->turn_after > 1)) {
            return false;
        }

        legs[i].start = position;
        legs[i].heading_rad = heading;
        legs[i].length_m = definition->length_m;
        legs[i].turn_after = definition->turn_after;
        position.x_m += definition->length_m * cosf(heading);
        position.y_m += definition->length_m * sinf(heading);
        legs[i].end = position;
        heading = nav_wrap_angle(
            heading + definition->turn_after * PI_F * 0.5f
        );
    }
    return true;
}

static bool route_find_nearest_leg(const route_leg_t *legs,
                                   const nav_pose_t *pose,
                                   size_t *leg_index,
                                   float *along_fraction,
                                   float *cross_track_m)
{
    if (legs == NULL || pose == NULL || leg_index == NULL
        || along_fraction == NULL || cross_track_m == NULL) {
        return false;
    }

    float best_distance_squared = INFINITY;
    size_t best_index = 0;
    float best_fraction = 0.0f;
    for (size_t i = 0; i < ROUTE_LEG_COUNT; ++i) {
        const float dx = legs[i].end.x_m - legs[i].start.x_m;
        const float dy = legs[i].end.y_m - legs[i].start.y_m;
        const float length_squared = dx * dx + dy * dy;
        if (length_squared <= 0.0f) {
            continue;
        }

        const float from_start_x = pose->x_m - legs[i].start.x_m;
        const float from_start_y = pose->y_m - legs[i].start.y_m;
        const float fraction = fminf(
            fmaxf((from_start_x * dx + from_start_y * dy)
                      / length_squared,
                  0.0f),
            1.0f
        );
        const float error_x = from_start_x - fraction * dx;
        const float error_y = from_start_y - fraction * dy;
        const float distance_squared =
            error_x * error_x + error_y * error_y;
        if (distance_squared < best_distance_squared) {
            best_distance_squared = distance_squared;
            best_index = i;
            best_fraction = fraction;
        }
    }

    if (!isfinite(best_distance_squared)) {
        return false;
    }
    *leg_index = best_index;
    *along_fraction = best_fraction;
    *cross_track_m = sqrtf(best_distance_squared);
    return true;
}

static float route_leg_cross_track(const route_leg_t *leg,
                                   const nav_pose_t *pose)
{
    const float dx = pose->x_m - leg->start.x_m;
    const float dy = pose->y_m - leg->start.y_m;
    return -sinf(leg->heading_rad) * dx
        + cosf(leg->heading_rad) * dy;
}

static float encoder_counts_per_wheel_revolution(void)
{
    return ENCODER_LINES_PER_MOTOR_REV
        * ENCODER_COUNTS_PER_LINE_REVOLUTION
        * ENCODER_MOTOR_REV_PER_WHEEL_REV;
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

static esp_err_t motor_standby(bool enabled)
{
#if ROBOT_TB6612_STBY_GPIO_CONTROL
    return gpio_set_level(GPIO_MOTOR_STBY, enabled ? 1 : 0);
#else
    (void)enabled;
    return ESP_OK;
#endif
}

static void motor_stop(void)
{
    bool failed = false;
    const gpio_num_t direction_pins[] = {
        GPIO_MOTOR_LEFT_IN1,
        GPIO_MOTOR_LEFT_IN2,
        GPIO_MOTOR_RIGHT_IN1,
        GPIO_MOTOR_RIGHT_IN2,
    };
    s_current_linear_speed_m_s = 0.0f;
    for (size_t i = 0; i < sizeof(direction_pins) / sizeof(direction_pins[0]); ++i) {
        if (gpio_set_level(direction_pins[i], 0) != ESP_OK) {
            failed = true;
        }
    }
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
    if (motor_standby(false) != ESP_OK) {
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
        .pin_bit_mask = (1ULL << GPIO_MOTOR_LEFT_IN1)
            | (1ULL << GPIO_MOTOR_LEFT_IN2)
            | (1ULL << GPIO_MOTOR_RIGHT_IN1)
            | (1ULL << GPIO_MOTOR_RIGHT_IN2),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&output_config), TAG, "motor GPIO");
    ESP_RETURN_ON_ERROR(motor_standby(false), TAG, "TB6612 standby");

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

static esp_err_t head_servo_set_angle(float angle_deg)
{
    if (!isfinite(angle_deg)
        || fabsf(angle_deg) > HEAD_SERVO_SCAN_LIMIT_DEG) {
        return ESP_ERR_INVALID_ARG;
    }

    const float microseconds_per_degree = HEAD_SERVO_PULSE_RANGE_US
        / HEAD_SERVO_DEGREES_PER_REV;
    const float pulse_us = HEAD_SERVO_CENTER_PULSE_US
        + angle_deg * microseconds_per_degree;
    if (pulse_us < HEAD_SERVO_MIN_PULSE_US
        || pulse_us > HEAD_SERVO_MAX_PULSE_US) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t duty = (uint32_t)lroundf(
        pulse_us * HEAD_SERVO_PWM_FREQUENCY_HZ * (MAX_SERVO_DUTY + 1U)
            / 1000000.0f
    );
    ESP_RETURN_ON_ERROR(
        ledc_set_duty(LEDC_LOW_SPEED_MODE, s_head_servo_channel, duty),
        TAG, "head servo PWM"
    );
    return ledc_update_duty(LEDC_LOW_SPEED_MODE, s_head_servo_channel);
}

static esp_err_t head_servo_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = HEAD_SERVO_PWM_RESOLUTION,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = HEAD_SERVO_PWM_FREQUENCY_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "head servo timer");

    const ledc_channel_config_t channel = {
        .gpio_num = GPIO_HEAD_SERVO_PWM,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = s_head_servo_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_1,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_RETURN_ON_ERROR(
        ledc_channel_config(&channel), TAG, "head servo channel"
    );
    return head_servo_set_angle(0.0f);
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
    const encoder_id_t encoder = (encoder_id_t)(uintptr_t)arg;
    const encoder_config_t *config = &s_encoder_config[encoder];
    const uint8_t new_state = (uint8_t)(
        (gpio_get_level(config->pin_a) << 1)
        | gpio_get_level(config->pin_b)
    );

    portENTER_CRITICAL_ISR(&s_encoder_mux);
    const uint8_t old_state = s_encoder_state[encoder];
    const uint8_t transition = (uint8_t)((old_state << 2) | new_state);
    s_encoder_state[encoder] = new_state;
    s_encoder_count[encoder] += s_quadrature_delta[transition] * config->sign;
    portEXIT_CRITICAL_ISR(&s_encoder_mux);
}

static esp_err_t encoders_init(void)
{
    const uint64_t pin_mask = (1ULL << GPIO_ENCODER_LEFT_A)
        | (1ULL << GPIO_ENCODER_LEFT_B)
        | (1ULL << GPIO_ENCODER_RIGHT_A)
        | (1ULL << GPIO_ENCODER_RIGHT_B)
        | (1ULL << GPIO_HEAD_ENCODER_A)
        | (1ULL << GPIO_HEAD_ENCODER_B);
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

    portENTER_CRITICAL(&s_encoder_mux);
    for (size_t i = 0; i < ENCODER_COUNT; ++i) {
        s_encoder_count[i] = 0;
    }
    portEXIT_CRITICAL(&s_encoder_mux);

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

static int64_t encoder_snapshot(encoder_id_t encoder)
{
    int64_t count;
    portENTER_CRITICAL(&s_encoder_mux);
    count = s_encoder_count[encoder];
    portEXIT_CRITICAL(&s_encoder_mux);
    return count;
}

static float head_angle_rad(void)
{
    const float counts_per_revolution = HEAD_ENCODER_LINES_PER_OUTPUT_REV
        * HEAD_ENCODER_COUNTS_PER_LINE_REVOLUTION;
    return (float)encoder_snapshot(ENCODER_HEAD)
        * (2.0f * PI_F / counts_per_revolution);
}

static bool head_move_to_angle(float target_deg)
{
    if (head_servo_set_angle(target_deg) != ESP_OK) {
        return false;
    }

    const int64_t deadline_us = esp_timer_get_time()
        + (int64_t)HEAD_SERVO_MOVE_TIMEOUT_MS * 1000;
    while (esp_timer_get_time() < deadline_us) {
        const float actual_deg = head_angle_rad() / RAD_PER_DEG;
        if (fabsf(actual_deg - target_deg)
            <= HEAD_ENCODER_ERROR_TOLERANCE_DEG) {
            vTaskDelay(pdMS_TO_TICKS(HEAD_SERVO_SETTLE_MS));
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return false;
}

static bool corner_collect_sector_median(size_t side, float *median_m)
{
    if (side >= 2 || median_m == NULL) {
        return false;
    }

    sensor_state_t baseline = {0};
    if (xQueuePeek(s_sensor_queue, &baseline, 0) != pdTRUE) {
        return false;
    }

    float samples[CORNER_SCAN_SAMPLES];
    size_t sample_count = 0;
    int64_t previous_timestamp = baseline.corner_scan_timestamp_us[side];
    const int64_t deadline_us = esp_timer_get_time()
        + (int64_t)CORNER_SCAN_TIMEOUT_MS * 1000;

    while (sample_count < CORNER_SCAN_SAMPLES
           && esp_timer_get_time() < deadline_us) {
        sensor_state_t sensors = {0};
        if (xQueuePeek(s_sensor_queue, &sensors, 0) == pdTRUE) {
            if (sensors.corner_scan_timestamp_us[side] > previous_timestamp
                && isfinite(sensors.corner_scan_clearance_m[side])) {
                previous_timestamp =
                    sensors.corner_scan_timestamp_us[side];
                samples[sample_count++] =
                    sensors.corner_scan_clearance_m[side];
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (sample_count < CORNER_SCAN_SAMPLES) {
        return false;
    }

    for (size_t i = 1; i < CORNER_SCAN_SAMPLES; ++i) {
        const float value = samples[i];
        size_t j = i;
        while (j > 0 && samples[j - 1] > value) {
            samples[j] = samples[j - 1];
            --j;
        }
        samples[j] = value;
    }
    *median_m = samples[CORNER_SCAN_SAMPLES / 2];
    return true;
}

static void head_perform_corner_scan(void)
{
    float right_clearance = NAN;
    float left_clearance = NAN;
    bool scan_valid = head_move_to_angle(-HEAD_SERVO_SCAN_LIMIT_DEG)
        && corner_collect_sector_median(1U, &right_clearance)
        && head_move_to_angle(HEAD_SERVO_SCAN_LIMIT_DEG)
        && corner_collect_sector_median(0U, &left_clearance);

    if (!head_move_to_angle(0.0f)) {
        ESP_LOGE(TAG, "Head failed to return to center after corner scan");
        s_head_fault = true;
        (void)ledc_set_duty(LEDC_LOW_SPEED_MODE, s_head_servo_channel, 0);
        (void)ledc_update_duty(LEDC_LOW_SPEED_MODE, s_head_servo_channel);
        motor_stop();
        corner_scan_publish(false, NAN, NAN);
        return;
    }

    ESP_LOGI(TAG,
             "Corner scan medians: left=%.3f m right=%.3f m valid=%d",
             left_clearance, right_clearance, scan_valid);
    corner_scan_publish(scan_valid, left_clearance, right_clearance);
}

static void head_servo_task(void *arg)
{
    (void)arg;
    const float initial_scan[] = {
        0.0f,
        -HEAD_SERVO_INITIAL_SCAN_DEG,
        0.0f,
        HEAD_SERVO_INITIAL_SCAN_DEG,
        0.0f,
    };

    robot_state_set(ROBOT_STATE_INITIAL_SCAN);
    ESP_LOGI(TAG, "Scanning from the manually centered startup reference");
    for (size_t i = 0; i < sizeof(initial_scan) / sizeof(initial_scan[0]); ++i) {
        if (!head_move_to_angle(initial_scan[i])) {
            ESP_LOGE(TAG, "Servo head failed initial encoder position check");
            s_head_fault = true;
            (void)ledc_set_duty(
                LEDC_LOW_SPEED_MODE, s_head_servo_channel, 0
            );
            (void)ledc_update_duty(
                LEDC_LOW_SPEED_MODE, s_head_servo_channel
            );
            robot_state_set(ROBOT_STATE_FAULT);
            motor_stop();
            return;
        }
    }
    s_initial_scan_complete = true;
    ESP_LOGI(TAG, "Initial head scan complete");

    uint32_t cruise_cycles = 0;
    for (;;) {
        if (corner_scan_take_request()) {
            head_perform_corner_scan();
            continue;
        }
        if (head_hold_center_snapshot()) {
            if (fabsf(head_angle_rad()) > HEAD_ENCODER_ERROR_TOLERANCE_DEG
                    * RAD_PER_DEG
                && !head_move_to_angle(0.0f)) {
                ESP_LOGE(TAG, "Head failed to hold its center reference");
                s_head_fault = true;
                motor_stop();
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(ROBOT_HEAD_PERIOD_MS));
            continue;
        }

        const float cruise_scan[] = {
            0.0f,
            -HEAD_SERVO_CRUISE_SCAN_DEG,
            0.0f,
            HEAD_SERVO_CRUISE_SCAN_DEG,
            0.0f,
        };
        bool corner_scan_interrupted = false;
        for (size_t i = 0; i < sizeof(cruise_scan) / sizeof(cruise_scan[0]); ++i) {
            if (corner_scan_take_request()) {
                head_perform_corner_scan();
                corner_scan_interrupted = true;
                break;
            }
            if (!head_move_to_angle(cruise_scan[i])) {
                ESP_LOGE(TAG, "Servo head encoder tracking failed");
                s_head_fault = true;
                (void)ledc_set_duty(
                    LEDC_LOW_SPEED_MODE, s_head_servo_channel, 0
                );
                (void)ledc_update_duty(
                    LEDC_LOW_SPEED_MODE, s_head_servo_channel
                );
                robot_state_set(ROBOT_STATE_FAULT);
                motor_stop();
                return;
            }
        }
        if (corner_scan_interrupted) {
            continue;
        }
        ++cruise_cycles;

        if (s_current_linear_speed_m_s <= HEAD_WIDE_SCAN_SPEED_THRESHOLD_MPS
            || cruise_cycles % HEAD_WIDE_SCAN_EVERY_CRUISE_CYCLES == 0) {
            const float wide_scan[] = {
                -HEAD_SERVO_SCAN_LIMIT_DEG,
                0.0f,
                HEAD_SERVO_SCAN_LIMIT_DEG,
                0.0f,
            };
            corner_scan_interrupted = false;
            for (size_t i = 0; i < sizeof(wide_scan) / sizeof(wide_scan[0]); ++i) {
                if (corner_scan_take_request()) {
                    head_perform_corner_scan();
                    corner_scan_interrupted = true;
                    break;
                }
                if (!head_move_to_angle(wide_scan[i])) {
                    ESP_LOGE(TAG, "Servo head encoder tracking failed");
                    s_head_fault = true;
                    (void)ledc_set_duty(
                        LEDC_LOW_SPEED_MODE, s_head_servo_channel, 0
                    );
                    (void)ledc_update_duty(
                        LEDC_LOW_SPEED_MODE, s_head_servo_channel
                    );
                    robot_state_set(ROBOT_STATE_FAULT);
                    motor_stop();
                    return;
                }
            }
            if (corner_scan_interrupted) {
                continue;
            }
        }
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

static esp_err_t imu_calibrate_gyro_bias(imu_calibration_t *calibration)
{
    if (calibration == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    for (unsigned attempt = 1;
         attempt <= IMU_BIAS_CALIBRATION_ATTEMPTS;
         ++attempt) {
        double gyro_sum[3] = {0.0};
        double gyro_sum_squares[3] = {0.0};
        double accel_sum[3] = {0.0};
        bool movement_detected = false;

        for (unsigned i = 0; i < IMU_BIAS_CALIBRATION_SAMPLES; ++i) {
            bmi160_result_t result = {0};
            const esp_err_t err = bmi160_read_data(&s_imu, &result);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "BMI160 read failed during bias estimate: %s",
                         esp_err_to_name(err));
                return err;
            }

            const float gyro[3] = {
                IMU_GYRO_X_SIGN * result.gyroX * RAD_PER_DEG,
                IMU_GYRO_Y_SIGN * result.gyroY * RAD_PER_DEG,
                IMU_GYRO_Z_SIGN * result.gyroZ * RAD_PER_DEG,
            };
            const float accel_x = IMU_ACCEL_X_SIGN
                * result.accX * IMU_GRAVITY_M_S2;
            const float accel_y = IMU_ACCEL_Y_SIGN
                * result.accY * IMU_GRAVITY_M_S2;
            const float accel_z = IMU_ACCEL_Z_SIGN
                * result.accZ * IMU_GRAVITY_M_S2;
            const float accel_norm = sqrtf(
                accel_x * accel_x + accel_y * accel_y + accel_z * accel_z
            );
            const float gyro_norm = sqrtf(
                gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]
            );
            const float roll_deg = atan2f(accel_y, accel_z) / RAD_PER_DEG;
            const float pitch_deg = atan2f(
                -accel_x, sqrtf(accel_y * accel_y + accel_z * accel_z)
            ) / RAD_PER_DEG;
            if (gyro_norm > IMU_BIAS_MAX_INSTANT_GYRO_RAD_S
                || fabsf(accel_norm - IMU_GRAVITY_M_S2)
                    > IMU_BIAS_MAX_ACCEL_NORM_ERROR_M_S2
                || fabsf(roll_deg) > IMU_STARTUP_MAX_TILT_DEG
                || fabsf(pitch_deg) > IMU_STARTUP_MAX_TILT_DEG) {
                movement_detected = true;
            }
            for (size_t axis = 0; axis < 3; ++axis) {
                gyro_sum[axis] += gyro[axis];
                gyro_sum_squares[axis] +=
                    (double)gyro[axis] * gyro[axis];
            }
            accel_sum[0] += accel_x;
            accel_sum[1] += accel_y;
            accel_sum[2] += accel_z;
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        bool stable_gyro = true;
        double gyro_mean[3] = {0.0};
        double gyro_stddev[3] = {0.0};
        for (size_t axis = 0; axis < 3; ++axis) {
            gyro_mean[axis] =
                gyro_sum[axis] / IMU_BIAS_CALIBRATION_SAMPLES;
            const double variance = fmax(
                0.0,
                gyro_sum_squares[axis] / IMU_BIAS_CALIBRATION_SAMPLES
                    - gyro_mean[axis] * gyro_mean[axis]
            );
            gyro_stddev[axis] = sqrt(variance);
            stable_gyro = stable_gyro
                && gyro_stddev[axis] <= IMU_BIAS_MAX_STDDEV_RAD_S;
        }

        if (!movement_detected
            && stable_gyro) {
            const float configured_bias[3] = {
                IMU_GYRO_X_BIAS_RAD_S,
                IMU_GYRO_Y_BIAS_RAD_S,
                IMU_GYRO_Z_BIAS_RAD_S,
            };
            for (size_t axis = 0; axis < 3; ++axis) {
                calibration->gyro_bias_rad_s[axis] =
                    (float)gyro_mean[axis] + configured_bias[axis];
                calibration->accel_mean_m_s2[axis] =
                    (float)(accel_sum[axis]
                        / IMU_BIAS_CALIBRATION_SAMPLES);
            }
            ESP_LOGI(TAG,
                     "Stationary gyro bias XYZ: %.5f %.5f %.5f rad/s; "
                     "accel mean XYZ: %.3f %.3f %.3f m/s^2",
                     calibration->gyro_bias_rad_s[0],
                     calibration->gyro_bias_rad_s[1],
                     calibration->gyro_bias_rad_s[2],
                     calibration->accel_mean_m_s2[0],
                     calibration->accel_mean_m_s2[1],
                     calibration->accel_mean_m_s2[2]);
            return ESP_OK;
        }

        ESP_LOGW(TAG,
                 "IMU calibration attempt %u rejected "
                 "(motion/tilt=%d, gyro stddev XYZ=%.5f %.5f %.5f); "
                 "keep robot/head still and level",
                 attempt, movement_detected,
                 (float)gyro_stddev[0], (float)gyro_stddev[1],
                 (float)gyro_stddev[2]);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
    return ESP_ERR_INVALID_STATE;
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

static esp_err_t tof_sensor_start(vl53l0x_handle_t *sensor,
                                  i2c_master_bus_handle_t bus,
                                  const char *name)
{
    esp_err_t err = vl53l0x_create(sensor, bus);
    if (err == ESP_OK) {
        err = vl53l0x_init(*sensor);
    }
    if (err == ESP_OK) {
        err = tof_sensor_configure(*sensor);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s VL53L0X initialization failed: %s",
                 name, esp_err_to_name(err));
    }
    return err;
}

static esp_err_t tof_init(void)
{
    void *shared_imu_bus = NULL;
    ESP_RETURN_ON_ERROR(
        i2cdev_get_shared_handle(I2C_NUM_0, &shared_imu_bus),
        TAG, "BMI160 shared I2C bus"
    );
    s_tof_front_bus = (i2c_master_bus_handle_t)shared_imu_bus;
    s_tof_front_ready = tof_sensor_start(
        &s_tof_front, s_tof_front_bus, "Front"
    ) == ESP_OK;

    const i2c_master_bus_config_t rear_bus_config = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = GPIO_TOF_REAR_SDA,
        .scl_io_num = GPIO_TOF_REAR_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    esp_err_t err = i2c_new_master_bus(&rear_bus_config, &s_tof_rear_bus);
    if (err == ESP_OK) {
        s_tof_rear_ready = tof_sensor_start(
            &s_tof_rear, s_tof_rear_bus, "Rear"
        ) == ESP_OK;
    } else {
        ESP_LOGE(TAG, "Rear ToF I2C bus initialization failed: %s",
                 esp_err_to_name(err));
    }
    if (!s_tof_front_ready && !s_tof_rear_ready) {
        ESP_LOGE(TAG, "Both ToF sensors are unavailable; autonomous motion locked");
    }
    return ESP_OK;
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
            const float gyro_x = IMU_GYRO_X_SIGN
                * result.gyroX * RAD_PER_DEG
                - s_imu_calibration.gyro_bias_rad_s[0];
            const float gyro_y = IMU_GYRO_Y_SIGN
                * result.gyroY * RAD_PER_DEG
                - s_imu_calibration.gyro_bias_rad_s[1];
            const float accel_delta = fabsf(
                sqrtf(ax * ax + ay * ay + az * az) - IMU_GRAVITY_M_S2
            );
            const imu_sample_t sample = {
                .timestamp_us = esp_timer_get_time(),
                .gyro_x_rad_s = gyro_x,
                .gyro_y_rad_s = gyro_y,
                .gyro_z_rad_s = IMU_GYRO_Z_SIGN
                    * result.gyroZ * RAD_PER_DEG
                    - s_imu_calibration.gyro_bias_rad_s[2],
                .accel_x_m_s2 = ax,
                .accel_y_m_s2 = ay,
                .accel_z_m_s2 = az,
                .roll_deg = atan2f(ay, az) / RAD_PER_DEG,
                .pitch_deg = atan2f(
                    -ax, sqrtf(ay * ay + az * az)
                ) / RAD_PER_DEG,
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

static bool tof_startup_median(vl53l0x_handle_t sensor,
                               const char *name,
                               float *median_distance_m)
{
    uint16_t samples[TOF_STARTUP_VALID_SAMPLES];
    size_t sample_count = 0;
    const int64_t deadline_us = esp_timer_get_time()
        + (int64_t)TOF_STARTUP_TIMEOUT_MS * 1000;

    while (sample_count < TOF_STARTUP_VALID_SAMPLES
           && esp_timer_get_time() < deadline_us) {
        vl53l0x_data_t data = {0};
        bool valid = false;
        if (!read_tof_if_ready(sensor, &data, &valid)) {
            ESP_LOGW(TAG, "%s ToF startup read failed", name);
            return false;
        }
        if (valid) {
            samples[sample_count++] = data.distance_mm;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (sample_count != TOF_STARTUP_VALID_SAMPLES) {
        ESP_LOGW(TAG, "%s ToF startup check got %u/%u valid samples",
                 name, (unsigned)sample_count,
                 (unsigned)TOF_STARTUP_VALID_SAMPLES);
        return false;
    }

    for (size_t i = 1; i < sample_count; ++i) {
        const uint16_t value = samples[i];
        size_t j = i;
        while (j > 0 && samples[j - 1] > value) {
            samples[j] = samples[j - 1];
            --j;
        }
        samples[j] = value;
    }
    *median_distance_m = samples[sample_count / 2] * 0.001f;
    ESP_LOGI(TAG, "%s ToF startup median: %.3f m",
             name, *median_distance_m);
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
                               bool front_sensor,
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
    const float absolute_beam_angle = fabsf(beam_angle);
    append_scan_point(
        pose->x_m + (TOF_SENSOR_OFFSET_M + distance_m)
            * cosf(beam_angle_global),
        pose->y_m + (TOF_SENSOR_OFFSET_M + distance_m)
            * sinf(beam_angle_global),
        timestamp_us
    );

    if (front_sensor
        && fabsf(absolute_beam_angle
                 - HEAD_SERVO_SCAN_LIMIT_DEG * RAD_PER_DEG)
            <= 10.0f * RAD_PER_DEG) {
        const size_t side = left_component > 0.0f ? 0U : 1U;
        state->corner_scan_clearance_m[side] =
            (TOF_SENSOR_OFFSET_M + distance_m) * fabsf(left_component);
        state->corner_scan_timestamp_us[side] = timestamp_us;
    }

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
        .corner_scan_clearance_m = {NAN, NAN},
    };
    uint8_t front_io_errors = 0;
    uint8_t rear_io_errors = 0;

    for (;;) {
        const bool reset_scan = scan_point_reset_take_request();
        if (reset_scan) {
            s_scan_point_count = 0;
            s_scan_write_index = 0;
            state = (sensor_state_t) {
                .left_clearance_m = NAN,
                .right_clearance_m = NAN,
                .forward_range_m = NAN,
                .corner_scan_clearance_m = {NAN, NAN},
            };
        }
        state.head_angle_rad = head_angle_rad();

        vl53l0x_data_t front_data = {0};
        vl53l0x_data_t rear_data = {0};
        bool front_valid = false;
        bool rear_valid = false;
        const bool front_ok = s_tof_front_ready
            && read_tof_if_ready(s_tof_front, &front_data, &front_valid);
        const bool rear_ok = s_tof_rear_ready
            && read_tof_if_ready(s_tof_rear, &rear_data, &rear_valid);
        if (front_ok) {
            front_io_errors = 0;
        } else if (front_io_errors < UINT8_MAX) {
            ++front_io_errors;
        }
        if (rear_ok) {
            rear_io_errors = 0;
        } else if (rear_io_errors < UINT8_MAX) {
            ++rear_io_errors;
        }
        state.front_sensor_fault = !s_tof_front_ready
            || front_io_errors >= TOF_IO_ERROR_LIMIT;
        state.rear_sensor_fault = !s_tof_rear_ready
            || rear_io_errors >= TOF_IO_ERROR_LIMIT;
        state.degraded = !s_tof_front_startup_valid
            || !s_tof_rear_startup_valid
            || state.front_sensor_fault || state.rear_sensor_fault;
        state.fault = s_head_fault
            || (state.front_sensor_fault && state.rear_sensor_fault);

        const int64_t now_us = esp_timer_get_time();
        const nav_pose_t pose = pose_snapshot();
        process_tof_sample(
            &state,
            front_valid,
            &front_data,
            TOF_FRONT_MOUNT_ANGLE_DEG * RAD_PER_DEG,
            true,
            &pose,
            now_us
        );
        process_tof_sample(
            &state,
            rear_valid,
            &rear_data,
            TOF_REAR_MOUNT_ANGLE_DEG * RAD_PER_DEG,
            false,
            &pose,
            now_us
        );

        fit_scan_walls(&state, &pose, now_us);
        state.left_valid = state.left_timestamp_us > 0;
        state.right_valid = state.right_timestamp_us > 0;
        xQueueOverwrite(s_sensor_queue, &state);
        if (reset_scan) {
            scan_point_reset_acknowledge();
        }
        vTaskDelayUntil(&last_wake, period);
    }
}

static float wheel_distance_from_delta(int64_t delta_counts)
{
    const float wheel_circumference_m = PI_F * WHEEL_DIAMETER_M;
    return ((float)delta_counts / encoder_counts_per_wheel_revolution())
        * wheel_circumference_m;
}

static float wheel_speed_estimator_update(
    wheel_speed_estimator_t *estimator, int64_t delta_counts,
    int64_t now_us)
{
    if (estimator == NULL) {
        return 0.0f;
    }

    if (delta_counts != 0) {
        const int64_t pulse_interval_us = now_us - estimator->last_pulse_us;
        if (pulse_interval_us > 0) {
            const float measured_speed = wheel_distance_from_delta(delta_counts)
                * 1000000.0f / (float)pulse_interval_us;
            if (estimator->filtered_speed_m_s * measured_speed < 0.0f) {
                estimator->filtered_speed_m_s = measured_speed;
            } else {
                estimator->filtered_speed_m_s =
                    ENCODER_SPEED_FILTER_ALPHA * measured_speed
                    + (1.0f - ENCODER_SPEED_FILTER_ALPHA)
                        * estimator->filtered_speed_m_s;
            }
        }
        estimator->last_pulse_us = now_us;
    } else if (fabsf(estimator->filtered_speed_m_s) > 0.0f) {
        const float distance_per_count = PI_F * WHEEL_DIAMETER_M
            / encoder_counts_per_wheel_revolution();
        const float expected_interval_us = distance_per_count
            / fabsf(estimator->filtered_speed_m_s) * 1000000.0f;
        if ((float)(now_us - estimator->last_pulse_us)
            >= ENCODER_SPEED_STALE_INTERVAL_FACTOR * expected_interval_us) {
            estimator->filtered_speed_m_s = 0.0f;
        }
    }
    return estimator->filtered_speed_m_s;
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
    int64_t previous_left_count = encoder_snapshot(
        (encoder_id_t)WHEEL_LEFT
    );
    int64_t previous_right_count = encoder_snapshot(
        (encoder_id_t)WHEEL_RIGHT
    );
    int64_t previous_update_us = esp_timer_get_time();
    wheel_speed_estimator_t wheel_speed_estimators[2] = {
        {.last_pulse_us = previous_update_us},
        {.last_pulse_us = previous_update_us},
    };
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
    int64_t last_wheel_motion_us[2] = {0, 0};
    int64_t gyro_error_since_us = 0;
    int64_t tilt_error_since_us = 0;
    uint64_t wrong_direction_counts[2] = {0, 0};
    float previous_wheel_targets[2] = {0.0f, 0.0f};
    bool startup_obstacle_blocked = s_startup_front_obstacle;
    bool safety_fault_latched = false;
    bool encoder_fault_latched = false;
    bool motor_output_fault_latched = false;
    bool estop_was_active = false;
    corner_phase_t corner_phase = CORNER_PHASE_FOLLOWING;
    float corner_target_heading_rad = 0.0f;
    int64_t corner_turn_started_us = 0;
    int64_t corner_turn_stable_since_us = 0;
    int64_t corner_reacquire_started_us = 0;
    int64_t navigation_error_since_us = 0;
    route_leg_t fallback_route[ROUTE_LEG_COUNT] = {0};
    bool route_fallback_active = false;
    bool route_fallback_initialized = false;
    bool route_fallback_localization_failed = false;
    bool route_fallback_turning = false;
    bool route_fallback_finished = false;
    size_t route_fallback_leg = 0;
    float route_fallback_turn_target_rad = 0.0f;
    int64_t route_fallback_turn_started_us = 0;
    int64_t route_fallback_turn_stable_since_us = 0;

    if (!route_build(fallback_route, &pose)) {
        ESP_LOGE(TAG, "Configured fallback route is invalid");
        robot_state_set(ROBOT_STATE_FAULT);
        motor_stop();
        vTaskDelete(NULL);
        return;
    }

    for (;;) {
        imu_sample_t imu = {0};
        sensor_state_t sensors = {0};
        const int64_t now_us = esp_timer_get_time();
        const bool have_imu = xQueuePeek(s_imu_queue, &imu, 0) == pdTRUE;
        const bool have_sensors = xQueuePeek(
            s_sensor_queue, &sensors, 0
        ) == pdTRUE;

        const int64_t left_count = encoder_snapshot(
            (encoder_id_t)WHEEL_LEFT
        );
        const int64_t right_count = encoder_snapshot(
            (encoder_id_t)WHEEL_RIGHT
        );
        const int64_t elapsed_us = now_us - previous_update_us;
        const float dt_s = elapsed_us >= 1000
            ? (float)elapsed_us * 1.0e-6f
            : ROBOT_CONTROL_PERIOD_MS * 0.001f;
        previous_update_us = now_us;

        const int64_t delta_left_counts = left_count - previous_left_count;
        const int64_t delta_right_counts = right_count - previous_right_count;
        const float left_speed = wheel_speed_estimator_update(
            &wheel_speed_estimators[WHEEL_LEFT], delta_left_counts, now_us
        );
        const float right_speed = wheel_speed_estimator_update(
            &wheel_speed_estimators[WHEEL_RIGHT], delta_right_counts, now_us
        );
        previous_left_count = left_count;
        previous_right_count = right_count;

        const bool imu_fresh = have_imu && imu.valid
            && now_us - imu.timestamp_us <= 50000;

        const int64_t wheel_deltas[2] = {
            delta_left_counts,
            delta_right_counts,
        };
        for (size_t wheel = 0; wheel < 2; ++wheel) {
            if (wheel_deltas[wheel] != 0) {
                last_wheel_motion_us[wheel] = now_us;
                if (previous_wheel_targets[wheel] * wheel_deltas[wheel] < 0.0f) {
                    wrong_direction_counts[wheel] +=
                        (uint64_t)llabs(wheel_deltas[wheel]);
                } else {
                    wrong_direction_counts[wheel] = 0;
                }
            } else if (fabsf(previous_wheel_targets[wheel])
                       < ENCODER_STALL_MIN_SPEED_MPS) {
                last_wheel_motion_us[wheel] = now_us;
                wrong_direction_counts[wheel] = 0;
            }

            if (fabsf(previous_wheel_targets[wheel])
                    >= ENCODER_STALL_MIN_SPEED_MPS
                && last_wheel_motion_us[wheel] == 0) {
                last_wheel_motion_us[wheel] = now_us;
            }

            if (wrong_direction_counts[wheel]
                    >= ENCODER_WRONG_DIRECTION_COUNT_LIMIT) {
                if (!encoder_fault_latched) {
                    ESP_LOGE(TAG,
                             "Wheel %u encoder direction disagrees with command",
                             (unsigned)wheel);
                }
                encoder_fault_latched = true;
            }
            if (fabsf(previous_wheel_targets[wheel])
                    >= ENCODER_STALL_MIN_SPEED_MPS
                && now_us - last_wheel_motion_us[wheel]
                    >= (int64_t)ENCODER_STALL_TIMEOUT_MS * 1000) {
                if (!encoder_fault_latched) {
                    ESP_LOGE(TAG,
                             "Wheel %u commanded without encoder pulses; "
                             "latching drive fault",
                             (unsigned)wheel);
                }
                encoder_fault_latched = true;
            }
        }

        const bool excessive_tilt = imu_fresh
            && (fabsf(imu.roll_deg) > IMU_RUNTIME_MAX_TILT_DEG
                || fabsf(imu.pitch_deg) > IMU_RUNTIME_MAX_TILT_DEG);
        if (excessive_tilt) {
            if (tilt_error_since_us == 0) {
                tilt_error_since_us = now_us;
            } else if (now_us - tilt_error_since_us
                       >= (int64_t)IMU_TILT_PERSIST_MS * 1000) {
                if (!safety_fault_latched) {
                    ESP_LOGE(TAG,
                             "IMU tilt exceeded runtime limit; latching stop");
                }
                safety_fault_latched = true;
            }
        } else {
            tilt_error_since_us = 0;
        }

        const float angular_rate_error = imu_fresh
            ? fabsf(imu.gyro_z_rad_s
                - s_commanded_angular_speed_rad_s)
            : 0.0f;
        const bool unexpected_rotation = imu_fresh
            && (angular_rate_error > IMU_UNCOMMANDED_GYRO_ERROR_RAD_S
                || fabsf(imu.gyro_x_rad_s)
                    > IMU_UNCOMMANDED_GYRO_ERROR_RAD_S
                || fabsf(imu.gyro_y_rad_s)
                    > IMU_UNCOMMANDED_GYRO_ERROR_RAD_S);
        if (unexpected_rotation) {
            if (gyro_error_since_us == 0) {
                gyro_error_since_us = now_us;
            } else if (now_us - gyro_error_since_us
                       >= (int64_t)IMU_UNCOMMANDED_GYRO_PERSIST_MS * 1000) {
                if (!safety_fault_latched) {
                    ESP_LOGE(TAG,
                             "Unexpected IMU rotation; latching drive stop");
                }
                safety_fault_latched = true;
            }
        } else {
            gyro_error_since_us = 0;
        }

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
            wall_measurements_valid[side] =
                corner_phase != CORNER_PHASE_SCANNING
                && corner_phase != CORNER_PHASE_TURNING
                && have_sensors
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

        const bool navigation_error =
            !navigation_fresh
            || !isfinite(sensors.lateral_error_m)
            || !isfinite(sensors.heading_error_rad)
            || fabsf(sensors.lateral_error_m)
                > ROUTE_FALLBACK_MAX_LATERAL_ERROR_M
            || fabsf(sensors.heading_error_rad)
                > ROUTE_FALLBACK_MAX_HEADING_ERROR_RAD;
        if (!route_fallback_active
            && corner_phase == CORNER_PHASE_FOLLOWING
            && s_initial_scan_complete
            && imu_fresh && forward_fresh
            && !sensors.fault) {
            if (navigation_error) {
                if (navigation_error_since_us == 0) {
                    navigation_error_since_us = now_us;
                } else if (now_us - navigation_error_since_us
                           >= (int64_t)ROUTE_FALLBACK_NAV_ERROR_MS * 1000) {
                    route_fallback_active = true;
                }
            } else {
                navigation_error_since_us = 0;
            }
        } else if (!navigation_error) {
            navigation_error_since_us = 0;
        }

        if (!route_fallback_active
            && corner_phase == CORNER_PHASE_BLOCKED
            && imu_fresh && forward_fresh
            && sensors.forward_range_m > TOF_STOP_DISTANCE_M
            && !sensors.fault) {
            route_fallback_active = true;
        }

        if (route_fallback_active && !route_fallback_initialized
            && !route_fallback_localization_failed) {
            float route_fraction = 0.0f;
            float route_cross_track_m = INFINITY;
            if (route_find_nearest_leg(
                    fallback_route, &pose, &route_fallback_leg,
                    &route_fraction, &route_cross_track_m)
                && route_cross_track_m
                    <= ROUTE_FALLBACK_MAX_CROSS_TRACK_M) {
                route_fallback_initialized = true;
                route_fallback_turning = false;
                route_fallback_finished = false;
                previous_linear_speed = 0.0f;
                ESP_LOGW(TAG,
                         "Switching to measured-route fallback at leg %u/%u "
                         "(progress %.0f%%, offset %.2f m)",
                         (unsigned)(route_fallback_leg + 1U),
                         (unsigned)ROUTE_LEG_COUNT,
                         route_fraction * 100.0f, route_cross_track_m);
            } else {
                ESP_LOGE(TAG,
                         "Cannot locate robot on measured route; "
                         "remaining stopped");
                route_fallback_localization_failed = true;
            }
            head_hold_center_set(true);
            corner_phase = CORNER_PHASE_FOLLOWING;
        }

        if (imu_fresh && imu.impact) {
            if (!safety_fault_latched) {
                ESP_LOGE(TAG,
                         "Impact detected; wheel motors latched off until reboot");
            }
            safety_fault_latched = true;
        }

        if (startup_obstacle_blocked && s_initial_scan_complete
            && forward_fresh
            && sensors.forward_range_m > TOF_STOP_DISTANCE_M) {
            startup_obstacle_blocked = false;
            ESP_LOGI(TAG,
                     "Initial obstacle gate cleared by fresh post-scan ToF");
        }

        if (safety_fault_latched) {
            robot_state_set(ROBOT_STATE_EMERGENCY);
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();
        } else if (encoder_fault_latched || motor_output_fault_latched
                   || s_head_fault
                   || (have_sensors && sensors.fault)
                   || !s_tof_front_startup_valid) {
            robot_state_set(ROBOT_STATE_FAULT);
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();
        } else if (estop_active) {
            robot_state_set(ROBOT_STATE_EMERGENCY);
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();
            if (!estop_was_active) {
                ESP_LOGW(TAG, "Emergency stop active; drive outputs stopped");
            }
        } else if (route_fallback_active) {
            robot_state_set(ROBOT_STATE_ROUTE_FALLBACK);
            if (!route_fallback_initialized
                || route_fallback_localization_failed
                || route_fallback_finished
                || !imu_fresh || !forward_fresh
                || fabsf(head_angle_rad())
                    > HEAD_ENCODER_ERROR_TOLERANCE_DEG * RAD_PER_DEG) {
                s_current_linear_speed_m_s = 0.0f;
                s_commanded_angular_speed_rad_s = 0.0f;
                previous_wheel_targets[0] = 0.0f;
                previous_wheel_targets[1] = 0.0f;
                motor_stop();
            } else if (sensors.forward_range_m <= TOF_STOP_DISTANCE_M) {
                ESP_LOGE(TAG,
                         "Measured-route fallback reached critical front "
                         "clearance; stopping");
                route_fallback_localization_failed = true;
                s_current_linear_speed_m_s = 0.0f;
                s_commanded_angular_speed_rad_s = 0.0f;
                previous_wheel_targets[0] = 0.0f;
                previous_wheel_targets[1] = 0.0f;
                motor_stop();
            } else if (route_fallback_turning) {
                const float heading_error = nav_wrap_angle(
                    route_fallback_turn_target_rad - pose.theta_rad
                );
                const bool heading_settled =
                    fabsf(heading_error)
                        <= ROUTE_FALLBACK_TURN_TOLERANCE_DEG * RAD_PER_DEG
                    && fabsf(imu.gyro_z_rad_s)
                        <= ROUTE_FALLBACK_TURN_RATE_TOLERANCE_RAD_S;
                float angular_speed = 0.0f;
                if (heading_settled) {
                    if (route_fallback_turn_stable_since_us == 0) {
                        route_fallback_turn_stable_since_us = now_us;
                    } else if (now_us - route_fallback_turn_stable_since_us
                               >= (int64_t)
                                   ROUTE_FALLBACK_TURN_STABLE_MS * 1000) {
                        route_fallback_turning = false;
                        route_fallback_turn_stable_since_us = 0;
                        ++route_fallback_leg;
                        previous_linear_speed = 0.0f;
                        wheel_controller_reset(&left_controller);
                        wheel_controller_reset(&right_controller);
                        s_commanded_angular_speed_rad_s = 0.0f;
                        previous_wheel_targets[0] = 0.0f;
                        previous_wheel_targets[1] = 0.0f;
                        motor_stop();
                        ESP_LOGI(TAG,
                                 "Measured route turn complete; next leg %u/%u",
                                 (unsigned)(route_fallback_leg + 1U),
                                 (unsigned)ROUTE_LEG_COUNT);
                    }
                } else {
                    route_fallback_turn_stable_since_us = 0;
                    if (now_us - route_fallback_turn_started_us
                        >= (int64_t)
                            ROUTE_FALLBACK_TURN_TIMEOUT_MS * 1000) {
                        ESP_LOGE(TAG,
                                 "Measured-route turn timed out; stopping");
                        route_fallback_localization_failed = true;
                    } else {
                        angular_speed = fminf(
                            fmaxf(ROUTE_FALLBACK_TURN_KP * heading_error
                                      - ROUTE_FALLBACK_TURN_KD
                                          * imu.gyro_z_rad_s,
                                  -ROUTE_FALLBACK_TURN_MAX_RAD_S),
                            ROUTE_FALLBACK_TURN_MAX_RAD_S
                        );
                    }
                }

                s_current_linear_speed_m_s = 0.0f;
                if (route_fallback_turning) {
                    const float left_target =
                        -angular_speed * WHEEL_BASE_M * 0.5f;
                    const float right_target =
                        angular_speed * WHEEL_BASE_M * 0.5f;
                    s_commanded_angular_speed_rad_s = angular_speed;
                    previous_wheel_targets[0] = left_target;
                    previous_wheel_targets[1] = right_target;
                    const esp_err_t left_err = set_motor_output(
                        WHEEL_LEFT, left_target, left_speed, dt_s,
                        &left_controller
                    );
                    const esp_err_t right_err = set_motor_output(
                        WHEEL_RIGHT, right_target, right_speed, dt_s,
                        &right_controller
                    );
                    if (left_err != ESP_OK || right_err != ESP_OK
                        || motor_standby(true) != ESP_OK) {
                        ESP_LOGE(TAG,
                                 "Measured-route turn output failed; "
                                 "latching drive fault");
                        motor_output_fault_latched = true;
                        previous_wheel_targets[0] = 0.0f;
                        previous_wheel_targets[1] = 0.0f;
                        s_commanded_angular_speed_rad_s = 0.0f;
                        motor_stop();
                    }
                }
            } else if (route_fallback_leg >= ROUTE_LEG_COUNT) {
                route_fallback_finished = true;
                ESP_LOGI(TAG,
                         "Measured route reached its finish; motors stopped");
                previous_wheel_targets[0] = 0.0f;
                previous_wheel_targets[1] = 0.0f;
                s_current_linear_speed_m_s = 0.0f;
                s_commanded_angular_speed_rad_s = 0.0f;
                motor_stop();
            } else {
                const route_leg_t *leg =
                    &fallback_route[route_fallback_leg];
                const float dx = pose.x_m - leg->start.x_m;
                const float dy = pose.y_m - leg->start.y_m;
                const float along_m =
                    dx * cosf(leg->heading_rad)
                    + dy * sinf(leg->heading_rad);
                const float remaining_m = leg->length_m - along_m;
                const float cross_track_m =
                    route_leg_cross_track(leg, &pose);
                if (!isfinite(remaining_m) || !isfinite(cross_track_m)
                    || fabsf(cross_track_m)
                        > ROUTE_FALLBACK_MAX_CROSS_TRACK_M) {
                    ESP_LOGE(TAG,
                             "Measured-route cross-track error %.2f m; "
                             "stopping instead of guessing",
                             cross_track_m);
                    route_fallback_localization_failed = true;
                    previous_wheel_targets[0] = 0.0f;
                    previous_wheel_targets[1] = 0.0f;
                    s_current_linear_speed_m_s = 0.0f;
                    s_commanded_angular_speed_rad_s = 0.0f;
                    motor_stop();
                } else if (remaining_m <= ROUTE_FALLBACK_CAPTURE_RADIUS_M) {
                    if (leg->turn_after == 0) {
                        route_fallback_finished = true;
                        ESP_LOGI(TAG,
                                 "Measured route reached its finish; "
                                 "motors stopped");
                    } else {
                        route_fallback_turn_target_rad = nav_wrap_angle(
                            leg->heading_rad
                                + leg->turn_after * PI_F * 0.5f
                        );
                        route_fallback_turn_started_us = now_us;
                        route_fallback_turn_stable_since_us = 0;
                        route_fallback_turning = true;
                        previous_linear_speed = 0.0f;
                        ESP_LOGI(TAG,
                                 "Measured route: end of leg %u/%u, "
                                 "turn %s to yaw %.3f rad",
                                 (unsigned)(route_fallback_leg + 1U),
                                 (unsigned)ROUTE_LEG_COUNT,
                                 leg->turn_after > 0 ? "left" : "right",
                                 route_fallback_turn_target_rad);
                    }
                    previous_wheel_targets[0] = 0.0f;
                    previous_wheel_targets[1] = 0.0f;
                    s_current_linear_speed_m_s = 0.0f;
                    s_commanded_angular_speed_rad_s = 0.0f;
                    wheel_controller_reset(&left_controller);
                    wheel_controller_reset(&right_controller);
                    motor_stop();
                } else {
                    const float heading_error = nav_wrap_angle(
                        leg->heading_rad - pose.theta_rad
                    );
                    const float angular_speed = fminf(
                        fmaxf(
                            ROUTE_FALLBACK_HEADING_KP * heading_error
                                - ROUTE_FALLBACK_CROSS_TRACK_KP
                                    * cross_track_m
                                - ROUTE_FALLBACK_TURN_KD
                                    * imu.gyro_z_rad_s,
                            -ROBOT_MAX_ANGULAR_SPEED_RAD_S
                        ),
                        ROBOT_MAX_ANGULAR_SPEED_RAD_S
                    );
                    float linear_speed = ROUTE_FALLBACK_SPEED_MPS;
                    if (sensors.forward_range_m < TOF_SLOW_DISTANCE_M) {
                        linear_speed *= fmaxf(
                            0.25f,
                            sensors.forward_range_m / TOF_SLOW_DISTANCE_M
                        );
                    }
                    linear_speed = fminf(
                        linear_speed,
                        fmaxf(0.0f,
                              previous_linear_speed
                                  + NAV_MAX_ACCEL_M_S2 * dt_s)
                    );
                    previous_linear_speed = linear_speed;
                    s_current_linear_speed_m_s = linear_speed;
                    s_commanded_angular_speed_rad_s = angular_speed;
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
                    previous_wheel_targets[0] = left_target;
                    previous_wheel_targets[1] = right_target;
                    const esp_err_t left_err = set_motor_output(
                        WHEEL_LEFT, left_target, left_speed, dt_s,
                        &left_controller
                    );
                    const esp_err_t right_err = set_motor_output(
                        WHEEL_RIGHT, right_target, right_speed, dt_s,
                        &right_controller
                    );
                    if (left_err != ESP_OK || right_err != ESP_OK
                        || motor_standby(true) != ESP_OK) {
                        ESP_LOGE(TAG,
                                 "Measured-route drive output failed; "
                                 "latching drive fault");
                        motor_output_fault_latched = true;
                        previous_wheel_targets[0] = 0.0f;
                        previous_wheel_targets[1] = 0.0f;
                        s_commanded_angular_speed_rad_s = 0.0f;
                        motor_stop();
                    }
                }
            }
        } else if (corner_phase == CORNER_PHASE_BLOCKED) {
            robot_state_set(ROBOT_STATE_OBSTACLE_STOP);
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();
        } else if (corner_phase == CORNER_PHASE_SCANNING) {
            robot_state_set(ROBOT_STATE_CORNER_SCAN);
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();

            const corner_scan_result_t scan = corner_scan_snapshot();
            if (scan.complete) {
                const int direction = corner_select_turn_direction(&scan);
                if (direction == 0) {
                    ESP_LOGE(TAG,
                             "Corner scan found no side with enough clearance; "
                             "holding stopped");
                    corner_phase = CORNER_PHASE_BLOCKED;
                    robot_state_set(ROBOT_STATE_OBSTACLE_STOP);
                } else {
                    corner_target_heading_rad = nav_wrap_angle(
                        pose.theta_rad + direction * PI_F * 0.5f
                    );
                    corner_turn_started_us = now_us;
                    corner_turn_stable_since_us = 0;
                    corner_phase = CORNER_PHASE_TURNING;
                    head_hold_center_set(true);
                    ESP_LOGI(TAG,
                             "Corner exit selected: %s, target yaw=%.3f rad",
                             direction > 0 ? "left" : "right",
                             corner_target_heading_rad);
                }
            }
        } else if (corner_phase == CORNER_PHASE_TURNING) {
            robot_state_set(ROBOT_STATE_TURNING);
            s_current_linear_speed_m_s = 0.0f;
            if (!imu_fresh || !forward_fresh) {
                robot_state_set(ROBOT_STATE_WAITING_FOR_SENSORS);
                s_commanded_angular_speed_rad_s = 0.0f;
                previous_wheel_targets[0] = 0.0f;
                previous_wheel_targets[1] = 0.0f;
                wheel_controller_reset(&left_controller);
                wheel_controller_reset(&right_controller);
                motor_stop();
            } else if (sensors.forward_range_m <= TOF_STOP_DISTANCE_M) {
                ESP_LOGE(TAG,
                         "Corner turn clearance became critical; stopping");
                corner_phase = CORNER_PHASE_BLOCKED;
                robot_state_set(ROBOT_STATE_OBSTACLE_STOP);
                s_commanded_angular_speed_rad_s = 0.0f;
                previous_wheel_targets[0] = 0.0f;
                previous_wheel_targets[1] = 0.0f;
                motor_stop();
            } else if (now_us - corner_turn_started_us
                       >= (int64_t)CORNER_TURN_TIMEOUT_MS * 1000) {
                ESP_LOGE(TAG, "90-degree turn timed out; latching emergency stop");
                safety_fault_latched = true;
                robot_state_set(ROBOT_STATE_EMERGENCY);
                s_commanded_angular_speed_rad_s = 0.0f;
                previous_wheel_targets[0] = 0.0f;
                previous_wheel_targets[1] = 0.0f;
                motor_stop();
            } else {
                const float heading_error = nav_wrap_angle(
                    corner_target_heading_rad - pose.theta_rad
                );
                const bool heading_settled =
                    fabsf(heading_error)
                        <= CORNER_TURN_TOLERANCE_DEG * RAD_PER_DEG
                    && fabsf(imu.gyro_z_rad_s)
                        <= CORNER_TURN_RATE_TOLERANCE_RAD_S;
                float angular_speed = 0.0f;
                if (heading_settled) {
                    if (corner_turn_stable_since_us == 0) {
                        corner_turn_stable_since_us = now_us;
                    } else if (now_us - corner_turn_stable_since_us
                               >= (int64_t)CORNER_TURN_STABLE_MS * 1000) {
                        corner_phase = CORNER_PHASE_REACQUIRING;
                        corner_reacquire_started_us = now_us;
                        scan_point_reset_request();
                        head_hold_center_set(false);
                        wheel_controller_reset(&left_controller);
                        wheel_controller_reset(&right_controller);
                        s_commanded_angular_speed_rad_s = 0.0f;
                        previous_wheel_targets[0] = 0.0f;
                        previous_wheel_targets[1] = 0.0f;
                        motor_stop();
                    }
                } else {
                    corner_turn_stable_since_us = 0;
                    angular_speed = fminf(
                        fmaxf(CORNER_TURN_KP * heading_error
                                  - CORNER_TURN_KD * imu.gyro_z_rad_s,
                              -CORNER_TURN_MAX_ANGULAR_RAD_S),
                        CORNER_TURN_MAX_ANGULAR_RAD_S
                    );
                }

                if (corner_phase == CORNER_PHASE_TURNING) {
                    const float left_target =
                        -angular_speed * WHEEL_BASE_M * 0.5f;
                    const float right_target =
                        angular_speed * WHEEL_BASE_M * 0.5f;
                    s_commanded_angular_speed_rad_s = angular_speed;
                    previous_wheel_targets[0] = left_target;
                    previous_wheel_targets[1] = right_target;
                    const esp_err_t left_err = set_motor_output(
                        WHEEL_LEFT, left_target, left_speed, dt_s,
                        &left_controller
                    );
                    const esp_err_t right_err = set_motor_output(
                        WHEEL_RIGHT, right_target, right_speed, dt_s,
                        &right_controller
                    );
                    if (left_err != ESP_OK || right_err != ESP_OK
                        || motor_standby(true) != ESP_OK) {
                        ESP_LOGE(TAG,
                                 "Motor output failed during corner turn; "
                                 "latching drive fault");
                        motor_output_fault_latched = true;
                        robot_state_set(ROBOT_STATE_FAULT);
                        s_commanded_angular_speed_rad_s = 0.0f;
                        previous_wheel_targets[0] = 0.0f;
                        previous_wheel_targets[1] = 0.0f;
                        motor_stop();
                    }
                }
            }
        } else if (corner_phase == CORNER_PHASE_REACQUIRING) {
            robot_state_set(ROBOT_STATE_CORNER_VALIDATE);
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();

            if (now_us - corner_reacquire_started_us
                >= (int64_t)CORNER_REACQUIRE_TIMEOUT_MS * 1000) {
                ESP_LOGE(TAG,
                         "Could not reacquire both corridor walls after turn");
                corner_phase = CORNER_PHASE_BLOCKED;
            } else if (scan_point_reset_was_acknowledged()
                       && navigation_fresh && sides_fresh && forward_fresh
                       && sensors.forward_range_m > TOF_STOP_DISTANCE_M) {
                corner_phase = CORNER_PHASE_FOLLOWING;
                center_history_count = 0;
                filtered_curvature = 0.0f;
                ESP_LOGI(TAG,
                         "New corridor heading validated; resuming wall following");
            }
        } else if (corner_phase == CORNER_PHASE_FOLLOWING
                   && forward_fresh
                   && sensors.forward_range_m
                       <= CORNER_APPROACH_DISTANCE_M
                   && sensors.forward_range_m > TOF_STOP_DISTANCE_M) {
            ESP_LOGI(TAG,
                     "Corner ahead at %.3f m; stopping for a wide scan",
                     sensors.forward_range_m);
            corner_phase = CORNER_PHASE_SCANNING;
            corner_scan_request();
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();
        } else if (!ROBOT_MOTOR_ENABLE || !s_initial_scan_complete
            || !imu_fresh || !sides_fresh || !forward_fresh
            || !navigation_fresh) {
            robot_state_set(ROBOT_STATE_WAITING_FOR_SENSORS);
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
            motor_stop();
        } else if (sensors.forward_range_m <= TOF_STOP_DISTANCE_M
                   || startup_obstacle_blocked
                   || sensors.left_clearance_m <= TOF_STOP_DISTANCE_M
                   || sensors.right_clearance_m <= TOF_STOP_DISTANCE_M) {
            robot_state_set(ROBOT_STATE_OBSTACLE_STOP);
            wheel_controller_reset(&left_controller);
            wheel_controller_reset(&right_controller);
            previous_linear_speed = 0.0f;
            s_current_linear_speed_m_s = 0.0f;
            s_commanded_angular_speed_rad_s = 0.0f;
            previous_wheel_targets[0] = 0.0f;
            previous_wheel_targets[1] = 0.0f;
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
            float linear_speed = sensors.degraded
                ? fminf(local_speed, TOF_DEGRADED_MAX_LINEAR_SPEED_MPS)
                : local_speed;
            if (sensors.degraded) {
                robot_state_set(ROBOT_STATE_DEGRADED);
            } else if (sensors.forward_range_m < TOF_SLOW_DISTANCE_M) {
                robot_state_set(ROBOT_STATE_REDUCING);
            } else if (previous_linear_speed < ROBOT_INITIAL_LINEAR_SPEED_MPS) {
                robot_state_set(ROBOT_STATE_START_RAMP);
            } else {
                robot_state_set(ROBOT_STATE_ADVANCING);
            }
            bool planner_ok = true;
            if (s_track.closed) {
                float track_speed = 0.0f;
                if (!nav_track_speed_at(
                        &s_track, center_point, &track_cursor,
                        NAV_TRACK_LOOKAHEAD_NODES, &track_speed)) {
                    ESP_LOGE(TAG, "Full-track speed lookup failed; stopping");
                    planner_ok = false;
                } else {
                    linear_speed = fminf(linear_speed, track_speed);
                }
            }
            if (!planner_ok) {
                robot_state_set(ROBOT_STATE_FAULT);
                wheel_controller_reset(&left_controller);
                wheel_controller_reset(&right_controller);
                previous_linear_speed = 0.0f;
                s_current_linear_speed_m_s = 0.0f;
                s_commanded_angular_speed_rad_s = 0.0f;
                previous_wheel_targets[0] = 0.0f;
                previous_wheel_targets[1] = 0.0f;
                motor_stop();
            } else {
                previous_linear_speed = linear_speed;
                s_current_linear_speed_m_s = linear_speed;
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
                if (fabsf(angular_speed) >= 0.1f
                    && !sensors.degraded
                    && sensors.forward_range_m >= TOF_SLOW_DISTANCE_M) {
                    robot_state_set(ROBOT_STATE_TURNING);
                }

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
                s_commanded_angular_speed_rad_s = angular_speed;
                previous_wheel_targets[0] = left_target;
                previous_wheel_targets[1] = right_target;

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
                             "Wheel motor output failed; latching drive fault");
                    motor_output_fault_latched = true;
                    robot_state_set(ROBOT_STATE_FAULT);
                    previous_wheel_targets[0] = 0.0f;
                    previous_wheel_targets[1] = 0.0f;
                    s_commanded_angular_speed_rad_s = 0.0f;
                    motor_stop();
                } else if (motor_standby(true) != ESP_OK) {
                    ESP_LOGE(TAG,
                             "TB6612 standby control failed; latching drive fault");
                    motor_output_fault_latched = true;
                    robot_state_set(ROBOT_STATE_FAULT);
                    previous_wheel_targets[0] = 0.0f;
                    previous_wheel_targets[1] = 0.0f;
                    s_commanded_angular_speed_rad_s = 0.0f;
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
            const robot_state_t state = robot_state_snapshot();
            ESP_LOGI(
                TAG,
                "state=%s pose=(%.2f,%.2f,%.2f) e=%.3f psi=%.3f "
                "head=%.1f deg k=%.2f points=%u "
                "gyro_z=%.3f bias=%.4f left=%.3f right=%.3f front=%.3f "
                "nav=%d imu_ok=%d safety_fault=%d degraded=%d "
                "enc_L=%lld enc_R=%lld enc_head=%lld",
                robot_state_name(state),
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
                sensors.degraded,
                (long long)encoder_snapshot((encoder_id_t)WHEEL_LEFT),
                (long long)encoder_snapshot((encoder_id_t)WHEEL_RIGHT),
                (long long)encoder_snapshot(ENCODER_HEAD)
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
        robot_state_set(ROBOT_STATE_FAULT);
        motor_stop();
        ESP_ERROR_CHECK(ESP_FAIL);
    }
}

static bool robot_parameters_valid(void)
{
    return WHEEL_DIAMETER_M > 0.0f
        && WHEEL_BASE_M > 0.0f
        && ROBOT_BODY_WIDTH_M > 0.0f
        && ROBOT_BODY_LENGTH_M > 0.0f
        && ROBOT_CONTROL_PERIOD_MS > 0
        && ENCODER_LINES_PER_MOTOR_REV > 0.0f
        && ENCODER_MOTOR_REV_PER_WHEEL_REV > 0.0f
        && ENCODER_COUNTS_PER_LINE_REVOLUTION > 0.0f
        && HEAD_ENCODER_LINES_PER_OUTPUT_REV > 0.0f
        && HEAD_ENCODER_COUNTS_PER_LINE_REVOLUTION > 0.0f
        && ROBOT_MAX_LINEAR_SPEED_MPS > 0.0f
        && ROBOT_INITIAL_LINEAR_SPEED_MPS > 0.0f
        && ROBOT_INITIAL_LINEAR_SPEED_MPS <= ROBOT_MAX_LINEAR_SPEED_MPS
        && ENCODER_SPEED_FILTER_ALPHA > 0.0f
        && ENCODER_SPEED_FILTER_ALPHA <= 1.0f
        && ENCODER_SPEED_STALE_INTERVAL_FACTOR > 1.0f
        && CORNER_APPROACH_DISTANCE_M > TOF_STOP_DISTANCE_M
        && CORNER_TURN_OPENING_MIN_M >= ROBOT_BODY_WIDTH_M
        && CORNER_SCAN_SAMPLES >= 3
        && CORNER_SCAN_TIMEOUT_MS > 0
        && CORNER_TURN_KP > 0.0f
        && CORNER_TURN_KD >= 0.0f
        && CORNER_TURN_MAX_ANGULAR_RAD_S > 0.0f
        && CORNER_TURN_MAX_ANGULAR_RAD_S
            <= ROBOT_MAX_ANGULAR_SPEED_RAD_S
        && CORNER_TURN_TOLERANCE_DEG > 0.0f
        && CORNER_TURN_RATE_TOLERANCE_RAD_S > 0.0f
        && CORNER_TURN_STABLE_MS > 0
        && CORNER_TURN_TIMEOUT_MS > 0
        && CORNER_REACQUIRE_TIMEOUT_MS > 0
        && ROUTE_FALLBACK_NAV_ERROR_MS > 0
        && ROUTE_FALLBACK_MAX_LATERAL_ERROR_M > 0.0f
        && ROUTE_FALLBACK_MAX_HEADING_ERROR_RAD > 0.0f
        && ROUTE_FALLBACK_MAX_HEADING_ERROR_RAD < PI_F
        && ROUTE_FALLBACK_MAX_CROSS_TRACK_M > 0.0f
        && ROUTE_FALLBACK_CAPTURE_RADIUS_M > 0.0f
        && ROUTE_FALLBACK_SPEED_MPS > 0.0f
        && ROUTE_FALLBACK_SPEED_MPS <= ROBOT_MAX_LINEAR_SPEED_MPS
        && ROUTE_FALLBACK_HEADING_KP > 0.0f
        && ROUTE_FALLBACK_CROSS_TRACK_KP > 0.0f
        && ROUTE_FALLBACK_TURN_KP > 0.0f
        && ROUTE_FALLBACK_TURN_KD >= 0.0f
        && ROUTE_FALLBACK_TURN_MAX_RAD_S > 0.0f
        && ROUTE_FALLBACK_TURN_MAX_RAD_S
            <= ROBOT_MAX_ANGULAR_SPEED_RAD_S
        && ROUTE_FALLBACK_TURN_TOLERANCE_DEG > 0.0f
        && ROUTE_FALLBACK_TURN_RATE_TOLERANCE_RAD_S > 0.0f
        && ROUTE_FALLBACK_TURN_STABLE_MS > 0
        && ROUTE_FALLBACK_TURN_TIMEOUT_MS > 0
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
        && HEAD_SERVO_PWM_FREQUENCY_HZ > 0
        && HEAD_SERVO_MIN_PULSE_US < HEAD_SERVO_CENTER_PULSE_US
        && HEAD_SERVO_CENTER_PULSE_US < HEAD_SERVO_MAX_PULSE_US
        && HEAD_SERVO_DEGREES_PER_REV > 0.0f
        && HEAD_SERVO_SCAN_LIMIT_DEG > 0.0f
        && HEAD_SERVO_SCAN_LIMIT_DEG < HEAD_SERVO_DEGREES_PER_REV * 0.5f
        && HEAD_SERVO_INITIAL_SCAN_DEG > 0.0f
        && HEAD_SERVO_INITIAL_SCAN_DEG <= HEAD_SERVO_SCAN_LIMIT_DEG
        && HEAD_SERVO_CRUISE_SCAN_DEG > 0.0f
        && HEAD_SERVO_CRUISE_SCAN_DEG <= HEAD_SERVO_SCAN_LIMIT_DEG
        && HEAD_WIDE_SCAN_EVERY_CRUISE_CYCLES > 0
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
        && (HEAD_ENCODER_SIGN == 1 || HEAD_ENCODER_SIGN == -1)
        && (ROBOT_TB6612_STBY_GPIO_CONTROL
            || ROBOT_TB6612_STBY_EXTERNAL_CUTOFF);
}

void app_main(void)
{
    robot_state_set(ROBOT_STATE_INITIALIZING);
    if (!robot_parameters_valid()) {
        ESP_LOGE(TAG, "Invalid reference values in robot_config.h");
        robot_state_set(ROBOT_STATE_FAULT);
        ESP_ERROR_CHECK(ESP_ERR_INVALID_ARG);
    }

    ESP_LOGI(TAG, "INICIALIZANDO: motor PWM zero; center head manually first");
    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(emergency_stop_init());
    ESP_ERROR_CHECK(encoders_init());

    robot_state_set(ROBOT_STATE_SELF_TEST);
    ESP_LOGI(TAG, "AUTOTESTE: initializing BMI160 and independent ToF buses");
    ESP_ERROR_CHECK(imu_init());
    ESP_ERROR_CHECK(tof_init());

    float rear_startup_median_m = NAN;
    s_tof_front_startup_valid = s_tof_front_ready
        && tof_startup_median(
            s_tof_front, "Front", &s_startup_front_median_m
        );
    s_tof_rear_startup_valid = s_tof_rear_ready
        && tof_startup_median(
            s_tof_rear, "Rear", &rear_startup_median_m
        );
    s_startup_front_obstacle = s_tof_front_startup_valid
        && s_startup_front_median_m <= TOF_STOP_DISTANCE_M;
    if (!s_tof_front_startup_valid) {
        ESP_LOGE(TAG,
                 "Front ToF startup check failed; wheel motion remains locked");
    } else if (s_startup_front_obstacle) {
        ESP_LOGW(TAG,
                 "Initial front median %.3f m is critical; "
                 "motion waits for the scan to confirm a clear path",
                 s_startup_front_median_m);
    } else if (!s_tof_rear_startup_valid) {
        ESP_LOGW(TAG,
                 "Rear ToF unavailable; degraded speed limit will apply");
    }

    robot_state_set(ROBOT_STATE_IMU_BIAS);
    ESP_LOGI(TAG,
             "BIAS_IMU: hold robot still and level for about 3 seconds");
    const esp_err_t calibration_error =
        imu_calibrate_gyro_bias(&s_imu_calibration);
    if (calibration_error != ESP_OK) {
        robot_state_set(ROBOT_STATE_FAULT);
        motor_stop();
        ESP_ERROR_CHECK(calibration_error);
    }

    nav_pose_init(
        &s_pose,
        NAV_INITIAL_X_M,
        NAV_INITIAL_Y_M,
        NAV_INITIAL_HEADING_RAD,
        NAV_INITIAL_POSITION_STD_M,
        NAV_INITIAL_HEADING_STD_RAD,
        s_imu_calibration.gyro_bias_rad_s[2],
        NAV_INITIAL_GYRO_BIAS_STD_RAD_S
    );
    ESP_LOGI(TAG, "Relative yaw reference set to %.3f rad",
             NAV_INITIAL_HEADING_RAD);
    nav_track_reset(&s_track);

    robot_state_set(ROBOT_STATE_HEAD_REFERENCE);
    ESP_LOGW(TAG,
             "No absolute head reference input: manually center the head "
             "before power-up");
    ESP_ERROR_CHECK(head_servo_init());
    vTaskDelay(pdMS_TO_TICKS(500));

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
        head_servo_task, "head_servo_scan", 4096,
        ROBOT_PRIORITY_HEAD, ROBOT_CORE_SENSORS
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
    ESP_LOGW(TAG,
             "Wheel encoder motion test skipped; runtime pulse supervision enabled");
    ESP_LOGW(TAG,
             "Confirm the physical TB6612 STBY/power cutoff before first start");
}
