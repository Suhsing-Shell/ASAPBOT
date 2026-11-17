#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef struct {
    float x_m;
    float y_m;
} nav_point_t;

typedef struct {
    float a;
    float b;
    float c;
    bool valid;
} nav_line_t;

typedef struct {
    float x_m;
    float y_m;
    float theta_rad;
    float gyro_bias_rad_s;
    float covariance[4][4];
} nav_pose_t;

typedef struct {
    float distance_m;
    float encoder_angle_rad;
    float gyro_z_rad_s;
    float dt_s;
    float gyro_weight;
    float sigma_distance_m;
    float sigma_encoder_angle_rad;
    float sigma_gyro_rate_rad_s;
    float sigma_bias_random_walk_rad_s_sqrt_s;
    bool gyro_valid;
} nav_prediction_t;

typedef struct {
    float lateral_error_m;
    float heading_error_rad;
    float left_distance_m;
    float right_distance_m;
} nav_geometry_t;

float nav_wrap_angle(float angle_rad);
void nav_pose_init(nav_pose_t *pose, float x_m, float y_m, float theta_rad,
                   float sigma_position_m, float sigma_heading_rad,
                   float gyro_bias_rad_s, float sigma_gyro_bias_rad_s);
void nav_predict(nav_pose_t *pose, const nav_prediction_t *prediction);
bool nav_fit_tls(const nav_point_t *points, size_t count, size_t min_points,
                 float max_rms_m, nav_line_t *line, float *rms_m);
void nav_line_local_to_global(const nav_line_t *local, const nav_pose_t *pose,
                              nav_line_t *global);
bool nav_compute_geometry(const nav_line_t *left, const nav_line_t *right,
                          nav_geometry_t *geometry);
bool nav_ekf_update_walls(nav_pose_t *pose, const nav_line_t lines[2],
                          const float ranges_m[2],
                          const float beam_angles_rad[2],
                          const bool measurements_valid[2],
                          float sensor_offset_m, float measurement_variance_m2);
float nav_curvature_three_points(nav_point_t first, nav_point_t middle,
                                 nav_point_t last);
