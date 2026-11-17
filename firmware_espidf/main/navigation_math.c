#include "navigation_math.h"

#include <math.h>
#include <string.h>

#include "robot_config.h"

#define NAV_PI_F 3.14159265358979323846f

float nav_wrap_angle(float angle_rad)
{
    return atan2f(sinf(angle_rad), cosf(angle_rad));
}

void nav_pose_init(nav_pose_t *pose, float x_m, float y_m, float theta_rad,
                   float sigma_position_m, float sigma_heading_rad,
                   float gyro_bias_rad_s, float sigma_gyro_bias_rad_s)
{
    memset(pose, 0, sizeof(*pose));
    pose->x_m = x_m;
    pose->y_m = y_m;
    pose->theta_rad = nav_wrap_angle(theta_rad);
    pose->gyro_bias_rad_s = gyro_bias_rad_s;
    pose->covariance[0][0] = sigma_position_m * sigma_position_m;
    pose->covariance[1][1] = sigma_position_m * sigma_position_m;
    pose->covariance[2][2] = sigma_heading_rad * sigma_heading_rad;
    pose->covariance[3][3] =
        sigma_gyro_bias_rad_s * sigma_gyro_bias_rad_s;
}

void nav_predict(nav_pose_t *pose, const nav_prediction_t *prediction)
{
    const float gyro_weight = prediction->gyro_valid
        ? fminf(fmaxf(prediction->gyro_weight, 0.0f), 1.0f) : 0.0f;
    const float gyro_angle_rad =
        (prediction->gyro_z_rad_s - pose->gyro_bias_rad_s) * prediction->dt_s;
    const float angle_rad = gyro_weight * gyro_angle_rad
        + (1.0f - gyro_weight) * prediction->encoder_angle_rad;
    const float theta_mid = pose->theta_rad + 0.5f * angle_rad;
    const float cosine = cosf(theta_mid);
    const float sine = sinf(theta_mid);
    const float jacobian[4][4] = {
        {1.0f, 0.0f, -prediction->distance_m * sine, 0.0f},
        {0.0f, 1.0f, prediction->distance_m * cosine, 0.0f},
        {0.0f, 0.0f, 1.0f, -gyro_weight * prediction->dt_s},
        {0.0f, 0.0f, 0.0f, 1.0f},
    };
    float intermediate[4][4] = {{0.0f}};
    float predicted_covariance[4][4] = {{0.0f}};

    pose->x_m += prediction->distance_m * cosine;
    pose->y_m += prediction->distance_m * sine;
    pose->theta_rad = nav_wrap_angle(pose->theta_rad + angle_rad);

    for (size_t row = 0; row < 4; ++row) {
        for (size_t column = 0; column < 4; ++column) {
            for (size_t k = 0; k < 4; ++k) {
                intermediate[row][column] +=
                    jacobian[row][k] * pose->covariance[k][column];
            }
        }
    }

    for (size_t row = 0; row < 4; ++row) {
        for (size_t column = 0; column < 4; ++column) {
            for (size_t k = 0; k < 4; ++k) {
                predicted_covariance[row][column] +=
                    intermediate[row][k] * jacobian[column][k];
            }
        }
    }

    const float encoder_angle_variance =
        (1.0f - gyro_weight) * (1.0f - gyro_weight)
        * prediction->sigma_encoder_angle_rad
        * prediction->sigma_encoder_angle_rad;
    const float gyro_angle_variance = gyro_weight * gyro_weight
        * prediction->dt_s * prediction->dt_s
        * prediction->sigma_gyro_rate_rad_s
        * prediction->sigma_gyro_rate_rad_s;
    predicted_covariance[0][0] +=
        prediction->sigma_distance_m * prediction->sigma_distance_m;
    predicted_covariance[1][1] +=
        prediction->sigma_distance_m * prediction->sigma_distance_m;
    predicted_covariance[2][2] +=
        encoder_angle_variance + gyro_angle_variance;
    predicted_covariance[3][3] +=
        prediction->sigma_bias_random_walk_rad_s_sqrt_s
        * prediction->sigma_bias_random_walk_rad_s_sqrt_s
        * prediction->dt_s;
    memcpy(pose->covariance, predicted_covariance,
           sizeof(pose->covariance));
}

bool nav_fit_tls(const nav_point_t *points, size_t count, size_t min_points,
                 float max_rms_m, nav_line_t *line, float *rms_m)
{
    if (points == NULL || line == NULL || count < min_points || min_points < 2) {
        return false;
    }

    float mean_x = 0.0f;
    float mean_y = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        mean_x += points[i].x_m;
        mean_y += points[i].y_m;
    }
    mean_x /= (float)count;
    mean_y /= (float)count;

    float variance_x = 0.0f;
    float variance_y = 0.0f;
    float covariance_xy = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        const float dx = points[i].x_m - mean_x;
        const float dy = points[i].y_m - mean_y;
        variance_x += dx * dx;
        variance_y += dy * dy;
        covariance_xy += dx * dy;
    }

    const float spread = variance_x + variance_y;
    if (!isfinite(spread) || spread < 1.0e-5f) {
        return false;
    }

    const float discriminant = sqrtf(
        (variance_x - variance_y) * (variance_x - variance_y)
        + 4.0f * covariance_xy * covariance_xy
    );
    const float minor_variance = fmaxf(
        0.0f, 0.5f * (spread - discriminant)
    );
    const float fit_rms = sqrtf(minor_variance / (float)count);
    if (!isfinite(fit_rms) || fit_rms > max_rms_m) {
        return false;
    }

    const float tangent_angle = 0.5f * atan2f(
        2.0f * covariance_xy, variance_x - variance_y
    );
    line->a = -sinf(tangent_angle);
    line->b = cosf(tangent_angle);
    line->c = -(line->a * mean_x + line->b * mean_y);
    if (line->c < 0.0f) {
        line->a = -line->a;
        line->b = -line->b;
        line->c = -line->c;
    }
    line->valid = true;
    if (rms_m != NULL) {
        *rms_m = fit_rms;
    }
    return true;
}

void nav_line_local_to_global(const nav_line_t *local, const nav_pose_t *pose,
                              nav_line_t *global)
{
    const float cosine = cosf(pose->theta_rad);
    const float sine = sinf(pose->theta_rad);
    global->a = local->a * cosine - local->b * sine;
    global->b = local->a * sine + local->b * cosine;
    global->c = local->c - global->a * pose->x_m - global->b * pose->y_m;
    global->valid = local->valid;
}

static float line_tangent_angle(const nav_line_t *line)
{
    float angle = atan2f(-line->a, line->b);
    while (angle > 0.5f * NAV_PI_F) {
        angle -= NAV_PI_F;
    }
    while (angle < -0.5f * NAV_PI_F) {
        angle += NAV_PI_F;
    }
    return angle;
}

bool nav_compute_geometry(const nav_line_t *left, const nav_line_t *right,
                          nav_geometry_t *geometry)
{
    if (left == NULL || right == NULL || geometry == NULL
        || !left->valid || !right->valid
        || fabsf(left->b) < 0.2f || fabsf(right->b) < 0.2f
        || left->c <= 0.0f || right->c <= 0.0f) {
        return false;
    }

    geometry->left_distance_m = left->c;
    geometry->right_distance_m = right->c;
    geometry->lateral_error_m =
        0.5f * (geometry->right_distance_m - geometry->left_distance_m);
    geometry->heading_error_rad = nav_wrap_angle(
        -0.5f * (line_tangent_angle(left) + line_tangent_angle(right))
    );
    return isfinite(geometry->lateral_error_m)
        && isfinite(geometry->heading_error_rad);
}

bool nav_ekf_update_walls(nav_pose_t *pose, const nav_line_t lines[2],
                          const float ranges_m[2],
                          const float beam_angles_rad[2],
                          const bool measurements_valid[2],
                          float sensor_offset_m, float measurement_variance_m2)
{
    size_t measurement_count = 0;
    float observation[2] = {0.0f, 0.0f};
    float innovation[2] = {0.0f, 0.0f};
    float jacobian[2][4] = {{0.0f}};

    for (size_t side = 0; side < 2; ++side) {
        if (!measurements_valid[side] || !lines[side].valid
            || !isfinite(ranges_m[side]) || ranges_m[side] <= 0.0f
            || !isfinite(beam_angles_rad[side])) {
            continue;
        }

        const float beam_global =
            pose->theta_rad + beam_angles_rad[side];
        const float beam_x = cosf(beam_global);
        const float beam_y = sinf(beam_global);
        const float projection = fabsf(
            lines[side].a * beam_x + lines[side].b * beam_y
        );
        if (projection < TOF_RANGE_MIN_NORMAL_PROJECTION) {
            continue;
        }

        const float sensor_x = pose->x_m + sensor_offset_m * beam_x;
        const float sensor_y = pose->y_m + sensor_offset_m * beam_y;
        float predicted = lines[side].a * sensor_x
            + lines[side].b * sensor_y + lines[side].c;
        float sign = 1.0f;
        if (predicted < 0.0f) {
            predicted = -predicted;
            sign = -1.0f;
        }

        observation[measurement_count] = ranges_m[side] * projection;
        innovation[measurement_count] =
            observation[measurement_count] - predicted;
        jacobian[measurement_count][0] = sign * lines[side].a;
        jacobian[measurement_count][1] = sign * lines[side].b;
        jacobian[measurement_count][2] = sign * sensor_offset_m
            * (-lines[side].a * beam_y + lines[side].b * beam_x);
        ++measurement_count;
    }

    if (measurement_count == 0) {
        return false;
    }

    float innovation_covariance[2][2] = {{0.0f}};
    for (size_t row = 0; row < measurement_count; ++row) {
        for (size_t column = 0; column < measurement_count; ++column) {
            for (size_t i = 0; i < 4; ++i) {
                for (size_t j = 0; j < 4; ++j) {
                    innovation_covariance[row][column] +=
                        jacobian[row][i] * pose->covariance[i][j]
                        * jacobian[column][j];
                }
            }
            if (row == column) {
                innovation_covariance[row][column]
                    += measurement_variance_m2;
            }
        }
    }

    float inverse[2][2] = {{0.0f}};
    if (measurement_count == 1) {
        if (innovation_covariance[0][0] <= 1.0e-9f) {
            return false;
        }
        inverse[0][0] = 1.0f / innovation_covariance[0][0];
    } else {
        const float determinant =
            innovation_covariance[0][0] * innovation_covariance[1][1]
            - innovation_covariance[0][1] * innovation_covariance[1][0];
        if (!isfinite(determinant) || determinant <= 1.0e-12f) {
            return false;
        }
        inverse[0][0] = innovation_covariance[1][1] / determinant;
        inverse[0][1] = -innovation_covariance[0][1] / determinant;
        inverse[1][0] = -innovation_covariance[1][0] / determinant;
        inverse[1][1] = innovation_covariance[0][0] / determinant;
    }

    float mahalanobis_squared = 0.0f;
    for (size_t row = 0; row < measurement_count; ++row) {
        for (size_t column = 0; column < measurement_count; ++column) {
            mahalanobis_squared += innovation[row] * inverse[row][column]
                * innovation[column];
        }
    }
    const float gate = measurement_count == 2 ? 5.991f : 3.841f;
    if (!isfinite(mahalanobis_squared) || mahalanobis_squared > gate) {
        return false;
    }

    float gain[4][2] = {{0.0f}};
    for (size_t row = 0; row < 4; ++row) {
        for (size_t measurement = 0; measurement < measurement_count;
             ++measurement) {
            for (size_t k = 0; k < 4; ++k) {
                for (size_t j = 0; j < measurement_count; ++j) {
                    gain[row][measurement] +=
                        pose->covariance[row][k]
                        * jacobian[j][k] * inverse[j][measurement];
                }
            }
        }
    }

    float state_correction[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (size_t row = 0; row < 4; ++row) {
        for (size_t measurement = 0; measurement < measurement_count;
             ++measurement) {
            state_correction[row] +=
                gain[row][measurement] * innovation[measurement];
        }
    }
    pose->x_m += state_correction[0];
    pose->y_m += state_correction[1];
    pose->theta_rad = nav_wrap_angle(
        pose->theta_rad + state_correction[2]
    );
    pose->gyro_bias_rad_s += state_correction[3];

    float updated_covariance[4][4] = {{0.0f}};
    for (size_t row = 0; row < 4; ++row) {
        for (size_t column = 0; column < 4; ++column) {
            updated_covariance[row][column] = pose->covariance[row][column];
            for (size_t measurement = 0;
                 measurement < measurement_count; ++measurement) {
                for (size_t k = 0; k < 4; ++k) {
                    updated_covariance[row][column] -=
                        gain[row][measurement] * jacobian[measurement][k]
                        * pose->covariance[k][column];
                }
            }
        }
    }
    for (size_t row = 0; row < 4; ++row) {
        for (size_t column = row; column < 4; ++column) {
            const float symmetric = 0.5f
                * (updated_covariance[row][column]
                   + updated_covariance[column][row]);
            pose->covariance[row][column] = symmetric;
            pose->covariance[column][row] = symmetric;
        }
        pose->covariance[row][row] = fmaxf(
            pose->covariance[row][row], 1.0e-9f
        );
    }

    return true;
}

float nav_curvature_three_points(nav_point_t first, nav_point_t middle,
                                 nav_point_t last)
{
    const float first_dx = middle.x_m - first.x_m;
    const float first_dy = middle.y_m - first.y_m;
    const float second_dx = last.x_m - middle.x_m;
    const float second_dy = last.y_m - middle.y_m;
    const float first_length = hypotf(first_dx, first_dy);
    const float second_length = hypotf(second_dx, second_dy);
    const float chord_length = hypotf(last.x_m - first.x_m,
                                      last.y_m - first.y_m);
    const float denominator = first_length * second_length * chord_length;
    if (denominator < 1.0e-6f) {
        return NAN;
    }

    const float cross = first_dx * second_dy - first_dy * second_dx;
    return 2.0f * cross / denominator;
}
