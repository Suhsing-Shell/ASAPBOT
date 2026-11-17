#include "trajectory_planner.h"

#include <math.h>
#include <string.h>

static nav_point_t s_smoothing_points[NAV_TRACK_MAP_CAPACITY];

static float point_distance(nav_point_t first, nav_point_t second)
{
    return hypotf(second.x_m - first.x_m, second.y_m - first.y_m);
}

static void smooth_closed_track(nav_track_t *track)
{
    /* Periodic cubic B-spline evaluated at each control-point knot. */
    for (size_t i = 0; i < track->count; ++i) {
        const nav_point_t previous =
            track->nodes[(i + track->count - 1) % track->count].point;
        const nav_point_t current = track->nodes[i].point;
        const nav_point_t next =
            track->nodes[(i + 1) % track->count].point;
        s_smoothing_points[i] = (nav_point_t) {
            .x_m = (previous.x_m + 4.0f * current.x_m + next.x_m) / 6.0f,
            .y_m = (previous.y_m + 4.0f * current.y_m + next.y_m) / 6.0f,
        };
    }
    for (size_t i = 0; i < track->count; ++i) {
        track->nodes[i].point = s_smoothing_points[i];
    }
}

void nav_track_reset(nav_track_t *track)
{
    memset(track, 0, sizeof(*track));
}

bool nav_track_append(nav_track_t *track, nav_point_t point,
                      float minimum_spacing_m)
{
    if (track == NULL || !isfinite(point.x_m) || !isfinite(point.y_m)
        || !isfinite(minimum_spacing_m) || minimum_spacing_m <= 0.0f
        || track->closed || track->full) {
        return false;
    }

    if (track->count > 0
        && point_distance(track->nodes[track->count - 1].point, point)
            < minimum_spacing_m) {
        return true;
    }
    if (track->count >= NAV_TRACK_MAP_CAPACITY) {
        track->full = true;
        return false;
    }

    track->nodes[track->count].point = point;
    track->nodes[track->count].speed_m_s = 0.0f;
    ++track->count;
    return true;
}

static bool build_cyclic_speed_profile(nav_track_t *track,
                                       float lateral_acceleration_m_s2,
                                       float max_acceleration_m_s2,
                                       float max_braking_m_s2,
                                       float max_speed_m_s,
                                       size_t profile_iterations)
{
    if (track->count < 4 || lateral_acceleration_m_s2 <= 0.0f
        || max_acceleration_m_s2 <= 0.0f || max_braking_m_s2 <= 0.0f
        || max_speed_m_s <= 0.0f || profile_iterations == 0) {
        return false;
    }

    smooth_closed_track(track);
    track->length_m = 0.0f;
    for (size_t i = 0; i < track->count; ++i) {
        const size_t previous = (i + track->count - 1) % track->count;
        const size_t next = (i + 1) % track->count;
        const float incoming_distance =
            point_distance(track->nodes[previous].point,
                           track->nodes[i].point);
        const float outgoing_distance =
            point_distance(track->nodes[i].point,
                           track->nodes[next].point);
        if (incoming_distance < 1.0e-4f || outgoing_distance < 1.0e-4f) {
            return false;
        }
        track->length_m += outgoing_distance;

        const float curvature = nav_curvature_three_points(
            track->nodes[previous].point,
            track->nodes[i].point,
            track->nodes[next].point
        );
        if (!isfinite(curvature)) {
            return false;
        }
        const float curve_speed = fabsf(curvature) > NAV_CURVATURE_MIN_M_INV
            ? sqrtf(lateral_acceleration_m_s2 / fabsf(curvature))
            : max_speed_m_s;
        track->nodes[i].speed_m_s = fminf(curve_speed, max_speed_m_s);
    }

    for (size_t iteration = 0; iteration < profile_iterations; ++iteration) {
        for (size_t offset = 0; offset < track->count; ++offset) {
            const size_t i = track->count - 1 - offset;
            const size_t next = (i + 1) % track->count;
            const float distance =
                point_distance(track->nodes[i].point,
                               track->nodes[next].point);
            const float allowed_speed = sqrtf(
                track->nodes[next].speed_m_s
                    * track->nodes[next].speed_m_s
                + 2.0f * max_braking_m_s2 * distance
            );
            track->nodes[i].speed_m_s = fminf(
                track->nodes[i].speed_m_s, allowed_speed
            );
        }

        for (size_t i = 0; i < track->count; ++i) {
            const size_t previous = (i + track->count - 1) % track->count;
            const float distance =
                point_distance(track->nodes[previous].point,
                               track->nodes[i].point);
            const float allowed_speed = sqrtf(
                track->nodes[previous].speed_m_s
                    * track->nodes[previous].speed_m_s
                + 2.0f * max_acceleration_m_s2 * distance
            );
            track->nodes[i].speed_m_s = fminf(
                track->nodes[i].speed_m_s, allowed_speed
            );
        }
    }

    return isfinite(track->length_m) && track->length_m > 0.0f;
}

bool nav_track_finalize(nav_track_t *track, nav_point_t endpoint,
                        float closure_tolerance_m,
                        float lateral_acceleration_m_s2,
                        float max_acceleration_m_s2,
                        float max_braking_m_s2, float max_speed_m_s,
                        size_t profile_iterations)
{
    if (track == NULL || track->closed || track->count < 3
        || !isfinite(endpoint.x_m) || !isfinite(endpoint.y_m)
        || !isfinite(closure_tolerance_m) || closure_tolerance_m <= 0.0f
        || point_distance(track->nodes[0].point, endpoint)
            > closure_tolerance_m) {
        return false;
    }

    if (point_distance(track->nodes[track->count - 1].point, endpoint)
            >= 0.5f * NAV_TRACK_MAP_SPACING_M
        && track->count < NAV_TRACK_MAP_CAPACITY) {
        track->nodes[track->count++].point = endpoint;
    } else {
        track->nodes[track->count - 1].point = endpoint;
    }

    const nav_point_t start = track->nodes[0].point;
    const float closure_dx = endpoint.x_m - start.x_m;
    const float closure_dy = endpoint.y_m - start.y_m;
    for (size_t i = 1; i < track->count; ++i) {
        const float fraction = (float)i / (float)(track->count - 1);
        track->nodes[i].point.x_m -= fraction * closure_dx;
        track->nodes[i].point.y_m -= fraction * closure_dy;
    }
    --track->count;

    if (!build_cyclic_speed_profile(
            track, lateral_acceleration_m_s2,
            max_acceleration_m_s2, max_braking_m_s2,
            max_speed_m_s, profile_iterations)) {
        return false;
    }
    track->closed = true;
    return true;
}

bool nav_track_speed_at(const nav_track_t *track, nav_point_t position,
                        size_t *cursor, size_t lookahead_nodes,
                        float *speed_m_s)
{
    if (track == NULL || cursor == NULL || speed_m_s == NULL
        || !track->closed || track->count < 3
        || !isfinite(position.x_m) || !isfinite(position.y_m)) {
        return false;
    }

    const size_t current = *cursor < track->count ? *cursor : 0;
    const size_t search_back = current < 2 ? current : 2;
    const size_t start =
        (current + track->count - search_back) % track->count;
    size_t best = start;
    float best_distance = INFINITY;
    const size_t search_count = lookahead_nodes < track->count
        ? lookahead_nodes : track->count - 1;
    const size_t candidate_count =
        search_count + search_back < track->count
            ? search_count + search_back : track->count - 1;
    for (size_t offset = 0;
         offset <= candidate_count; ++offset) {
        const size_t index = (start + offset) % track->count;
        const float distance = point_distance(
            track->nodes[index].point, position
        );
        if (distance < best_distance) {
            best_distance = distance;
            best = index;
        }
    }

    const size_t next = (best + 1) % track->count;
    const nav_point_t first = track->nodes[best].point;
    const nav_point_t second = track->nodes[next].point;
    const float dx = second.x_m - first.x_m;
    const float dy = second.y_m - first.y_m;
    const float segment_squared = dx * dx + dy * dy;
    if (segment_squared < 1.0e-8f) {
        return false;
    }

    const float projection = fminf(
        fmaxf(((position.x_m - first.x_m) * dx
               + (position.y_m - first.y_m) * dy) / segment_squared,
              0.0f),
        1.0f
    );
    *speed_m_s = track->nodes[best].speed_m_s
        + projection * (track->nodes[next].speed_m_s
                        - track->nodes[best].speed_m_s);
    *cursor = best;
    return isfinite(*speed_m_s);
}
