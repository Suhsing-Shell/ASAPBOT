#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "navigation_math.h"
#include "robot_config.h"

typedef struct {
    nav_point_t point;
    float speed_m_s;
} nav_track_node_t;

typedef struct {
    nav_track_node_t nodes[NAV_TRACK_MAP_CAPACITY];
    size_t count;
    float length_m;
    bool closed;
    bool full;
} nav_track_t;

void nav_track_reset(nav_track_t *track);
bool nav_track_append(nav_track_t *track, nav_point_t point,
                      float minimum_spacing_m);
bool nav_track_finalize(nav_track_t *track, nav_point_t endpoint,
                        float closure_tolerance_m,
                        float lateral_acceleration_m_s2,
                        float max_acceleration_m_s2,
                        float max_braking_m_s2, float max_speed_m_s,
                        size_t profile_iterations);
bool nav_track_speed_at(const nav_track_t *track, nav_point_t position,
                        size_t *cursor, size_t lookahead_nodes,
                        float *speed_m_s);
