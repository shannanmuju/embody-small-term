#include "navigation.h"
#include "nav_config.h"

#include <math.h>

#define NAV_PI 3.14159265358979323846f

float Nav_NormalizeRadians(float angle_rad)
{
    while (angle_rad > NAV_PI) {
        angle_rad -= 2.0f * NAV_PI;
    }
    while (angle_rad < -NAV_PI) {
        angle_rad += 2.0f * NAV_PI;
    }
    return angle_rad;
}

float Nav_DegreesToRadians(float angle_deg)
{
    return angle_deg * (NAV_PI / 180.0f);
}

uint32_t Nav_GenerateLine(float start_x_m, float start_y_m,
                          float target_x_m, float target_y_m,
                          float spacing_m, NavWaypoint *out,
                          uint32_t capacity)
{
    if ((out == 0) || (capacity == 0U) || !isfinite(start_x_m) ||
        !isfinite(start_y_m) || !isfinite(target_x_m) ||
        !isfinite(target_y_m) || !isfinite(spacing_m) ||
        (spacing_m <= 0.0f)) {
        return 0U;
    }

    const float dx = target_x_m - start_x_m;
    const float dy = target_y_m - start_y_m;
    const float length = sqrtf(dx * dx + dy * dy);
    uint32_t count = (uint32_t)ceilf(length / spacing_m);
    if (count == 0U) {
        count = 1U;
    }
    if (count > capacity) {
        return 0U;
    }

    for (uint32_t i = 0U; i < count; ++i) {
        const float fraction = (float)(i + 1U) / (float)count;
        out[i].x_m = start_x_m + dx * fraction;
        out[i].y_m = start_y_m + dy * fraction;
        out[i].terminal = (i + 1U == count) ? 1U : 0U;
    }
    return count;
}

uint32_t Nav_GeneratePolyline(float start_x_m, float start_y_m,
                              const NavRoutePoint *vertices,
                              uint32_t vertex_count, float spacing_m,
                              NavWaypoint *out, uint32_t capacity)
{
    if ((vertices == 0) || (vertex_count == 0U) || (out == 0) ||
        (capacity == 0U) || !isfinite(start_x_m) || !isfinite(start_y_m) ||
        !isfinite(spacing_m) || (spacing_m <= 0.0f)) {
        return 0U;
    }

    uint32_t total = 0U;
    float segment_start_x = start_x_m;
    float segment_start_y = start_y_m;
    for (uint32_t i = 0U; i < vertex_count; ++i) {
        const uint32_t segment_count = Nav_GenerateLine(
            segment_start_x, segment_start_y, vertices[i].x_m,
            vertices[i].y_m, spacing_m, out + total, capacity - total);
        if (segment_count == 0U) {
            return 0U;
        }
        if (total > 0U) {
            out[total - 1U].terminal = 0U;
        }
        total += segment_count;
        segment_start_x = vertices[i].x_m;
        segment_start_y = vertices[i].y_m;
    }
    out[total - 1U].terminal = 1U;
    return total;
}

uint32_t Nav_GenerateDay4Route(float start_x_m, float start_y_m,
                               float target_x_m, float target_y_m,
                               NavWaypoint *out, uint32_t capacity)
{
    static const float tolerance_m = 0.002f;
    NavRoutePoint route[2];
    uint32_t route_count;

    if ((out == 0) || (capacity == 0U) || !isfinite(start_x_m) ||
        !isfinite(start_y_m) || !isfinite(target_x_m) ||
        !isfinite(target_y_m)) {
        return 0U;
    }

    if (fabsf(target_x_m) <= tolerance_m &&
        fabsf(target_y_m - 1.40f) <= tolerance_m) {
        route[0] = (NavRoutePoint){ 0.0f, 1.40f };
        route_count = 1U;
    } else if (fabsf(target_x_m + 0.70f) <= tolerance_m &&
               fabsf(target_y_m - 0.70f) <= tolerance_m) {
        route[0] = (NavRoutePoint){ 0.0f, 0.70f };
        route[1] = (NavRoutePoint){ -0.70f, 0.70f };
        route_count = 2U;
    } else if (fabsf(target_x_m - 0.70f) <= tolerance_m &&
               fabsf(target_y_m + 0.70f) <= tolerance_m) {
        route[0] = (NavRoutePoint){ 0.0f, -0.70f };
        route[1] = (NavRoutePoint){ 0.70f, -0.70f };
        route_count = 2U;
    } else {
        route[0] = (NavRoutePoint){ target_x_m, target_y_m };
        route_count = 1U;
    }

    if (route_count > capacity) {
        return 0U;
    }

    for (uint32_t i = 0U; i < route_count; ++i) {
        out[i].x_m = route[i].x_m;
        out[i].y_m = route[i].y_m;
        out[i].terminal = (i + 1U == route_count) ? 1U : 0U;
    }
    return route_count;
}

uint8_t Nav_UpdateOdometry(NavPose *pose, int32_t left_delta_edges,
                           int32_t right_delta_edges, float dt_s,
                           const NavGeometry *geometry,
                           uint8_t gyro_valid, float gyro_heading_rad)
{
    if ((pose == 0) || (geometry == 0) || !isfinite(dt_s) ||
        (dt_s <= 0.0f) || !isfinite(geometry->wheel_diameter_m) ||
        !isfinite(geometry->wheel_track_m) ||
        !isfinite(geometry->encoder_edges_per_wheel_rev) ||
        (geometry->wheel_diameter_m <= 0.0f) ||
        (geometry->wheel_track_m <= 0.0f) ||
        (geometry->encoder_edges_per_wheel_rev <= 0.0f)) {
        return 0U;
    }

    const float meters_per_edge = NAV_PI * geometry->wheel_diameter_m /
                                  geometry->encoder_edges_per_wheel_rev;
    const float left_m = (float)left_delta_edges * meters_per_edge;
    const float right_m = (float)right_delta_edges * meters_per_edge;
    const float distance_m = 0.5f * (left_m + right_m);
    const float wheel_heading_delta =
        (right_m - left_m) / geometry->wheel_track_m;
    const float midpoint_heading = pose->heading_rad + 0.5f * wheel_heading_delta;

    pose->x_m += distance_m * cosf(midpoint_heading);
    pose->y_m += distance_m * sinf(midpoint_heading);
    pose->heading_rad = gyro_valid
        ? Nav_NormalizeRadians(gyro_heading_rad)
        : Nav_NormalizeRadians(pose->heading_rad + wheel_heading_delta);
    return 1U;
}

float Nav_PidStep(NavPid *pid, float error, float dt_s)
{
    if ((pid == 0) || !isfinite(error) || !isfinite(dt_s) || (dt_s <= 0.0f)) {
        return 0.0f;
    }

    pid->integral += error * dt_s;
    if (pid->integral > pid->integral_limit) {
        pid->integral = pid->integral_limit;
    } else if (pid->integral < -pid->integral_limit) {
        pid->integral = -pid->integral_limit;
    }

    const float derivative = pid->initialized
        ? (error - pid->previous_error) / dt_s
        : 0.0f;
    const float output = pid->kp * error + pid->ki * pid->integral +
                         pid->kd * derivative;
    pid->previous_error = error;
    pid->initialized = 1U;

    if (output > pid->output_limit) {
        return pid->output_limit;
    }
    if (output < -pid->output_limit) {
        return -pid->output_limit;
    }
    return output;
}

void Nav_BeginLine(NavLineTracker *line, NavRoutePoint start,
                   const NavWaypoint *goal, float current_heading_rad)
{
    const float dx = goal->x_m - start.x_m;
    const float dy = goal->y_m - start.y_m;
    const float length = sqrtf(dx * dx + dy * dy);
    *line = (NavLineTracker){ .start = start, .length_m = length, .align_tolerance_rad = 0.18f };
    if (length > 0.0f) {
        line->direction = (NavRoutePoint){ dx / length, dy / length };
        line->heading_rad = atan2f(dy, dx);
        line->aligning = fabsf(Nav_NormalizeRadians(line->heading_rad -
                                                   current_heading_rad)) > 0.35f;
    }
}

NavLineStatus Nav_TrackLine(NavLineTracker *line, const NavPose *pose,
                            float tolerance_m, float max_linear_mps,
                            float *linear_mps, float *angular_rps)
{
    *linear_mps = *angular_rps = 0.0f;
    if (line->length_m == 0.0f) {
        return NAV_LINE_ARRIVED;
    }

    const float dx = pose->x_m - line->start.x_m;
    const float dy = pose->y_m - line->start.y_m;
    const float along = dx * line->direction.x_m + dy * line->direction.y_m;
    const float lateral = dy * line->direction.x_m - dx * line->direction.y_m;
    const float remaining = line->length_m - along;
    if (remaining * remaining + lateral * lateral <= tolerance_m * tolerance_m) {
        return NAV_LINE_ARRIVED;
    }
    /* Stop at a missed endpoint rather than pursuing it from the other side. */
    if (remaining <= 0.0f) {
        return NAV_LINE_OFF_COURSE;
    }

    const float line_error = Nav_NormalizeRadians(line->heading_rad - pose->heading_rad);
    if (line->aligning) {
        if (fabsf(line_error) > line->align_tolerance_rad) {
            *angular_rps = copysignf(fminf(0.85f, fmaxf(0.20f, 2.0f * fabsf(line_error))),
                                    line_error);
            return NAV_LINE_DRIVING;
        }
        line->aligning = 0U;
    }
    if (fabsf(line_error) > 0.85f) {
        return NAV_LINE_OFF_COURSE;
    }

    /* A fixed lookahead keeps heading feedback bounded at the endpoint. */
    const float correction = atan2f(-lateral, 0.25f);
    const float desired_heading = line->heading_rad + fminf(0.30f, fmaxf(-0.30f, correction));
    const float heading_error = Nav_NormalizeRadians(desired_heading - pose->heading_rad);
    const float steer = copysignf(fmaxf(0.0f, fabsf(heading_error) - 0.02f), heading_error);
    *angular_rps = fminf(0.50f, fmaxf(-0.50f, 1.8f * steer));
    *linear_mps = fminf(max_linear_mps, fmaxf(0.045f, remaining));
    return NAV_LINE_DRIVING;
}

uint8_t Nav_CanReplanMissedWaypoint(const NavLineTracker *line, const NavPose *pose,
                                    const NavWaypoint *waypoint)
{
    const float dx = pose->x_m - waypoint->x_m;
    const float dy = pose->y_m - waypoint->y_m;
    const float overshoot = dx * line->direction.x_m + dy * line->direction.y_m;
    return !waypoint->terminal && overshoot >= 0.0f && dx * dx + dy * dy <= 0.07f * 0.07f &&
           fabsf(Nav_NormalizeRadians(pose->heading_rad - line->heading_rad)) <= 0.35f;
}

uint8_t Nav_TrackWaypoint(const NavPose *pose, const NavWaypoint *waypoint,
                          NavPid *heading_pid, NavPid *distance_pid,
                          float dt_s, float position_tolerance_m,
                          float max_linear_mps, float *linear_mps,
                          float *angular_rps)
{
    if ((pose == 0) || (waypoint == 0) || (heading_pid == 0) ||
        (distance_pid == 0) || (linear_mps == 0) || (angular_rps == 0) ||
        !isfinite(dt_s) || (dt_s <= 0.0f)) {
        return 0U;
    }

    const float dx = waypoint->x_m - pose->x_m;
    const float dy = waypoint->y_m - pose->y_m;
    const float distance = sqrtf(dx * dx + dy * dy);
    if (distance <= position_tolerance_m) {
        *linear_mps = 0.0f;
        *angular_rps = 0.0f;
        heading_pid->integral = 0.0f;
        heading_pid->initialized = 0U;
        distance_pid->integral = 0.0f;
        distance_pid->initialized = 0U;
        return 1U;
    }

    const float desired_heading = atan2f(dy, dx);
    const float heading_error = Nav_NormalizeRadians(desired_heading - pose->heading_rad);
    *angular_rps = Nav_PidStep(heading_pid, heading_error, dt_s);
    *linear_mps = Nav_PidStep(distance_pid, distance, dt_s);
    if (fabsf(heading_error) > (0.5f * NAV_PI)) {
        *linear_mps = 0.0f;
    }
    if (*linear_mps > max_linear_mps) {
        *linear_mps = max_linear_mps;
    }
    return 0U;
}


uint16_t Nav_DriveSpeedLimit(uint16_t setting_mm_s, uint16_t cap_mm_s, uint8_t known_return)
{
    const uint16_t cap = cap_mm_s < NAV_DRIVE_MAX_MM_S ? cap_mm_s : NAV_DRIVE_MAX_MM_S;
    const unsigned requested = known_return ? setting_mm_s * 115U / 100U : setting_mm_s;
    return requested < cap ? (uint16_t)requested : cap;
}

NavLineStatus Nav_PathLookahead(const NavPose *pose, NavRoutePoint start, const NavWaypoint *path,
                                uint32_t count, uint32_t *index, NavRoutePoint *lookahead,
                                float *terminal_remaining_m)
{
    *terminal_remaining_m = INFINITY;
    while (*index < count) {
        const uint32_t i = *index;
        const NavWaypoint next = path[i];
        const NavRoutePoint from = i == 0U ? start :
            (NavRoutePoint){ path[i - 1U].x_m, path[i - 1U].y_m };
        const float dx = next.x_m - from.x_m, dy = next.y_m - from.y_m;
        const float length = hypotf(dx, dy);
        const float ex = next.x_m - pose->x_m, ey = next.y_m - pose->y_m;
        const float distance = hypotf(ex, ey);
        const uint8_t last = i + 1U == count || next.terminal;
        if (last) {
            if (next.terminal) *terminal_remaining_m = distance;
            if (distance <= (next.terminal ? NAV_MAZE_TERMINAL_TOLERANCE_M : 0.10f)) {
                ++*index;
                return NAV_LINE_ARRIVED;
            }
        } else if (distance <= 0.20f || ex * dx + ey * dy <= 0.0f) {
            ++*index;
            continue;
        }

        float left = NAV_DWA_LOOKAHEAD_M;
        float x = from.x_m, y = from.y_m;
        if (length > 0.0001f) {
            const float projection = ((pose->x_m - x) * dx + (pose->y_m - y) * dy) / (length * length);
            const float t = fminf(1.0f, fmaxf(0.0f, projection));
            x += t * dx;
            y += t * dy;
        }
        for (uint32_t j = i; j < count; ++j) {
            const float vx = path[j].x_m - x, vy = path[j].y_m - y;
            const float span = hypotf(vx, vy);
            if (span >= left) {
                *lookahead = (NavRoutePoint){ x + left * vx / span, y + left * vy / span };
                return NAV_LINE_DRIVING;
            }
            left -= span;
            x = path[j].x_m;
            y = path[j].y_m;
        }
        *lookahead = (NavRoutePoint){ x, y };
        return NAV_LINE_DRIVING;
    }
    return NAV_LINE_ARRIVED;
}

#define DWA_ANGLE_MAX 2.2f
#define DWA_LINEAR_WINDOW_MPS 0.18f
#define DWA_START_CANDIDATE_MPS 0.18f
#define DWA_ANGULAR_WINDOW_RPS 1.20f
#define DWA_STEP_S 0.085f
#define DWA_STEPS 6U
#define DWA_MIN_CLEARANCE_CM 15U
#define DWA_ARENA_LIMIT_M 3.5f

static uint8_t local_clearance(const NavDwaGrid *grid, float x, float y)
{
    const float col = (x - grid->origin_x_m) * (1.0f / NAV_DWA_CELL_M);
    const float row = (y - grid->origin_y_m) * (1.0f / NAV_DWA_CELL_M);
    if (col < 0.0f || row < 0.0f || col >= NAV_DWA_GRID_SIDE || row >= NAV_DWA_GRID_SIDE) return 0U;
    return grid->wall_cm[(unsigned)row * NAV_DWA_GRID_SIDE + (unsigned)col];
}

static uint8_t live_clearance(const NavDwaGrid *grid, float x, float y)
{
    const float col = (x - grid->origin_x_m) * (1.0f / NAV_DWA_CELL_M) - 0.5f;
    const float row = (y - grid->origin_y_m) * (1.0f / NAV_DWA_CELL_M) - 0.5f;
    if (col < 0.0f || row < 0.0f || col >= NAV_DWA_GRID_SIDE - 1U ||
        row >= NAV_DWA_GRID_SIDE - 1U) return 0U;
    const unsigned ix = (unsigned)col, iy = (unsigned)row;
    const float u = col - ix, v = row - iy;
    const uint8_t *sample = &grid->wall_cm[iy * NAV_DWA_GRID_SIDE + ix];
    const float a = sample[0] + u * ((float)sample[1] - sample[0]);
    const float b = sample[NAV_DWA_GRID_SIDE] +
        u * ((float)sample[NAV_DWA_GRID_SIDE + 1U] - sample[NAV_DWA_GRID_SIDE]);
    return (uint8_t)(a + v * (b - a));
}

static uint8_t exceeds_clearance(uint8_t cm, uint8_t start, uint8_t min_clearance_cm)
{
    /* When already inside the contour, permit moving out without moving closer. */
    return cm <= min_clearance_cm && (start > min_clearance_cm || cm < start);
}

uint8_t Nav_ComputeDwa(const NavDwaInput *in, NavDwaState *state)
{
    const float ax = in->lookahead.x_m - in->pose.x_m, ay = in->lookahead.y_m - in->pose.y_m;
    const float heading_error = Nav_NormalizeRadians(atan2f(ay, ax) - in->pose.heading_rad);
    const float error_size = fabsf(heading_error);
    state->v_mps = state->w_rps = 0.0f;
    const uint8_t turn_safe = in->nearest_m >= NAV_DWA_TURN_STOP_M;
    /* Do not interrupt an active recovery spin with turning; otherwise recovery and turning ping-pong. */
    if (!state->recovery_turn && ((state->turning && error_size > 0.45f) || error_size > 1.25f)) {
        if (!state->turning || error_size < 2.75f) state->turning = heading_error > 0.0f ? 1U : 2U;
        state->recovery_turn = 0;
        if (turn_safe) {
            state->w_rps = (state->turning == 1U ? 1.0f : -1.0f) *
                fminf(DWA_ANGLE_MAX, 2.4f * error_size);
        }
        return !turn_safe;
    }
    state->turning = 0U;

    const uint8_t min_clearance_cm = in->min_clearance_cm ? in->min_clearance_cm : DWA_MIN_CLEARANCE_CM;
    const float course_c = cosf(in->pose.heading_rad), course_s = sinf(in->pose.heading_rad);
    const float odom_c = cosf(in->odometry.heading_rad), odom_s = sinf(in->odometry.heading_rad);
    const float aim_dist = hypotf(ax, ay);
    const uint8_t map_start = local_clearance(in->map, in->pose.x_m, in->pose.y_m);
    const uint8_t live_start = live_clearance(in->live, in->odometry.x_m, in->odometry.y_m);
    const float ahead = fmaxf(0.0f, in->front_m - NAV_DWA_FORWARD_STOP_M);
    const float reaction = 0.16f, brake = 1.20f;
    const float brake_limit = brake * (sqrtf(reaction * reaction + 2.0f * ahead / brake) - reaction);
    const float approach_limit = fmaxf(0.045f, 1.8f * in->terminal_remaining_m);
    const float max_v = fminf(fminf(in->max_linear_mps, brake_limit), approach_limit);
    /* Include a startup command that can overcome wheel stiction and cross a cell
       during prediction. The braking and arrival limits still cap every sample. */
    const float high_v = fminf(max_v, fmaxf(in->v_mps + DWA_LINEAR_WINDOW_MPS, DWA_START_CANDIDATE_MPS));
    const float low_v = fminf(high_v, fmaxf(0.0f, in->v_mps - DWA_LINEAR_WINDOW_MPS));
    const float base_w = fmaxf(-DWA_ANGLE_MAX, fminf(DWA_ANGLE_MAX, in->w_rps));
    const float low_w = fmaxf(-DWA_ANGLE_MAX, base_w - DWA_ANGULAR_WINDOW_RPS);
    const float high_w = fminf(DWA_ANGLE_MAX, base_w + DWA_ANGULAR_WINDOW_RPS);
    const float min_v = (state->recovery_turn && error_size > 0.45f) ? 0.08f : 0.015f;
    float best = -INFINITY;

    if (high_v >= min_v && (!state->recovery_turn || error_size <= 2.20f) &&
        map_start && live_start && in->nearest_m >= NAV_DWA_TURN_STOP_M) {
        for (unsigned bearing = 0U; bearing < 9U; ++bearing) {
            const float w = low_w + (high_w - low_w) * bearing * 0.125f;
            const float angle = w * DWA_STEP_S;
            const float step_c = cosf(angle), step_s = sinf(angle);
            const float half_c = cosf(0.5f * angle), half_s = sinf(0.5f * angle);
            /* Project once for this angular rate and scale displacements by v. */
            float arc_x[DWA_STEPS], arc_y[DWA_STEPS];
            float x = 0.0f, y = 0.0f, c = half_c, s = half_s;
            const float step_distance = fabsf(angle) < 0.001f ? DWA_STEP_S : 2.0f * half_s / w;
            for (unsigned k = 0U; k < DWA_STEPS; ++k) {
                x += step_distance * c;
                y += step_distance * s;
                arc_x[k] = x;
                arc_y[k] = y;
                const float next_c = c * step_c - s * step_s;
                s = s * step_c + c * step_s;
                c = next_c;
            }
            const float end_c = c * half_c + s * half_s;
            const float end_s = s * half_c - c * half_s;
            const float facing_x = course_c * end_c - course_s * end_s;
            const float facing_y = course_s * end_c + course_c * end_s;
            for (unsigned speed = 0U; speed < 5U; ++speed) {
                const float v = low_v + (high_v - low_v) * speed * 0.25f;
                if (v < min_v) continue;
                uint8_t min_cm = 35U, map_cm = 0U, live_cm = 0U;
                float gx = 0.0f, gy = 0.0f;
                unsigned k;
                for (k = 0U; k < DWA_STEPS; ++k) {
                    const float bx = v * arc_x[k], by = v * arc_y[k];
                    gx = course_c * bx - course_s * by;
                    gy = course_s * bx + course_c * by;
                    const float mx = in->pose.x_m + gx, my = in->pose.y_m + gy;
                    if ((mx < 0.0f && mx < in->pose.x_m) ||
                        (my < 0.0f && my < in->pose.y_m) ||
                        (mx > DWA_ARENA_LIMIT_M && mx > in->pose.x_m) ||
                        (my > DWA_ARENA_LIMIT_M && my > in->pose.y_m)) break;
                    map_cm = local_clearance(in->map, mx, my);
                    if (!map_cm || exceeds_clearance(map_cm, map_start, min_clearance_cm)) break;
                    live_cm = live_clearance(in->live, in->odometry.x_m + odom_c * bx - odom_s * by,
                                              in->odometry.y_m + odom_s * bx + odom_c * by);
                    if (!live_cm || exceeds_clearance(live_cm, live_start, min_clearance_cm)) break;
                    const uint8_t cm = map_cm < live_cm ? map_cm : live_cm;
                    if (cm < min_cm) min_cm = cm;
                }
                if (k != DWA_STEPS ||
                    (map_start <= min_clearance_cm && map_cm <= map_start) ||
                    (live_start <= min_clearance_cm && live_cm <= live_start)) continue;
                const float end_dx = ax - gx, end_dy = ay - gy;
                const float remaining = sqrtf(end_dx * end_dx + end_dy * end_dy);
                const float alignment = (end_dx * facing_x + end_dy * facing_y) / fmaxf(0.01f, remaining);
                const float score = 3.0f * (aim_dist - remaining) + 0.45f * alignment +
                    0.022f * min_cm + 0.85f * v - 0.02f * fabsf(w - base_w);
                if (score > best) {
                    best = score;
                    state->v_mps = v;
                    state->w_rps = w;
                }
            }
        }
    }
    if (isfinite(best)) {
        if (error_size <= 1.25f) state->recovery_turn = 0;
        return 0U;
    }

    if (state->recovery_turn == 0) state->recovery_turn = in->left_m >= in->right_m ? 1 : -1;
    if (turn_safe) state->w_rps = 1.05f * state->recovery_turn;
    return 1U;
}
