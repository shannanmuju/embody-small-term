#include "navigation.h"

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
