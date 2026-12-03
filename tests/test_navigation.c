#include "navigation.h"
#include "nav_config.h"

#include <assert.h>
#include <math.h>

int main(void)
{
    NavGeometry configured_geometry = {
        NAV_WHEEL_DIAMETER_M,
        NAV_WHEEL_TRACK_M,
        NAV_ENCODER_EDGES_PER_WHEEL_REV
    };
    NavPose configured_pose = { 0.0f, 0.0f, 0.0f };
    assert(Nav_UpdateOdometry(&configured_pose,
                              (int32_t)NAV_ENCODER_EDGES_PER_WHEEL_REV,
                              (int32_t)NAV_ENCODER_EDGES_PER_WHEEL_REV,
                              1.0f, &configured_geometry, 0U, 0.0f) == 1U);
    assert(fabsf(configured_pose.x_m -
                 (3.14159265358979323846f * NAV_WHEEL_DIAMETER_M)) < 1.0e-5f);

    NavWaypoint path[NAV_MAX_WAYPOINTS];
    const uint32_t path_count = Nav_GenerateLine(0.0f, 0.0f, 1.0f, 0.5f,
                                                  0.25f, path,
                                                  NAV_MAX_WAYPOINTS);
    assert(path_count == 5U);
    assert(path[0].terminal == 0U);
    assert(path[path_count - 1U].terminal == 1U);
    assert(fabsf(path[path_count - 1U].x_m - 1.0f) < 1.0e-6f);
    assert(fabsf(path[path_count - 1U].y_m - 0.5f) < 1.0e-6f);
    assert(Nav_GenerateLine(0.0f, 0.0f, 1.0f, 0.0f, 0.01f,
                            path, 2U) == 0U);

    uint32_t count = Nav_GenerateDay4Route(0.0f, 0.0f, 0.0f, 1.4f,
                                            path, NAV_MAX_WAYPOINTS);
    assert(count == 1U);
    assert(path[count - 1U].x_m == 0.0f);
    assert(fabsf(path[count - 1U].y_m - 1.4f) < 1.0e-6f);
    assert(path[count - 1U].terminal == 1U);

    count = Nav_GenerateDay4Route(0.0f, 0.0f, -0.7f, 0.7f,
                                  path, NAV_MAX_WAYPOINTS);
    assert(count == 2U);
    assert(fabsf(path[0].x_m) < 1.0e-6f);
    assert(fabsf(path[0].y_m - 0.7f) < 1.0e-6f);
    assert(fabsf(path[count - 1U].x_m + 0.7f) < 1.0e-6f);
    assert(fabsf(path[count - 1U].y_m - 0.7f) < 1.0e-6f);
    assert(path[0].terminal == 0U);
    assert(path[count - 1U].terminal == 1U);

    count = Nav_GenerateDay4Route(0.0f, 0.0f, 0.7f, -0.7f,
                                  path, NAV_MAX_WAYPOINTS);
    assert(count == 2U);
    assert(fabsf(path[0].y_m + 0.7f) < 1.0e-6f);
    assert(fabsf(path[count - 1U].x_m - 0.7f) < 1.0e-6f);
    assert(fabsf(path[count - 1U].y_m + 0.7f) < 1.0e-6f);
    count = Nav_GenerateDay4Route(0.0f, 0.0f, 0.0f, 0.10f,
                                  path, NAV_MAX_WAYPOINTS);
    assert(count == 1U);
    assert(fabsf(path[0].x_m) < 1.0e-6f);
    assert(fabsf(path[0].y_m - 0.10f) < 1.0e-6f);
    assert(path[0].terminal == 1U);
    assert(Nav_GenerateDay4Route(0.0f, 0.0f, -0.7f, 0.7f,
                                 path, 1U) == 0U);

    NavGeometry geometry = { 0.065f, 0.145f, 330.0f };
    NavPose pose = { 0.0f, 0.0f, 0.0f };
    assert(Nav_UpdateOdometry(&pose, 330, 330, 0.1f, &geometry,
                              0U, 0.0f) == 1U);
    assert(fabsf(pose.x_m - (3.14159265358979323846f * 0.065f)) < 1.0e-5f);
    assert(fabsf(pose.y_m) < 1.0e-6f);

    pose = (NavPose){ 0.0f, 0.0f, 0.0f };
    assert(Nav_UpdateOdometry(&pose, 0, 330, 0.1f, &geometry,
                              0U, 0.0f) == 1U);
    assert(pose.x_m > 0.0f);
    assert(pose.y_m > 0.0f);
    assert(pose.heading_rad > 0.0f);

    pose = (NavPose){ 0.0f, 0.0f, 0.0f };
    assert(Nav_UpdateOdometry(&pose, 330, -330, 0.1f, &geometry,
                              1U, 0.4f) == 1U);
    assert(fabsf(pose.x_m) < 1.0e-6f);
    assert(fabsf(pose.y_m) < 1.0e-6f);
    assert(fabsf(pose.heading_rad - 0.4f) < 1.0e-6f);

    NavPid pid = { 2.0f, 1.0f, 0.0f, 0.2f, 0.5f, 0.0f, 0.0f, 0U };
    assert(fabsf(Nav_PidStep(&pid, 1.0f, 0.1f) - 0.5f) < 1.0e-6f);
    assert(fabsf(pid.integral - 0.1f) < 1.0e-6f);
    assert(fabsf(Nav_NormalizeRadians(4.0f) -
                 (4.0f - 2.0f * 3.14159265358979323846f)) < 1.0e-6f);
    assert(fabsf(Nav_DegreesToRadians(90.0f) -
                 (0.5f * 3.14159265358979323846f)) < 1.0e-6f);
    assert(fabsf(Nav_DegreesToRadians(-180.0f) +
                 3.14159265358979323846f) < 1.0e-6f);

    NavPid turn = { .kp = 2.0f, .output_limit = 1.5f };
    NavPid travel = { .kp = 1.0f, .output_limit = 0.15f };
    NavPose current = { 0.0f, 0.0f, 0.0f };
    NavWaypoint goal = { -1.0f, 0.0f, 1U };
    float linear, angular;
    assert(!Nav_TrackWaypoint(&current, &goal, &turn, &travel, 0.01f,
                              0.025f, 0.15f, &linear, &angular));
    assert(linear == 0.0f && fabsf(angular) > 0.0f);
    current.x_m = -0.985f;
    assert(Nav_TrackWaypoint(&current, &goal, &turn, &travel, 0.01f,
                             0.025f, 0.15f, &linear, &angular));
    assert(linear == 0.0f && angular == 0.0f);

    const float forward = NAV_START_HEADING_RAD;
    const NavRoutePoint origin = { 0.0f, 0.0f };
    const NavWaypoint straight_goal = { 0.0f, 0.8f, 1U };
    NavLineTracker line;
    Nav_BeginLine(&line, origin, &straight_goal, forward);
    current = (NavPose){ 0.0f, 0.0f, forward };
    assert(Nav_TrackLine(&line, &current, 0.025f, 0.11f, &linear, &angular) == NAV_LINE_DRIVING);
    assert(linear == 0.11f && angular == 0.0f);

    /* The old point controller requests an in-place turn on this final approach. */
    NavPid old_heading = { .kp = 3.0f, .output_limit = 1.5f };
    current = (NavPose){ -0.049f, 0.780f, forward };
    assert(!Nav_TrackWaypoint(&current, &straight_goal, &old_heading, &travel,
                              0.01f, 0.025f, 0.15f, &linear, &angular));
    assert(angular < -0.85f);
    assert(Nav_TrackLine(&line, &current, 0.025f, 0.11f, &linear, &angular) == NAV_LINE_DRIVING);
    assert(linear > 0.0f && linear < 0.11f && angular < 0.0f && angular >= -0.50f);

    current.y_m = 0.805f;
    assert(Nav_TrackLine(&line, &current, 0.025f, 0.11f, &linear, &angular) == NAV_LINE_OFF_COURSE);
    assert(linear == 0.0f && angular == 0.0f);
    current = (NavPose){ 0.005f, 0.815f, forward };
    assert(Nav_TrackLine(&line, &current, 0.025f, 0.11f, &linear, &angular) == NAV_LINE_ARRIVED);
    assert(linear == 0.0f && angular == 0.0f);

    Nav_BeginLine(&line, origin, &straight_goal, 0.0f);
    current = (NavPose){ 0.0f, 0.0f, 0.0f };
    assert(Nav_TrackLine(&line, &current, 0.025f, 0.11f, &linear, &angular) == NAV_LINE_DRIVING);
    assert(linear == 0.0f && angular > 0.0f);
    current.heading_rad = forward - 0.17f;
    assert(Nav_TrackLine(&line, &current, 0.025f, 0.11f, &linear, &angular) == NAV_LINE_DRIVING);
    assert(linear > 0.0f);
    current.heading_rad = Nav_NormalizeRadians(forward + 0.95f);
    assert(Nav_TrackLine(&line, &current, 0.025f, 0.11f, &linear, &angular) == NAV_LINE_OFF_COURSE);
    assert(linear == 0.0f && angular == 0.0f);
    return 0;
}
