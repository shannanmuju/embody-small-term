#include "navigation.h"
#include "nav_config.h"

#include <assert.h>
#include <math.h>
#include <string.h>


static void point_field(NavDwaGrid *field, float x, float y, float obstacle_x, float obstacle_y)
{
    field->origin_x_m = x - 0.825f;
    field->origin_y_m = y - 0.825f;
    for (unsigned row = 0U; row < NAV_DWA_GRID_SIDE; ++row) {
        for (unsigned col = 0U; col < NAV_DWA_GRID_SIDE; ++col) {
            const float dx = field->origin_x_m + (col + 0.5f) * NAV_DWA_CELL_M - obstacle_x;
            const float dy = field->origin_y_m + (row + 0.5f) * NAV_DWA_CELL_M - obstacle_y;
            field->wall_cm[row * NAV_DWA_GRID_SIDE + col] = (uint8_t)fminf(255.0f, 100.0f * hypotf(dx, dy));
        }
    }
}

static void test_maze_lookahead(void)
{
    const NavRoutePoint start = {0.5f, 0.5f};
    const NavWaypoint path[] = {{1.0f, 0.5f, 0U}, {1.0f, 1.0f, 0U}, {1.5f, 1.0f, 1U}};
    NavPose pose = {0.82f, 0.51f, 0.0f};
    uint32_t index = 0U;
    NavRoutePoint aim;
    float remaining;
    assert(Nav_PathLookahead(&pose, start, path, 3U, &index, &aim, &remaining) == NAV_LINE_DRIVING);
    assert(index == 1U && aim.y_m > 0.85f && aim.x_m == 1.0f);
    pose = (NavPose){1.17f, 1.03f, 0.0f};
    assert(Nav_PathLookahead(&pose, start, path, 3U, &index, &aim, &remaining) == NAV_LINE_DRIVING);
    assert(index == 2U && remaining > 0.30f);
    pose = (NavPose){1.482f, 1.008f, 0.0f};
    assert(Nav_PathLookahead(&pose, start, path, 3U, &index, &aim, &remaining) == NAV_LINE_ARRIVED);
}

static void test_frontier_keeps_cruising(void)
{
    const NavRoutePoint start = {0.50f, 0.50f};
    NavWaypoint goal = {1.00f, 0.50f, 0U};
    NavPose pose = {0.85f, 0.50f, 0.0f};
    uint32_t index = 0U;
    NavRoutePoint aim;
    float remaining;
    assert(Nav_PathLookahead(&pose, start, &goal, 1U, &index, &aim, &remaining) == NAV_LINE_DRIVING);
    assert(isinf(remaining) && aim.x_m == goal.x_m);
    pose.x_m = 0.91f;
    assert(Nav_PathLookahead(&pose, start, &goal, 1U, &index, &aim, &remaining) == NAV_LINE_ARRIVED);
    assert(isinf(remaining));
    goal.terminal = 1U;
    index = 0U;
    assert(Nav_PathLookahead(&pose, start, &goal, 1U, &index, &aim, &remaining) == NAV_LINE_DRIVING);
    assert(fabsf(remaining - 0.09f) < 0.001f);
}

static void test_drive_speed_cap(void)
{
    assert(Nav_DriveSpeedLimit(NAV_DRIVE_DEFAULT_MM_S, 1000U, 0U) == 320U);
    assert(Nav_DriveSpeedLimit(320U, 1000U, 1U) == 368U);
    assert(Nav_DriveSpeedLimit(320U, 340U, 1U) == 340U);
    assert(Nav_DriveSpeedLimit(320U, 285U, 1U) == 285U);
    assert(Nav_DriveSpeedLimit(1000U, 2000U, 1U) == 1000U);
}

static void test_dwa_live_obstacle_and_turn(void)
{
    NavDwaGrid map = { .origin_x_m = 0.175f, .origin_y_m = 0.175f };
    memset(map.wall_cm, 255, sizeof(map.wall_cm));
    NavDwaGrid live;
    NavDwaInput input = {
        .pose = {1.0f, 1.0f, 0.0f}, .odometry = {1.0f, 1.0f, 0.0f}, .lookahead = {1.70f, 1.0f},
        .terminal_remaining_m = INFINITY, .max_linear_mps = 0.24f, .v_mps = 0.19f,
        .front_m = 0.60f, .nearest_m = 0.28f, .left_m = 0.6f, .right_m = 0.3f,
        .map = &map, .live = &live
    };
    NavDwaState control = {0};
    point_field(&live, 1.0f, 1.0f, 1.23f, 1.11f);
    assert(!Nav_ComputeDwa(&input, &control));
    assert(control.v_mps >= 0.09f && control.w_rps < 0.0f);
    assert(fabsf(control.w_rps) <= 1.201f);
    memset(live.wall_cm, 9, sizeof(live.wall_cm));
    input.front_m = 0.145f;
    assert(Nav_ComputeDwa(&input, &control));
    assert(control.v_mps == 0.0f && control.w_rps > 0.0f);
    input.left_m = 0.1f;
    input.right_m = 0.8f;
    assert(Nav_ComputeDwa(&input, &control) && control.w_rps > 0.0f);

    control = (NavDwaState){0};
    input.lookahead = (NavRoutePoint){0.50f, 1.0f};
    assert(!Nav_ComputeDwa(&input, &control));
    assert(control.v_mps == 0.0f && fabsf(control.w_rps) > 2.0f);
    input.pose.heading_rad = 2.50f;
    assert(!Nav_ComputeDwa(&input, &control) && control.turning && control.v_mps == 0.0f);
    input.pose.heading_rad = 2.90f;
    input.odometry.heading_rad = 2.90f;
    input.front_m = 1.0f;
    memset(live.wall_cm, 255, sizeof(live.wall_cm));
    assert(!Nav_ComputeDwa(&input, &control) && !control.turning && control.v_mps > 0.0f);
    input.nearest_m = 0.10f;
    assert(Nav_ComputeDwa(&input, &control) && control.w_rps == 0.0f && control.v_mps == 0.0f);
}



static void test_dwa_starts_at_inflated_edge(void)
{
    NavDwaGrid map = { .origin_x_m = 0.175f, .origin_y_m = 0.175f };
    NavDwaGrid live = map;
    const unsigned wall_col = 13U, start_col = 16U;
    for (unsigned row = 0U; row < NAV_DWA_GRID_SIDE; ++row) {
        for (unsigned col = wall_col; col < NAV_DWA_GRID_SIDE; ++col) {
            map.wall_cm[row * NAV_DWA_GRID_SIDE + col] = (uint8_t)((col - wall_col) * 5U);
        }
    }
    assert(map.wall_cm[16U * NAV_DWA_GRID_SIDE + start_col] == 15U);
    memset(live.wall_cm, UINT8_MAX, sizeof(live.wall_cm));
    const NavDwaInput input = {
        .pose = {1.0f, 1.0f, 0.0f}, .odometry = {1.0f, 1.0f, 0.0f},
        .lookahead = {1.30f, 1.0f}, .terminal_remaining_m = INFINITY,
        .max_linear_mps = 0.22f, .v_mps = 0.0f, .w_rps = 0.0f,
        .front_m = 0.80f, .nearest_m = 0.15f, .left_m = 0.65f, .right_m = 0.65f,
        .map = &map, .live = &live
    };
    NavDwaState control = {0};
    assert(!Nav_ComputeDwa(&input, &control));
    assert(control.v_mps >= 0.10f && fabsf(control.w_rps) < 0.1f);
    assert(!control.turning && control.recovery_turn == 0);
}

static void test_dwa_starts_with_arc_toward_bend(void)
{
    NavDwaGrid wall = { .origin_x_m = 0.175f, .origin_y_m = 0.175f };
    const unsigned wall_col = 22U;
    for (unsigned row = 0U; row < NAV_DWA_GRID_SIDE; ++row) {
        for (unsigned col = 0U; col < NAV_DWA_GRID_SIDE; ++col) {
            const unsigned gap = col < wall_col ? wall_col - col : col - wall_col;
            wall.wall_cm[row * NAV_DWA_GRID_SIDE + col] = (uint8_t)(gap * 5U);
        }
    }
    NavDwaInput input = {
        .pose = {1.0f, 1.0f, 0.0f}, .odometry = {1.0f, 1.0f, 0.0f},
        .lookahead = {1.22f, 1.22f}, .terminal_remaining_m = INFINITY,
        .max_linear_mps = 0.22f, .v_mps = 0.0f, .w_rps = 0.0f,
        .front_m = 0.30f, .nearest_m = 0.30f, .left_m = 0.65f, .right_m = 0.65f,
        .map = &wall, .live = &wall
    };
    NavDwaState control = {0};
    assert(!Nav_ComputeDwa(&input, &control));
    assert(control.v_mps >= 0.10f && control.w_rps >= 0.30f && control.w_rps <= 1.201f);
    assert(!control.turning && control.recovery_turn == 0);

    input.lookahead = (NavRoutePoint){1.14f, 1.30f};
    control = (NavDwaState){0};
    assert(!Nav_ComputeDwa(&input, &control));
    assert(control.v_mps > 0.0f && control.w_rps > 0.30f && !control.turning);
}

static void test_dwa_drives_around_unmapped_obstacle(void)
{
    NavDwaGrid map = { .origin_x_m = 0.60f, .origin_y_m = 0.25f };
    memset(map.wall_cm, UINT8_MAX, sizeof(map.wall_cm));
    NavDwaGrid live;
    const float obstacle_x = 1.39f, obstacle_y = 1.10f;
    const float goal_x = 1.95f, goal_y = 1.0f;
    point_field(&live, 1.4f, 1.0f, obstacle_x, obstacle_y);
    NavDwaInput in = {
        .pose = {1.0f, 1.0f, 0.0f}, .max_linear_mps = NAV_DRIVE_DEFAULT_MM_S / 1000.0f,
        .left_m = 0.40f, .right_m = 0.70f, .map = &map, .live = &live
    };
    NavDwaState command = {0};
    uint8_t reached = 0U, steered = 0U;
    const float dt = NAV_DWA_UPDATE_MS / 1000.0f;
    for (unsigned step = 0U; step * NAV_DWA_UPDATE_MS < 9600U; ++step) {
        in.odometry = in.pose;
        in.lookahead = (NavRoutePoint){fminf(goal_x, in.pose.x_m + 0.30f), goal_y};
        in.terminal_remaining_m = hypotf(in.pose.x_m - goal_x, in.pose.y_m - goal_y);
        const float dx = obstacle_x - in.pose.x_m, dy = obstacle_y - in.pose.y_m;
        in.nearest_m = hypotf(dx, dy);
        assert(in.nearest_m >= 0.15f);
        if (in.terminal_remaining_m <= NAV_POSITION_TOLERANCE_M) {
            reached = 1U;
            break;
        }
        const float azimuth = Nav_NormalizeRadians(atan2f(dy, dx) - in.pose.heading_rad);
        in.front_m = fabsf(azimuth) <= 0.26f ? in.nearest_m : 3.0f;
        (void)Nav_ComputeDwa(&in, &command);
        steered |= command.v_mps > 0.04f && command.w_rps < -0.02f;
        in.v_mps = command.v_mps;
        in.w_rps = command.w_rps;
        const float midpoint = in.pose.heading_rad + command.w_rps * (0.5f * dt);
        in.pose.x_m += dt * command.v_mps * cosf(midpoint);
        in.pose.y_m += dt * command.v_mps * sinf(midpoint);
        in.pose.heading_rad = Nav_NormalizeRadians(midpoint + command.w_rps * (0.5f * dt));
    }
    assert(reached && steered);
}

static void test_dwa_boundary_clearance_and_recovery_no_pingpong(void)
{
    /* Run #3 / Run #6: return to (0, 0) from (-0.004, 0.034) arrives within 50 mm tolerance. */
    const NavRoutePoint start = {0.35f, 0.15f};
    const NavWaypoint origin_goal = {0.0f, 0.0f, 1U};
    NavPose pose = {-0.004f, 0.034f, -1.94f};
    uint32_t index = 0U;
    NavRoutePoint aim;
    float remaining;
    assert(Nav_PathLookahead(&pose, start, &origin_goal, 1U, &index, &aim, &remaining) == NAV_LINE_ARRIVED);

    /* Slightly outside x < 0: DWA permits driving back into the arena, rejects driving further out. */
    NavDwaGrid open = { .origin_x_m = -0.825f, .origin_y_m = -0.775f };
    memset(open.wall_cm, 255, sizeof(open.wall_cm));
    NavDwaInput back_in = {
        .pose = {-0.004f, 0.05f, 0.0f}, .odometry = {-0.004f, 0.05f, 0.0f},
        .lookahead = {0.30f, 0.05f}, .terminal_remaining_m = INFINITY,
        .max_linear_mps = 0.25f, .v_mps = 0.0f, .w_rps = 0.0f,
        .front_m = 0.80f, .nearest_m = 0.20f, .left_m = 0.50f, .right_m = 0.50f,
        .min_clearance_cm = 14U, .map = &open, .live = &open
    };
    NavDwaState state = {0};
    assert(!Nav_ComputeDwa(&back_in, &state) && state.v_mps > 0.05f);

    /* Run #5: 15 cm clearance corridor succeeds when min_clearance_cm matches 150 mm inflation (14 cm). */
    NavDwaGrid narrow = { .origin_x_m = 0.175f, .origin_y_m = 0.175f };
    memset(narrow.wall_cm, 15U, sizeof(narrow.wall_cm));
    NavDwaInput tight = {
        .pose = {1.0f, 1.0f, 0.0f}, .odometry = {1.0f, 1.0f, 0.0f},
        .lookahead = {1.35f, 1.0f}, .terminal_remaining_m = INFINITY,
        .max_linear_mps = 0.30f, .v_mps = 0.15f, .w_rps = 0.0f,
        .front_m = 0.80f, .nearest_m = 0.15f, .left_m = 0.50f, .right_m = 0.50f,
        .min_clearance_cm = 14U, .map = &narrow, .live = &narrow
    };
    state = (NavDwaState){0};
    assert(!Nav_ComputeDwa(&tight, &state) && state.v_mps > 0.10f);

    /* Run #8: active recovery_turn must NOT be hijacked by turning when error exceeds 1.25 rad. */
    NavDwaInput trap = {
        .pose = {1.0f, 1.0f, 1.66f}, .odometry = {1.0f, 1.0f, 1.66f},
        .lookahead = {0.80f, 1.35f}, /* desired heading ~2.09 rad (error +0.43 rad) */
        .terminal_remaining_m = INFINITY, .max_linear_mps = 0.32f,
        .front_m = 0.115f, .nearest_m = 0.165f, .left_m = 0.20f, .right_m = 0.60f,
        .min_clearance_cm = 14U, .map = &open, .live = &open
    };
    open.origin_x_m = 0.175f;
    open.origin_y_m = 0.175f;
    state = (NavDwaState){0};
    assert(Nav_ComputeDwa(&trap, &state) && state.recovery_turn == -1 && state.w_rps < 0.0f);
    /* Rotating CW past 1.25 rad error while still blocked: keeps CW recovery (no CCW ping-pong). */
    trap.pose.heading_rad = trap.odometry.heading_rad = 0.70f; /* error ~1.39 rad > 1.25 rad */
    assert(Nav_ComputeDwa(&trap, &state) && state.recovery_turn == -1 && !state.turning && state.w_rps < 0.0f);
    /* Once front opens up at error ~1.39 rad (<= 2.20 rad), DWA drives out without clearing recovery_turn early. */
    trap.front_m = 0.30f;
    assert(!Nav_ComputeDwa(&trap, &state) && state.v_mps >= 0.08f && state.recovery_turn == -1 && !state.turning);
    /* Facing backwards (> 2.20 rad) during recovery_turn: never drives backwards, keeps spinning. */
    trap.pose.heading_rad = trap.odometry.heading_rad = -0.40f; /* error ~2.49 rad > 2.20 rad */
    assert(Nav_ComputeDwa(&trap, &state) && state.v_mps == 0.0f && state.w_rps < 0.0f && state.recovery_turn == -1);
}

int main(void)
{
    test_maze_lookahead();
    test_frontier_keeps_cruising();
    test_drive_speed_cap();
    test_dwa_live_obstacle_and_turn();
    test_dwa_starts_at_inflated_edge();
    test_dwa_starts_with_arc_toward_bend();
    test_dwa_drives_around_unmapped_obstacle();
    test_dwa_boundary_clearance_and_recovery_no_pingpong();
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

    NavWaypoint missed = { 0.750f, 0.750f, 0U };
    current = (NavPose){ 0.781f, 0.772f, 1.593f };
    Nav_BeginLine(&line, (NavRoutePoint){ 0.750f, 0.550f }, &missed, forward);
    assert(Nav_TrackLine(&line, &current, 0.030f, 0.30f, &linear, &angular) == NAV_LINE_OFF_COURSE);
    assert(Nav_CanReplanMissedWaypoint(&line, &current, &missed));
    missed.terminal = 1U;
    assert(!Nav_CanReplanMissedWaypoint(&line, &current, &missed));
    missed.terminal = 0U;
    current.x_m = 0.850f;
    assert(!Nav_CanReplanMissedWaypoint(&line, &current, &missed));
    current.x_m = 0.781f;
    current.heading_rad += 1.0f;
    assert(!Nav_CanReplanMissedWaypoint(&line, &current, &missed));
    return 0;
}
