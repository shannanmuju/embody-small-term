#include "maze.h"
#include "nav_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static MazeMap map;
static MazeMatcher matcher;

static float center(unsigned cell)
{
    return MAZE_GRID_ORIGIN_M + ((float)cell + 0.5f) * MAZE_CELL_M;
}


static MazeScan scan_box(const NavPose *pose, float left, float right, float low, float high)
{
    MazeScan scan = {0};
    for (unsigned bin = 0; bin < MAZE_SCAN_BINS; ++bin) {
        const float angle = pose->heading_rad - Nav_DegreesToRadians(2.0f * bin);
        const float dx = cosf(angle), dy = sinf(angle);
        const float rx = fabsf(dx) < 0.000001f ? INFINITY :
            ((dx > 0.0f ? right : left) - pose->x_m) / dx;
        const float ry = fabsf(dy) < 0.000001f ? INFINITY :
            ((dy > 0.0f ? high : low) - pose->y_m) / dy;
        const float range = fminf(rx, ry);
        if (range > 4.5f) continue;
        Maze_ScanPoint(&scan, (uint16_t)(bin * 128U), (uint16_t)lroundf(range * 4000.0f));
    }
    return scan;
}

static void test_scan_and_icp(void)
{
    const NavPose reference = {1.1f, 1.4f, 0.0f};
    const MazeScan scan = scan_box(&reference, center(5), center(61), center(5), center(67));
    const MazeClearance clearance = Maze_Clearance(&scan);
    assert(clearance.point_count == MAZE_SCAN_BINS);
    assert(fabsf(clearance.forward_m - 1.725f) < 0.01f);
    assert(clearance.left_count > 35U && clearance.right_count > 35U);
    Maze_Reset(&map, &matcher);
    NavPose estimate = {reference.x_m + 0.032f, reference.y_m - 0.025f, 0.040f};
    assert(!Maze_MatchScanToMap(&map, &matcher, &scan, &estimate));
    for (unsigned y = 5U; y <= 67U; ++y) {
        map.occupancy[y * MAZE_GRID_SIDE + 5U] = 12;
        map.occupancy[y * MAZE_GRID_SIDE + 61U] = 12;
    }
    for (unsigned x = 5U; x <= 61U; ++x) {
        map.occupancy[5U * MAZE_GRID_SIDE + x] = 12;
        map.occupancy[67U * MAZE_GRID_SIDE + x] = 12;
    }
    assert(Maze_MatchScanToMap(&map, &matcher, &scan, &estimate));
    assert(hypotf(estimate.x_m - reference.x_m, estimate.y_m - reference.y_m) < 0.008f);
    assert(fabsf(estimate.heading_rad - reference.heading_rad) < 0.008f);

    estimate = (NavPose){reference.x_m + 0.12f, reference.y_m, 0.0f};
    assert(!Maze_MatchScanToMap(&map, &matcher, &scan, &estimate));
    assert(estimate.x_m == reference.x_m + 0.12f);
    estimate = (NavPose){reference.x_m, reference.y_m, 0.115f};
    assert(!Maze_MatchScanToMap(&map, &matcher, &scan, &estimate));
    assert(estimate.heading_rad == 0.115f);
}

static void test_icp_parallel_corridor(void)
{
    Maze_Reset(&map, &matcher);
    const float low = center(28), high = center(42);
    for (unsigned x = 0U; x < MAZE_GRID_SIDE; ++x) {
        map.occupancy[28U * MAZE_GRID_SIDE + x] = 12;
        map.occupancy[42U * MAZE_GRID_SIDE + x] = 12;
    }
    const NavPose reference = {1.62f, (low + high) / 2.0f, 0.10f};
    const MazeScan scan = scan_box(&reference, -9.0f, 9.0f, low, high);
    const float odometry_x = reference.x_m + 0.14f;
    NavPose estimate = {odometry_x, reference.y_m + 0.039f, reference.heading_rad - 0.034f};
    assert(Maze_MatchScanToMap(&map, &matcher, &scan, &estimate));
    assert(fabsf(estimate.x_m - odometry_x) < 0.002f);
    assert(fabsf(estimate.y_m - reference.y_m) < 0.006f);
    assert(fabsf(estimate.heading_rad - reference.heading_rad) < 0.007f);
    assert(!Maze_MatchScanToMap(&map, &matcher, &scan, &estimate));
}

static void test_lidar_noise_and_offset(void)
{
    MazeScan raw = { .stamp_ms = 100U };
    raw.mm[0] = 92U;
    raw.mm[MAZE_SCAN_BINS - 1U] = 1010U;
    raw.mm[1] = 1000U;
    raw.mm[2] = 1005U;
    raw.mm[3] = 1010U;
    MazeScan filtered;
    Maze_FilterScan(&raw, &filtered);
    assert(filtered.mm[0] == 0U && filtered.mm[1] == 1000U);
    assert(Maze_Clearance(&filtered).forward_m > 0.90f);
    MazeScan grazing = {0};
    for (unsigned bin = 6; bin <= 18; ++bin) {
        grazing.mm[bin] = (uint16_t)lroundf(640.0f / sinf(Nav_DegreesToRadians(2.0f * bin)));
    }
    Maze_FilterScan(&grazing, &filtered);
    for (unsigned bin = 6; bin <= 18; ++bin) assert(filtered.mm[bin] == grazing.mm[bin]);
    MazeScan first_view = { .mm = { [11] = 350U, [12] = 358U } };
    Maze_FilterScan(&first_view, &filtered);
    assert(filtered.mm[11] == 350U && filtered.mm[12] == 358U);
    /* Steering moves the same pillar twenty bins across the scan wraparound. */
    MazeScan pillar = {0};
    pillar.mm[171] = 350U;
    pillar.mm[172] = 358U;
    pillar.mm[70] = 420U;
    pillar.mm[80] = 2600U;
    Maze_FilterScan(&pillar, &pillar);
    assert(pillar.mm[171] == 350U && pillar.mm[172] == 358U && pillar.mm[70] == 420U);
    assert(pillar.mm[80] == 0U);

    MazeScan wall = { .yaw_cdeg = 2000 };
    wall.mm[9] = 500U;
    wall.mm[10] = 500U;
    wall.mm[11] = 500U;
    assert(fabsf(Maze_Clearance(&wall).forward_m - 0.50f) < 0.001f);
    const NavPose pose = { center(12), center(12), 0.0f };
    Maze_Reset(&map, &matcher);
    const unsigned hit = 12U * MAZE_GRID_SIDE + 22U;
    map.occupancy[hit] = -7;
    Maze_UpdateMapWithInflation(&map, &wall, &pose, 0U);
    assert(map.occupancy[hit] == 3 && Maze_CellInflated(&map, hit));
    assert(!Maze_CellInflated(&map, hit + 1U) && map.wall_dist_cm[hit + 1U] == 5U);
    assert(map.wall_dist_cm[hit + MAZE_GRID_SIDE + 1U] == 7U);
    assert(map.occupancy[hit - 1U] == 0 && map.occupancy[hit - 2U] == -1);
    for (unsigned i = 0; i < 10; ++i) Maze_UpdateMapWithInflation(&map, &wall, &pose, 0U);
    assert(map.occupancy[hit] == 12 && map.occupancy[hit - 2U] == -8);
    wall.mm[9] = 700U;
    wall.mm[10] = 700U;
    wall.mm[11] = 700U;
    Maze_UpdateMapWithInflation(&map, &wall, &pose, 0U);
    assert(map.occupancy[hit] == 11);

}

static void test_minimum_self_mask(void)
{
    MazeScan scan = {0};
    const uint16_t cutoff_q2 = MAZE_SELF_MASK_MM * 4U;
    Maze_ScanPoint(&scan, 0U, cutoff_q2 - 1U);
    Maze_ScanPoint(&scan, 128U, 40U * 4U);
    assert(scan.mm[0] == 0U && scan.mm[1] == 0U);
    Maze_ScanPoint(&scan, 0U, cutoff_q2);
    assert(scan.mm[0] == MAZE_SELF_MASK_MM);
    Maze_ScanPoint(&scan, 0U, cutoff_q2 - 1U);
    assert(scan.mm[0] == MAZE_SELF_MASK_MM);
}

static MazeScan self_echo_scan(unsigned first, unsigned width, uint16_t mm)
{
    MazeScan scan = {0};
    for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; ++bin) scan.mm[bin] = 900U;
    for (unsigned i = 0U; i < width; ++i) scan.mm[(first + i) % MAZE_SCAN_BINS] = mm;
    return scan;
}

static MazeScan process_self_echo(const MazeScan *raw, const NavPose *pose, uint32_t session,
                                  MazeSelfEchoHistory *history)
{
    MazeScan filtered;
    Maze_FilterScan(raw, &filtered);
    Maze_SuppressSelfEcho(raw, pose, session, history, &filtered);
    return filtered;
}

static void assert_self_echo(const MazeScan *scan, unsigned first, unsigned width, uint16_t mm)
{
    for (unsigned i = 0U; i < width; ++i) assert(scan->mm[(first + i) % MAZE_SCAN_BINS] == mm);
}

static void test_self_echo_learning(void)
{
    const unsigned first_bins[] = {32U, MAZE_SCAN_BINS - 2U};
    for (unsigned run = 0U; run < 2U; ++run) {
        MazeSelfEchoHistory history = {0};
        const unsigned first = first_bins[run], width = 3U + run;
        const uint16_t wire_mm = run == 0U ? 91U : 108U;
        MazeScan raw = self_echo_scan(first, width, wire_mm);
        NavPose pose = {1.0f, 1.0f, 0.0f};
        MazeScan filtered;
        for (unsigned frame = 0U; frame < 5U; ++frame) {
            raw.stamp_ms = frame * 100U;
            filtered = process_self_echo(&raw, &pose, 1U, &history);
            assert_self_echo(&filtered, first, width, wire_mm);
        }

        for (unsigned frame = 5U; frame < 8U; ++frame) {
            /* Start another observation window after a gap and use one motion axis. */
            raw.stamp_ms = frame * 100U + 300U;
            if (run == 0U) pose.x_m = 1.0f + (frame - 5U) * 0.022f;
            else pose.heading_rad = (frame - 5U) * 0.115f;
            filtered = process_self_echo(&raw, &pose, 1U, &history);
            assert_self_echo(&filtered, first, width, frame < 7U ? wire_mm : 0U);
        }
        assert(Maze_Clearance(&filtered).nearest_m > 0.115f);
        assert(filtered.mm[(first + MAZE_SCAN_BINS - 1U) % MAZE_SCAN_BINS] == 900U);
        assert(filtered.mm[(first + width) % MAZE_SCAN_BINS] == 900U);

        Maze_Reset(&map, &matcher);
        Maze_UpdateMap(&map, &filtered, &pose);
        for (unsigned y = 0U; y < MAZE_GRID_SIDE; ++y) {
            for (unsigned x = 0U; x < MAZE_GRID_SIDE; ++x) {
                if (hypotf(center(x) - pose.x_m, center(y) - pose.y_m) < 0.20f) {
                    assert(map.occupancy[y * MAZE_GRID_SIDE + x] < 3);
                }
            }
        }
        NavDwaGrid live;
        Maze_LocalScan(&filtered, &pose, &live);
        assert(live.wall_cm[(NAV_DWA_GRID_SIDE / 2U) * (NAV_DWA_GRID_SIDE + 1U)] > 15U);

        raw.stamp_ms += 100U;
        filtered = process_self_echo(&raw, &pose, 2U, &history);
        assert_self_echo(&filtered, first, width, wire_mm);
        const NavPose anchor = pose;
        for (unsigned frame = 1; frame <= 2U; ++frame) {
            raw.stamp_ms += 100U;
            pose.y_m = anchor.y_m + frame * 0.022f;
            filtered = process_self_echo(&raw, &pose, 2U, &history);
        }
        assert_self_echo(&filtered, first, width, 0U);
        raw.stamp_ms += 100U;
        raw.yaw_cdeg = 100;
        filtered = process_self_echo(&raw, &pose, 2U, &history);
        assert_self_echo(&filtered, first, width, wire_mm);
    }
}

static void test_real_near_obstacle_overrules_self_echo(void)
{
    const unsigned first = 24U, width = 4U;
    MazeSelfEchoHistory history = {0};
    NavPose pose = {1.0f, 1.0f, 0.0f};
    const uint16_t approach[] = {200U, 174U, 151U, 139U, 121U, 100U, 100U, 100U, 100U};
    for (unsigned i = 0U; i < sizeof(approach) / sizeof(approach[0]); ++i) {
        MazeScan raw = self_echo_scan(first, width, approach[i]);
        raw.stamp_ms = i * 100U;
        pose.x_m = 1.0f + i * 0.045f;
        const MazeScan clean = process_self_echo(&raw, &pose, 1U, &history);
        assert_self_echo(&clean, first, width, approach[i]);
        if (approach[i] == 100U) assert(Maze_Clearance(&clean).nearest_m < 0.115f);
    }

    history = (MazeSelfEchoHistory){0};
    MazeScan raw = self_echo_scan(first, width, 109U);
    MazeScan clean;
    for (unsigned i = 0U; i < 3U; ++i) {
        pose.x_m = 1.0f + i * 0.025f;
        raw.stamp_ms = i * 100U;
        clean = process_self_echo(&raw, &pose, 1U, &history);
    }
    assert_self_echo(&clean, first, width, 0U);

    /* A real contour entering on both flanks restores the overlapping wire bins immediately. */
    raw.stamp_ms += 100U;
    raw.mm[first - 2U] = 156U;
    raw.mm[first + width + 1U] = 158U;
    clean = process_self_echo(&raw, &pose, 1U, &history);
    assert_self_echo(&clean, first, width, 109U);
    assert(clean.mm[first - 2U] == 156U && clean.mm[first + width + 1U] == 158U);
    assert(Maze_Clearance(&clean).nearest_m < 0.115f);

    raw.mm[first - 2U] = raw.mm[first + width + 1U] = 900U;
    for (unsigned i = 0U; i < 3U; ++i) {
        raw.stamp_ms += 100U;
        pose.x_m += 0.025f;
        clean = process_self_echo(&raw, &pose, 1U, &history);
    }
    assert_self_echo(&clean, first, width, 0U);

    /* An object can also occlude a learned bin without growing the return cluster. */
    raw.stamp_ms += 100U;
    raw.mm[first] = 100U;
    clean = process_self_echo(&raw, &pose, 1U, &history);
    assert(clean.mm[first] == 100U && clean.mm[first + 1U] == 109U);
    assert(Maze_Clearance(&clean).nearest_m < 0.115f);
}

static void test_self_echo_requires_clean_narrow_background(void)
{
    const unsigned first = 60U;
    MazeSelfEchoHistory history = {0};
    MazeScan broad = self_echo_scan(first, 12U, 100U);
    MazeScan narrow = self_echo_scan(first, 4U, 100U);
    narrow.mm[first - 1U] = narrow.mm[first - 2U] = 0U;
    for (unsigned i = 0U; i < 5U; ++i) {
        const NavPose pose = {1.0f + i * 0.025f, 1.0f, 0.0f};
        broad.stamp_ms = i * 100U;
        const MazeScan clean = process_self_echo(&broad, &pose, 1U, &history);
        assert_self_echo(&clean, first, 12U, 100U);
    }
    for (unsigned i = 0U; i < 5U; ++i) {
        const NavPose pose = {1.0f, 1.0f + i * 0.025f, 0.0f};
        narrow.stamp_ms = i * 100U;
        const MazeScan clean = process_self_echo(&narrow, &pose, 2U, &history);
        assert_self_echo(&clean, first, 4U, 100U);
    }
}

static void test_self_echo_keeps_stationary_world_return(void)
{
    const unsigned first = MAZE_SCAN_BINS - 1U;
    MazeSelfEchoHistory history = {0};
    MazeScan raw = self_echo_scan(first, 3U, 100U);
    for (unsigned i = 0U; i < 5U; ++i) {
        const float heading = i * 0.13f;
        /* The same object remains straight ahead while the lidar moves around it. */
        const NavPose pose = {1.1f - 0.1f * cosf(heading), 1.0f - 0.1f * sinf(heading), heading};
        raw.stamp_ms = i * 100U;
        const MazeScan clean = process_self_echo(&raw, &pose, 1U, &history);
        assert_self_echo(&clean, first, 3U, 100U);
    }
}

static void test_inflation_distances(void)
{
    const int walls[][2] = { {0, 0}, {29, 34}, {38, 35}, {79, 79} };
    const uint16_t radii[] = { 0U, 75U, 150U, 487U, 1500U, MAZE_INFLATION_FULL_MM };
    Maze_Reset(&map, &matcher);
    Maze_Inflate(&map, MAZE_INFLATION_FULL_MM);
    for (unsigned i = 0; i < MAZE_GRID_CELLS; ++i) {
        assert(!Maze_CellInflated(&map, i) && map.wall_dist_cm[i] == UINT8_MAX);
    }
    for (unsigned i = 0; i < sizeof(walls) / sizeof(walls[0]); ++i) {
        map.occupancy[walls[i][1] * MAZE_GRID_SIDE + walls[i][0]] = 3;
    }
    for (unsigned i = 0; i < sizeof(radii) / sizeof(radii[0]); ++i) {
        Maze_Inflate(&map, radii[i]);
        for (int y = 0; y < (int)MAZE_GRID_SIDE; ++y) {
            for (int x = 0; x < (int)MAZE_GRID_SIDE; ++x) {
                unsigned nearest_sq = UINT32_MAX;
                for (unsigned wall = 0; wall < sizeof(walls) / sizeof(walls[0]); ++wall) {
                    const int dx = (x - walls[wall][0]) * 50;
                    const int dy = (y - walls[wall][1]) * 50;
                    const unsigned sq = (unsigned)(dx * dx + dy * dy);
                    if (sq < nearest_sq) nearest_sq = sq;
                }
                const unsigned cm = (unsigned)lroundf(sqrtf((float)nearest_sq) / 10.0f);
                const uint8_t expected = cm < UINT8_MAX ? cm * 10U <= radii[i] :
                    nearest_sq <= (uint32_t)radii[i] * radii[i];
                const unsigned cell = y * MAZE_GRID_SIDE + x;
                assert(map.wall_dist_cm[cell] == (cm < UINT8_MAX ? cm : UINT8_MAX));
                assert(Maze_CellInflated(&map, cell) == expected);
            }
        }
    }
}


static const MazeSettings defaults = { MAZE_STEP_DEFAULT_MM, MAZE_INFLATION_DEFAULT_MM, 8U };

static void set_cell(unsigned x, unsigned y, int8_t odds)
{
    map.occupancy[y * MAZE_GRID_SIDE + x] = odds;
}

static void fill_region(unsigned left, unsigned bottom, unsigned right, unsigned top, int8_t odds)
{
    for (unsigned y = bottom; y <= top; ++y) {
        for (unsigned x = left; x <= right; ++x) set_cell(x, y, odds);
    }
}

static void assert_route_clear(NavPose from, const NavWaypoint *path, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i) {
        assert(!Maze_SegmentBlocked(&map, &from, &path[i]));
        from.x_m = path[i].x_m;
        from.y_m = path[i].y_m;
    }
}

static void test_settings_and_goal_priority(void)
{
    assert(Maze_ValidSettings(4, 700, 150));
    assert(Maze_ValidSettings(8, 450, 193));
    assert(!Maze_ValidSettings(6, 700, 150));
    assert(!Maze_ValidSettings(4, 99, 150));
    assert(!Maze_ValidSettings(8, 700, -1));
    assert(Maze_ValidSettings(8, 700, 0));
    assert(Maze_ValidSettings(8, 700, 5000));

    MazeExplorer explorer = { .has_target = 1U, .target = {0.6f, 0.7f} };
    Maze_Reset(&map, &matcher);
    fill_region(8, 8, 32, 28, -8);
    const NavPose start = { .x_m = 0.393f, .y_m = 0.337f };
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    const unsigned count = Maze_PlanRoute(&map, &explorer, &defaults, &start, 1.212f, 0.872f,
                                          1U, 100U, path, NAV_MAX_WAYPOINTS);
    assert(count == 1U && path[0].terminal && !explorer.has_target);
    assert(path[0].x_m == 1.212f && path[0].y_m == 0.872f);
    assert_route_clear(start, path, count);

    MazeSettings small_step = defaults;
    small_step.step_mm = 100U;
    NavWaypoint alternate[NAV_MAX_WAYPOINTS];
    assert(Maze_PlanRoute(&map, &explorer, &small_step, &start, 1.212f, 0.872f,
                           1U, 200U, alternate, NAV_MAX_WAYPOINTS) == count);
    assert(alternate[0].x_m == path[0].x_m && alternate[0].y_m == path[0].y_m);

    /* Use a known safe neighbor when the nominal exit is still unknown. */
    assert(Maze_PlanRoute(&map, &explorer, &defaults, &start, 1.452f, 0.872f,
                           0U, 250U, path, NAV_MAX_WAYPOINTS) == 1U);
    assert(path[0].terminal && hypotf(path[0].x_m - 1.452f, path[0].y_m - 0.872f) <= 0.15f);
    assert_route_clear(start, path, 1U);
}

static void test_corridor_center_and_inflated_start(void)
{
    MazeExplorer explorer = {0};
    Maze_Reset(&map, &matcher);
    memset(map.occupancy, -8, sizeof(map.occupancy));
    for (unsigned x = 0U; x < MAZE_GRID_SIDE; ++x) {
        set_cell(x, 10U, 12);
        set_cell(x, 24U, 12);
    }
    Maze_Inflate(&map, defaults.inflation_mm);
    const NavPose near_wall = { center(12), center(13), 0.0f };
    assert(Maze_CellInflated(&map, 13U * MAZE_GRID_SIDE + 12U));
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    const unsigned count = Maze_PlanRoute(&map, &explorer, &defaults, &near_wall, center(62), center(17),
                                          0U, 100U, path, NAV_MAX_WAYPOINTS);
    assert(count >= 2U && path[count - 1U].terminal);
    assert(path[0].y_m >= center(14) - 0.001f);
    assert(path[0].x_m <= near_wall.x_m + 0.051f);
    assert_route_clear(near_wall, path, count);
    const NavPose inner_lane = { center(12), center(15), 0.0f };
    const unsigned centered = Maze_PlanRoute(&map, &explorer, &defaults, &inner_lane,
                                             center(62), center(15), 0U, 100U, path, NAV_MAX_WAYPOINTS);
    assert(centered >= 3U && path[centered - 1U].terminal);
    assert_route_clear(inner_lane, path, centered);
    assert(path[1].y_m >= center(16) - 0.001f);
    assert(fabsf(path[centered - 1U].y_m - center(15)) < 0.001f);
}

static void test_line_of_sight_and_corner_clearance(void)
{
    MazeExplorer explorer = {0};
    MazeSettings settings = { 700U, 0U, 8U };
    Maze_Reset(&map, &matcher);
    memset(map.occupancy, -8, sizeof(map.occupancy));
    const NavPose start = { center(20), center(20), 0.0f };
    const NavWaypoint goal = { center(28), center(28), 1U };
    set_cell(21, 20, 12);
    set_cell(20, 21, 12);
    Maze_Inflate(&map, settings.inflation_mm);

    assert(Maze_SegmentBlocked(&map, &start, &goal));
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    const unsigned count = Maze_PlanRoute(&map, &explorer, &settings, &start, goal.x_m, goal.y_m,
                                          0U, 100U, path, NAV_MAX_WAYPOINTS);
    assert(count >= 2U && path[count - 1U].terminal);
    assert_route_clear(start, path, count);
    assert(Maze_PlanRoute(&map, &explorer, &settings, &start, goal.x_m, goal.y_m,
                           0U, 100U, path, 1U) == 1U);
    assert(!path[0].terminal);
    for (settings.directions = 4U; settings.directions <= 8U; settings.directions += 4U) {
        Maze_Reset(&map, &matcher);
        set_cell(20, 20, -8);
        set_cell(23, 23, -8);
        /* Only diagonal links. Unknown corner cells must block even in 8-neighbor mode. */
        set_cell(21, 21, -8);
        set_cell(22, 22, -8);
        set_cell(24, 24, -8);
        set_cell(25, 25, -8);
        assert(Maze_PlanRoute(&map, &explorer, &settings, &start, center(25), center(25),
                               0U, 100U, path, NAV_MAX_WAYPOINTS) == 0U);
    }
    Maze_Reset(&map, &matcher);
    memset(map.occupancy, -8, sizeof(map.occupancy));
    const NavPose outside = { -0.05f, 0.35f, 0.0f };
    assert(Maze_PlanRoute(&map, &explorer, &settings, &outside, goal.x_m, goal.y_m,
                           0U, 100U, path, NAV_MAX_WAYPOINTS) == 0U);
}

static void test_frontier_switching_and_timeout(void)
{
    MazeExplorer explorer = {0};
    Maze_Reset(&map, &matcher);
    /* Unknown to the north and south, occupied to the east and west. */
    fill_region(12, 16, 36, 36, -8);
    fill_region(11, 15, 11, 37, 12);
    fill_region(37, 15, 37, 37, 12);
    MazeSettings settings = { 700U, 0U, 8U };
    Maze_Inflate(&map, settings.inflation_mm);
    const NavPose start = { center(24), center(26), 0.0f };
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    unsigned count = Maze_PlanRoute(&map, &explorer, &settings, &start, 2.4f, 1.75f,
                                    1U, 100U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.has_target && !path[count - 1U].terminal);
    const MazePoint first_target = explorer.target;
    assert(first_target.y_m > start.y_m);
    assert_route_clear(start, path, count);
    NavPose advanced = start;
    advanced.y_m += 0.10f;
    count = Maze_PlanRoute(&map, &explorer, &settings, &advanced, 2.4f, 1.75f,
                           1U, 4200U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.target.y_m == first_target.y_m);
    assert(explorer.progress_stamp_ms == 4200U);
    count = Maze_PlanRoute(&map, &explorer, &settings, &advanced, 2.4f, 1.75f,
                           1U, 9000U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.target.x_m == first_target.x_m && explorer.target.y_m == first_target.y_m);
    count = Maze_PlanRoute(&map, &explorer, &settings, &advanced, 2.4f, 1.75f,
                           1U, 9300U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.has_target && explorer.blacklist_count == 1U);
    assert(hypotf(explorer.target.x_m - first_target.x_m, explorer.target.y_m - first_target.y_m) > 0.30f);
    assert(explorer.blacklist[0].x_m == first_target.x_m && explorer.blacklist[0].y_m == first_target.y_m);

    explorer = (MazeExplorer){0};
    count = Maze_PlanRoute(&map, &explorer, &settings, &start, 2.4f, 1.25f,
                           1U, 100U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.target.y_m > start.y_m);
    count = Maze_PlanRoute(&map, &explorer, &settings, &start, 2.4f, 0.90f,
                           1U, 200U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.target.y_m > start.y_m);
    count = Maze_PlanRoute(&map, &explorer, &settings, &start, 0.95f, 0.15f,
                           1U, 300U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.target.y_m < start.y_m && !explorer.blacklist_count);
}

static void test_return_plan_with_new_wall(void)
{
    MazeExplorer explorer = {0};
    const NavPose exit = {center(68), center(39), 0.0f};
    const float start_x = center(12), start_y = center(39);
    Maze_Reset(&map, &matcher);
    fill_region(8, 22, 72, 55, -8);
    fill_region(39, 18, 39, 55, 12);
    Maze_Inflate(&map, defaults.inflation_mm);
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    assert(Maze_PlanRoute(&map, &explorer, &defaults, &exit, start_x, start_y,
                           0U, 100U, path, NAV_MAX_WAYPOINTS) == 0U);
    unsigned count = Maze_PlanRoute(&map, &explorer, &defaults, &exit, start_x, start_y,
                                    1U, 200U, path, NAV_MAX_WAYPOINTS);
    assert(count && explorer.has_target && !path[count - 1U].terminal);
    assert_route_clear(exit, path, count);
    fill_region(8, 56, 72, 65, -8);
    Maze_Inflate(&map, defaults.inflation_mm);
    count = Maze_PlanRoute(&map, &explorer, &defaults, &exit, start_x, start_y,
                           1U, 300U, path, NAV_MAX_WAYPOINTS);
    assert(count && !explorer.has_target && path[count - 1U].terminal);
    assert_route_clear(exit, path, count);
}


enum { COURSE_SIDE = 5, WALL_COUNT_MAX = 60 };
typedef struct {
    float coordinate;
    float low;
    float high;
    uint8_t vertical;
} SimWall;

static SimWall course_walls[WALL_COUNT_MAX];

static unsigned make_course(void)
{
    /* A winding route plus a two-cell dead end. All unopened cell edges are walls. */
    const unsigned route[] = {0, 1, 2, 7, 6, 5, 10, 15, 16, 11, 12, 13, 8, 3, 4,
                              9, 14, 19, 18, 17, 22, 23, 24, 15, 20, 21};
    uint8_t open_right[COURSE_SIDE * COURSE_SIDE] = {0};
    uint8_t open_top[COURSE_SIDE * COURSE_SIDE] = {0};
    for (unsigned i = 1U; i < sizeof(route) / sizeof(route[0]); ++i) {
        const unsigned a = route[i - 1U], b = route[i];
        const unsigned lo = a < b ? a : b, hi = a < b ? b : a;
        if (hi - lo == 1U) open_right[lo] = 1U;
        if (hi - lo == COURSE_SIDE) open_top[lo] = 1U;
    }
    unsigned count = 0U;
    for (unsigned y = 0U; y < COURSE_SIDE; ++y) {
        for (unsigned x = 0U; x < COURSE_SIDE; ++x) {
            const unsigned cell = y * COURSE_SIDE + x;
            const float left = 0.70f * x, right = 0.70f * (x + 1U);
            const float bottom = 0.70f * y, top = 0.70f * (y + 1U);
            if (x == 0U) course_walls[count++] = (SimWall){left, bottom, top, 1U};
            if (y == 0U) course_walls[count++] = (SimWall){bottom, left, right, 0U};
            if (!open_right[cell]) course_walls[count++] = (SimWall){right, bottom, top, 1U};
            if (!open_top[cell]) course_walls[count++] = (SimWall){top, left, right, 0U};
        }
    }
    return count;
}

static MazeScan sim_scan(const NavPose *pose, unsigned walls, uint32_t now)
{
    MazeScan scan = { .stamp_ms = now };
    for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; ++bin) {
        const float angle = pose->heading_rad - Nav_DegreesToRadians(2.0f * bin);
        const float dx = cosf(angle), dy = sinf(angle);
        float closest = 4.5f;
        for (unsigned i = 0U; i < walls; ++i) {
            const SimWall wall = course_walls[i];
            const float perpendicular = wall.vertical ? dx : dy;
            if (fabsf(perpendicular) < 0.00001f) continue;
            const float origin = wall.vertical ? pose->x_m : pose->y_m;
            const float distance = (wall.coordinate - origin) / perpendicular;
            if (distance < 0.05f || distance >= closest) continue;
            const float hit = wall.vertical ? pose->y_m + distance * dy : pose->x_m + distance * dx;
            if (hit >= wall.low && hit <= wall.high) closest = distance;
        }
        Maze_ScanPoint(&scan, (uint16_t)(bin * 128U), (uint16_t)lroundf(closest * 4000.0f));
    }
    return scan;
}

static float sim_wall_distance(NavPose pose, unsigned walls)
{
    float nearest = INFINITY;
    for (unsigned i = 0U; i < walls; ++i) {
        const SimWall wall = course_walls[i];
        const float a = wall.vertical ? pose.x_m : pose.y_m;
        const float b = wall.vertical ? pose.y_m : pose.x_m;
        const float d = hypotf(a - wall.coordinate, b - fmaxf(wall.low, fminf(wall.high, b)));
        nearest = fminf(nearest, d);
    }
    return nearest;
}

static unsigned simulate_leg(NavPose *pose, float goal_x, float goal_y, unsigned walls,
                              MazeExplorer *explorer, uint32_t *clock_ms)
{
    NavWaypoint path[NAV_MAX_WAYPOINTS], candidate[NAV_MAX_WAYPOINTS];
    unsigned count = 0U, index = 0U, stalled = 0U;
    MazePoint target = {0}, previous_targets[3] = {{0}};
    uint8_t tracking_frontier = 0U;
    unsigned changes = 0U;
    const uint32_t tick_ms = 500U;
    for (unsigned step = 1U; step <= 500U; ++step) {
        *clock_ms += tick_ms;
        const MazeScan raw = sim_scan(pose, walls, *clock_ms);
        MazeScan filtered;
        Maze_FilterScan(&raw, &filtered);
        Maze_UpdateMapWithInflation(&map, &filtered, pose, defaults.inflation_mm);
        const uint8_t pending = index >= count || Maze_SegmentBlocked(&map, pose, &path[index]);
        if (pending || tracking_frontier) {
            const unsigned planned = Maze_PlanRoute(&map, explorer, &defaults, pose, goal_x, goal_y,
                                                     1U, *clock_ms, candidate, NAV_MAX_WAYPOINTS);
            const uint8_t changed = !explorer->has_target ||
                explorer->target.x_m != target.x_m || explorer->target.y_m != target.y_m;
            if (explorer->has_target && changed) {
                const MazePoint next = explorer->target;
                if (changes >= 3U) {
                    const MazePoint a = previous_targets[(changes - 3U) % 3U];
                    const MazePoint b = previous_targets[(changes - 2U) % 3U];
                    const MazePoint c = previous_targets[(changes - 1U) % 3U];
                    assert(hypotf(a.x_m - c.x_m, a.y_m - c.y_m) > 0.10f ||
                           hypotf(b.x_m - next.x_m, b.y_m - next.y_m) > 0.10f);
                }
                previous_targets[changes++ % 3U] = next;
            }
            if (pending || changed || !planned) {
                memcpy(path, candidate, planned * sizeof(*path));
                count = planned;
                index = 0U;
                target = explorer->target;
                tracking_frontier = explorer->has_target;
            }
        }
        if (count == 0U) {
            if (++stalled == 15U) {
                fprintf(stderr, "Stalled at %.3f, %.3f, step %u, target %.3f %.3f and blacklisted %u\n",
                        pose->x_m, pose->y_m, step, explorer->target.x_m, explorer->target.y_m,
                        explorer->blacklist_count);
                assert(stalled < 15U);
            }
            continue;
        }
        stalled = 0U;
        const NavWaypoint point = path[index];
        const float dx = point.x_m - pose->x_m, dy = point.y_m - pose->y_m;
        const float distance = hypotf(dx, dy);
        if (distance > 0.00001f) {
            const float travel = fminf(0.08f, distance);
            pose->heading_rad = atan2f(dy, dx);
            for (unsigned sample = 0U; sample < 4U; ++sample) {
                pose->x_m += dx * (0.25f * travel / distance);
                pose->y_m += dy * (0.25f * travel / distance);
                assert(Maze_InArena(pose->x_m, pose->y_m));
                assert(sim_wall_distance(*pose, walls) >= 0.145f);
            }
            if (travel < distance) continue;
        }
        ++index;
        if (point.terminal) {
            assert(hypotf(pose->x_m - goal_x, pose->y_m - goal_y) <= 0.15f);
            return step;
        }
    }
    return 0U;
}

static void test_simulated_maze_round_trip(void)
{
    const unsigned walls = make_course();
    assert(walls <= WALL_COUNT_MAX);
    Maze_Reset(&map, &matcher);
    MazeExplorer explorer = {0};
    NavPose pose = { 0.35f, 0.35f, 0.0f };
    uint32_t now = 0U;
    const unsigned outward = simulate_leg(&pose, 3.15f, 3.15f, walls, &explorer, &now);
    assert(outward && outward < 250U && !explorer.has_target);
    const unsigned returning = simulate_leg(&pose, 0.35f, 0.35f, walls, &explorer, &now);
    assert(returning && returning < 250U && !explorer.has_target);
    printf("5x5 raycast maze: %u steps out, %u steps back\n", outward, returning);
}


/* Compare controllers on a fixed 20 ms physics clock and 120 ms scan period. */
enum { CONTROL_SIM_TICK_MS = 20U, CONTROL_SIM_SCAN_MS = 120U };

static unsigned simulate_control_leg(NavPose *pose, float goal_x, float goal_y, unsigned walls,
                                     MazeExplorer *explorer, uint32_t *clock_ms, uint8_t returning)
{
    NavWaypoint route[NAV_MAX_WAYPOINTS], next[NAV_MAX_WAYPOINTS];
    NavRoutePoint origin = {pose->x_m, pose->y_m};
    NavDwaGrid grid, live;
    NavDwaState command = {0};
    MazeClearance clearance = {0};
    MazeSelfEchoHistory self_echo = {0};
    uint32_t index = 0U, count = 0U, last_plan = 0U, last_dwa = 0U;
    MazePoint target = {0};
    uint8_t frontier = 0U, need_replan = 0U;
    unsigned waiting = 0U;
    const float dt = CONTROL_SIM_TICK_MS / 1000.0f;
    for (unsigned step = 0U; step < 5000U; ++step) {
        *clock_ms += CONTROL_SIM_TICK_MS;
        if (step % (CONTROL_SIM_SCAN_MS / CONTROL_SIM_TICK_MS) == 0U) {
            const MazeScan raw = sim_scan(pose, walls, *clock_ms);
            const MazeScan filtered = process_self_echo(&raw, pose, 1U, &self_echo);
            Maze_UpdateMapWithInflation(&map, &filtered, pose, defaults.inflation_mm);
            Maze_LocalMap(&map, pose, &grid);
            Maze_LocalScan(&filtered, pose, &live);
            clearance = Maze_Clearance(&filtered);
            const uint8_t pending = index >= count;
            if (pending || (*clock_ms - last_plan >= NAV_FRONTIER_REVIEW_MS && (frontier || need_replan))) {
                last_plan = *clock_ms;
                const unsigned n = Maze_PlanRoute(&map, explorer, &defaults, pose, goal_x, goal_y,
                                                  1U, *clock_ms, next, NAV_MAX_WAYPOINTS);
                const uint8_t changed = !explorer->has_target || explorer->target.x_m != target.x_m ||
                    explorer->target.y_m != target.y_m;
                if (pending || changed || !n) {
                    memcpy(route, next, n * sizeof(*next));
                    count = n;
                    index = 0U;
                    last_dwa = 0U;
                    origin = (NavRoutePoint){pose->x_m, pose->y_m};
                    frontier = explorer->has_target;
                    target = explorer->target;
                }
            }
        }
        if (index >= count) {
            command.v_mps = command.w_rps = 0.0f;
            assert(++waiting * CONTROL_SIM_TICK_MS < 5000U);
            continue;
        }
        waiting = 0U;
        NavRoutePoint aim;
        float remaining;
        const uint32_t last_index = index;
        if (Nav_PathLookahead(pose, origin, route, count, &index, &aim, &remaining) == NAV_LINE_ARRIVED) {
            if (route[count - 1U].terminal) {
                assert(hypotf(pose->x_m - goal_x, pose->y_m - goal_y) <= 0.175f);
                return step;
            }
            command.v_mps = command.w_rps = 0.0f;
            continue;
        }
        const float front = fminf(clearance.nose_m, clearance.forward_m);
        if (last_dwa == 0U || *clock_ms - last_dwa >= NAV_DWA_UPDATE_MS || index != last_index) {
            const uint16_t speed = Nav_DriveSpeedLimit(NAV_DRIVE_DEFAULT_MM_S, NAV_DRIVE_MAX_MM_S,
                                                       returning && route[count - 1U].terminal);
            const float limit = speed / 1000.0f;
            const NavDwaInput input = {
                .pose = *pose, .odometry = *pose, .lookahead = aim, .terminal_remaining_m = remaining,
                .max_linear_mps = clearance.ahead_count >= 2U ? limit : fminf(limit, 0.12f),
                .v_mps = command.v_mps, .w_rps = command.w_rps,
                .front_m = front, .nearest_m = clearance.nearest_m,
                .left_m = clearance.left_m, .right_m = clearance.right_m, .map = &grid, .live = &live
            };
            need_replan = Nav_ComputeDwa(&input, &command);
            last_dwa = *clock_ms;
        }
        const float v = front > NAV_DWA_FORWARD_STOP_M && clearance.nearest_m >= NAV_DWA_TURN_STOP_M ?
            command.v_mps : 0.0f;
        const float w = clearance.nearest_m >= NAV_DWA_TURN_STOP_M ? command.w_rps : 0.0f;
        const float midpoint = pose->heading_rad + w * (0.5f * dt);
        pose->x_m += dt * v * cosf(midpoint);
        pose->y_m += dt * v * sinf(midpoint);
        pose->heading_rad = Nav_NormalizeRadians(midpoint + w * (0.5f * dt));
        assert(sim_wall_distance(*pose, walls) >= 0.145f);
    }
    return 0U;
}

static void test_full_maze_with_dwa(void)
{
    const unsigned walls = make_course();
    Maze_Reset(&map, &matcher);
    NavPose pose = {0.35f, 0.35f, 0.0f};
    MazeExplorer explorer = {0};
    uint32_t time = 0U;
    const unsigned outward = simulate_control_leg(&pose, 3.15f, 3.15f, walls, &explorer, &time, 0U);
    assert(outward && outward < 2300U && !explorer.has_target);
    explorer = (MazeExplorer){0};
    const unsigned returning = simulate_control_leg(&pose, 0.35f, 0.35f, walls, &explorer, &time, 1U);
    assert(returning && returning < 2200U);
    printf("5x5 maze with DWA (20 ms clock): %u ticks out, %u back\n", outward, returning);
}

int main(void)
{
    test_scan_and_icp();
    test_icp_parallel_corridor();
    test_lidar_noise_and_offset();
    test_minimum_self_mask();
    test_self_echo_learning();
    test_real_near_obstacle_overrules_self_echo();
    test_self_echo_requires_clean_narrow_background();
    test_self_echo_keeps_stationary_world_return();
    test_inflation_distances();
    test_settings_and_goal_priority();
    test_corridor_center_and_inflated_start();
    test_line_of_sight_and_corner_clearance();
    test_frontier_switching_and_timeout();
    test_return_plan_with_new_wall();
    test_simulated_maze_round_trip();
    test_full_maze_with_dwa();
    return 0;
}
