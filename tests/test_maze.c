#include "maze.h"

#include <assert.h>
#include <math.h>
#include <string.h>

static MazeMap map;
static MazeMatcher matcher;

static float center(unsigned cell)
{
    return MAZE_GRID_ORIGIN_M + ((float)cell + 0.5f) * MAZE_CELL_M;
}

static void test_frontier_and_return(void)
{
    const NavPose start = { center(10), center(10), 0.0f };
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    Maze_Reset(&map, &matcher);
    for (unsigned x = 10; x <= 26; ++x) {
        map.occupancy[10U * MAZE_GRID_SIDE + x] = -10;
    }
    assert(Maze_Plan(&map, &start, center(38), center(10), 0U, path,
                     NAV_MAX_WAYPOINTS) == 0U);
    uint32_t count = Maze_Plan(&map, &start, center(38), center(10), 1U, path,
                               NAV_MAX_WAYPOINTS);
    assert(count == 1U && !path[0].terminal);
    assert(fabsf(path[0].x_m - center(14)) < 0.001f);
    Maze_MarkFrontier(&map, path[0].x_m, path[0].y_m);
    count = Maze_Plan(&map, &start, center(38), center(10), 1U, path,
                      NAV_MAX_WAYPOINTS);
    assert(count == 1U && fabsf(path[0].x_m - center(15)) < 0.001f);
    const NavPose exit_pose = { center(26), center(10), 0.0f };
    count = Maze_Plan(&map, &exit_pose, start.x_m, start.y_m, 0U, path,
                      NAV_MAX_WAYPOINTS);
    assert(count == 1U && path[0].terminal && path[0].x_m == start.x_m);
}

static void test_occupied_wall(void)
{
    Maze_Reset(&map, &matcher);
    memset(map.occupancy, -10, sizeof(map.occupancy));
    for (unsigned row = 0; row < MAZE_GRID_SIDE; ++row) {
        if (row < 33U || row > 47U) {
            map.occupancy[row * MAZE_GRID_SIDE + 32U] = 12;
        }
    }
    const NavPose start = { center(20), center(18), 0.0f };
    const MazeScan empty = {0};
    Maze_UpdateMap(&map, &empty, &start);
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    uint32_t count = Maze_Plan(&map, &start, center(44), center(18), 0U, path,
                               NAV_MAX_WAYPOINTS);
    assert(count >= 3U && path[count - 1U].terminal);
    NavPose from = start;
    for (unsigned i = 0; i < count; ++i) {
        assert(!Maze_WaypointBlocked(&map, &path[i]));
        assert(!Maze_SegmentBlocked(&map, &from, &path[i]));
        from.x_m = path[i].x_m;
        from.y_m = path[i].y_m;
    }
    assert(Maze_SegmentBlocked(&map, &start, &path[count - 1U]));
    assert(Maze_Plan(&map, &start, center(44), center(18), 0U, path, 2U) == 2U);
    assert(!path[1].terminal);
}

static void test_scan_and_icp(void)
{
    const float x = 1.1f, y = 1.4f;
    MazeScan scan = {0};
    for (unsigned bin = 0; bin < MAZE_SCAN_BINS; ++bin) {
        const float angle = -(float)bin * 0.03490658504f;
        const float dx = cosf(angle), dy = sinf(angle);
        const float rx = dx > 0.0f ? (2.8f - x) / dx : (0.0f - x) / dx;
        const float ry = dy > 0.0f ? (3.1f - y) / dy : (0.0f - y) / dy;
        const float range = fminf(rx, ry);
        Maze_ScanPoint(&scan, (uint16_t)(bin * 128U), (uint16_t)lroundf(range * 4000.0f));
    }
    const MazeClearance clearance = Maze_Clearance(&scan);
    assert(clearance.point_count == MAZE_SCAN_BINS);
    assert(fabsf(clearance.forward_m - 1.7f) < 0.01f);
    assert(clearance.left_count > 35U && clearance.right_count > 35U);
    Maze_Reset(&map, &matcher);
    NavPose reference = { x, y, 0.0f };
    assert(!Maze_MatchScan(&matcher, &scan, &reference));
    NavPose biased = { x + 0.07f, y - 0.05f, 0.035f };
    assert(Maze_MatchScan(&matcher, &scan, &biased));
    assert(hypotf(biased.x_m - x, biased.y_m - y) < 0.065f);
    assert(fabsf(biased.heading_rad) < 0.035f);
    Maze_UpdateMap(&map, &scan, &reference);
    assert(map.occupancy[33U * MAZE_GRID_SIDE + 27U] < 0);
}

static void test_configurable_lattice(void)
{
    assert(Maze_ValidSettings(4, 700, 150));
    assert(Maze_ValidSettings(8, 450, 193));
    assert(!Maze_ValidSettings(6, 700, 150));
    assert(!Maze_ValidSettings(4, 99, 150));
    assert(!Maze_ValidSettings(8, 700, -1));
    assert(Maze_ValidSettings(8, 700, 0));
    assert(Maze_ValidSettings(8, 700, 5000));
    Maze_Reset(&map, &matcher);
    memset(map.occupancy, -10, sizeof(map.occupancy));
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    MazeLattice lattice = { {700, 150, 4}, 350, 350 };
    const NavPose start = { 0.350f, 0.350f, 0.0f };
    uint8_t frontier;
    uint32_t count = Maze_PlanLattice(&map, &lattice, &start, 1.05f, 1.05f, 0,
                                      path, NAV_MAX_WAYPOINTS, &frontier);
    assert(count == 2U && !frontier && path[1].terminal);
    assert(fabsf(path[0].x_m - start.x_m) < 0.001f ||
           fabsf(path[0].y_m - start.y_m) < 0.001f);

    lattice.settings.directions = 8;
    count = Maze_PlanLattice(&map, &lattice, &start, 1.05f, 1.05f, 0,
                             path, 1U, &frontier);
    assert(count == 1U && !frontier && path[0].terminal);
    map.inflated[18U * MAZE_GRID_SIDE + 18U] = 1U;
    count = Maze_PlanLattice(&map, &lattice, &start, 1.05f, 1.05f, 0,
                             path, NAV_MAX_WAYPOINTS, &frontier);
    assert(count == 2U && path[1].terminal);
    const NavPose bend = { path[0].x_m, path[0].y_m, 0.0f };
    assert(!Maze_SegmentBlocked(&map, &start, &path[0]));
    assert(!Maze_SegmentBlocked(&map, &bend, &path[1]));

    lattice.settings = (MazeSettings){ 400, 150, 4 };
    count = Maze_PlanLattice(&map, &lattice, &start, 1.132f, 0.35f, 0,
                             path, NAV_MAX_WAYPOINTS, &frontier);
    assert(count == 2U && path[1].terminal);
    assert(fabsf(path[0].x_m - 0.75f) < 0.001f);
    assert(fabsf(path[1].x_m - 1.132f) < 0.001f);
    const NavPose exit_pose = { path[1].x_m, path[1].y_m, 0.0f };
    count = Maze_PlanLattice(&map, &lattice, &exit_pose, start.x_m, start.y_m, 0,
                             path, NAV_MAX_WAYPOINTS, &frontier);
    assert(count >= 2U && path[count - 1U].terminal && path[count - 1U].x_m == start.x_m);
}

static void test_lattice_inflation_and_unknown(void)
{
    Maze_Reset(&map, &matcher);
    memset(map.occupancy, -10, sizeof(map.occupancy));
    const NavPose start = { center(12), center(12), 0.0f };
    const MazeScan empty = {0};
    map.occupancy[18U * MAZE_GRID_SIDE + 17U] = 8;
    Maze_UpdateMapWithInflation(&map, &empty, &start, 100);
    assert(!map.inflated[18U * MAZE_GRID_SIDE + 20U]);
    Maze_UpdateMapWithInflation(&map, &empty, &start, 160);
    assert(map.inflated[18U * MAZE_GRID_SIDE + 20U]);
    assert(!map.inflated[18U * MAZE_GRID_SIDE + 21U]);

    Maze_Reset(&map, &matcher);
    for (unsigned col = 12; col <= 18; ++col) {
        map.occupancy[12U * MAZE_GRID_SIDE + col] = -10;
    }
    const MazeLattice lattice = { {700, 150, 4}, 375, 375 };
    NavWaypoint path[NAV_MAX_WAYPOINTS];
    uint8_t frontier;
    assert(Maze_PlanLattice(&map, &lattice, &start, 1.075f, 0.375f, 0,
                            path, NAV_MAX_WAYPOINTS, &frontier) == 0U);
    assert(Maze_PlanLattice(&map, &lattice, &start, 1.075f, 0.375f, 1,
                            path, NAV_MAX_WAYPOINTS, &frontier) == 1U);
    assert(frontier && !path[0].terminal && path[0].x_m > start.x_m && path[0].x_m < 1.075f);
}

static void test_detour_from_between_lattice_points(void)
{
    Maze_Reset(&map, &matcher);
    MazeSettings settings = { 700, 100, 4 };
    const NavPose start = { center(22), center(12), 0.0f };
    NavWaypoint detour;
    for (unsigned row = 12U; row <= 26U; ++row) {
        map.occupancy[row * MAZE_GRID_SIDE + 22U] = -10;
    }
    map.inflated[12U * MAZE_GRID_SIDE + 23U] = 1U;
    for (settings.directions = 4U; settings.directions <= 8U; settings.directions += 4U) {
        assert(Maze_PlanDetour(&map, &settings, &start, 0.0f, 1.75f, 1.75f, &detour));
        assert(fabsf(detour.x_m - start.x_m) < 0.001f);
        assert(fabsf(detour.y_m - start.y_m - 0.70f) < 0.001f);
        assert(!detour.terminal && !Maze_SegmentBlocked(&map, &start, &detour));
    }
    settings.directions = 8U;
    map.inflated[19U * MAZE_GRID_SIDE + 22U] = 1U;
    assert(Maze_PlanDetour(&map, &settings, &start, 0.0f, 1.75f, 1.75f, &detour));
    assert(detour.y_m > start.y_m && detour.y_m < center(19U));

    map.occupancy[13U * MAZE_GRID_SIDE + 22U] = 0;
    assert(!Maze_PlanDetour(&map, &settings, &start, 0.0f, 1.75f, 1.75f, &detour));

    memset(map.inflated, 0, sizeof(map.inflated));
    memset(map.occupancy, -10, sizeof(map.occupancy));
    assert(Maze_PlanDetour(&map, &settings, &start, 0.0f,
                           start.x_m + 1.0f, start.y_m + 1.0f, &detour));
    assert(detour.x_m > start.x_m && detour.y_m > start.y_m);
    assert(fabsf((detour.x_m - start.x_m) - (detour.y_m - start.y_m)) < 0.001f);
}

static void test_lidar_noise_and_offset(void)
{
    MazeScan raw = { .stamp_ms = 100U };
    raw.mm[0] = 92U;
    raw.mm[1] = 1000U;
    raw.mm[2] = 1005U;
    raw.mm[3] = 1010U;
    MazeScan filtered;
    Maze_FilterScan(&raw, NULL, &filtered);
    assert(filtered.mm[0] == 0U && filtered.mm[1] == 1000U);
    assert(Maze_Clearance(&filtered).forward_m > 0.90f);
    MazeScan later = raw;
    later.stamp_ms += 100U;
    Maze_FilterScan(&later, &raw, &filtered);
    assert(filtered.mm[0] == 92U);
    later.stamp_ms += 500U;
    Maze_FilterScan(&later, &raw, &filtered);
    assert(filtered.mm[0] == 0U);

    MazeScan wall = { .yaw_cdeg = 2000 };
    wall.mm[9] = 500U;
    wall.mm[10] = 500U;
    wall.mm[11] = 500U;
    assert(fabsf(Maze_Clearance(&wall).forward_m - 0.50f) < 0.001f);
    const NavPose pose = { center(12), center(12), 0.0f };
    Maze_Reset(&map, &matcher);
    const unsigned hit = 12U * MAZE_GRID_SIDE + 22U;
    Maze_UpdateMapWithInflation(&map, &wall, &pose, 0U);
    assert(map.occupancy[hit] == 1 && !map.inflated[hit]);
    Maze_UpdateMapWithInflation(&map, &wall, &pose, 0U);
    assert(map.occupancy[hit] == 3 && map.inflated[hit] && !map.inflated[hit + 1U]);
}

static void test_inflation_distances(void)
{
    const int walls[][2] = { {0, 0}, {29, 34}, {38, 35}, {79, 79} };
    const uint16_t radii[] = { 0U, 75U, 150U, 487U, 1500U, MAZE_INFLATION_FULL_MM };
    Maze_Reset(&map, &matcher);
    Maze_Inflate(&map, MAZE_INFLATION_FULL_MM);
    for (unsigned i = 0; i < MAZE_GRID_CELLS; ++i) assert(!map.inflated[i]);
    for (unsigned i = 0; i < sizeof(walls) / sizeof(walls[0]); ++i) {
        map.occupancy[walls[i][1] * MAZE_GRID_SIDE + walls[i][0]] = 3;
    }
    for (unsigned i = 0; i < sizeof(radii) / sizeof(radii[0]); ++i) {
        Maze_Inflate(&map, radii[i]);
        for (int y = 0; y < (int)MAZE_GRID_SIDE; ++y) {
            for (int x = 0; x < (int)MAZE_GRID_SIDE; ++x) {
                uint8_t expected = 0U;
                for (unsigned wall = 0; wall < sizeof(walls) / sizeof(walls[0]); ++wall) {
                    const int dx = (x - walls[wall][0]) * 50;
                    const int dy = (y - walls[wall][1]) * 50;
                    if (dx * dx + dy * dy <= radii[i] * radii[i]) expected = 1U;
                }
                assert(map.inflated[y * MAZE_GRID_SIDE + x] == expected);
            }
        }
    }
}

int main(void)
{
    test_frontier_and_return();
    test_occupied_wall();
    test_scan_and_icp();
    test_configurable_lattice();
    test_lattice_inflation_and_unknown();
    test_detour_from_between_lattice_points();
    test_lidar_noise_and_offset();
    test_inflation_distances();
    return 0;
}
