#include "maze.h"

#include <math.h>
#include <string.h>

#define SCAN_MAX_MM 4500U
#define SCAN_MIN_MM 80U
#define SCAN_ANGLE_RAD 0.03490658504f
/* RPLIDAR bins increase clockwise as viewed from above. Verify the front bin
 * with an obstacle straight ahead and adjust the offset for the mount. */
#define SCAN_ANGLE_SIGN (-1.0f)
#define SCAN_FORWARD_OFFSET_M 0.0f
#define SCAN_LEFT_OFFSET_M 0.0f
#define FOOTPRINT_HALF_WIDTH_M 0.145f
#define FINE_CELL_MM 50
#define GRID_COST_AXIS 10U
#define GRID_COST_DIAGONAL 14U
#define OCCUPIED 3
#define CELL_NONE UINT16_MAX
#define EXPLORE_MIN_DISTANCE 4U
#define ICP_GATE_M 0.20f
#define ICP_GATE_SQ (ICP_GATE_M * ICP_GATE_M)
#define ICP_MIN_PAIRS 18U

static float scan_angle(const MazeScan *scan, unsigned bin)
{
    return SCAN_ANGLE_SIGN * (float)bin * SCAN_ANGLE_RAD +
           Nav_DegreesToRadians(scan->yaw_cdeg / 100.0f);
}

static uint8_t similar_range(uint16_t range, uint16_t neighbor)
{
    const int difference = (int)range - (int)neighbor;
    const int tolerance = 70 + (int)range / 15;
    return neighbor != 0U && difference <= tolerance && difference >= -tolerance;
}

void Maze_FilterScan(const MazeScan *scan, const MazeScan *previous, MazeScan *filtered)
{
    const uint8_t previous_fresh = previous != NULL &&
        scan->stamp_ms - previous->stamp_ms <= 250U;
    *filtered = *scan;
    for (unsigned i = 0U; i < MAZE_SCAN_BINS; ++i) {
        const uint16_t range = scan->mm[i];
        if (range == 0U) continue;
        const unsigned left = (i + MAZE_SCAN_BINS - 1U) % MAZE_SCAN_BINS;
        const unsigned right = (i + 1U) % MAZE_SCAN_BINS;
        if (similar_range(range, scan->mm[left]) ||
            similar_range(range, scan->mm[right]) ||
            similar_range(range, scan->mm[(left + MAZE_SCAN_BINS - 1U) % MAZE_SCAN_BINS]) ||
            similar_range(range, scan->mm[(right + 1U) % MAZE_SCAN_BINS])) continue;
        /* A narrow obstacle can also be confirmed in the preceding revolution. */
        if (previous_fresh && (similar_range(range, previous->mm[i]) ||
                               similar_range(range, previous->mm[left]) ||
                               similar_range(range, previous->mm[right]))) continue;
        filtered->mm[i] = 0U;
    }
}

void Maze_ScanPoint(MazeScan *scan, uint16_t angle_q6, uint16_t distance_q2)
{
    const unsigned bin = ((angle_q6 + 64U) / 128U) % MAZE_SCAN_BINS;
    const uint16_t mm = (distance_q2 + 2U) / 4U;
    if (mm >= SCAN_MIN_MM && mm <= SCAN_MAX_MM &&
        (scan->mm[bin] == 0U || mm < scan->mm[bin])) {
        scan->mm[bin] = mm;
    }
}

MazeClearance Maze_Clearance(const MazeScan *scan)
{
    MazeClearance result = { .forward_m = (float)SCAN_MAX_MM / 1000.0f,
                             .nearest_m = (float)SCAN_MAX_MM / 1000.0f };
    for (unsigned i = 0U; i < MAZE_SCAN_BINS; ++i) {
        if (scan->mm[i] == 0U) {
            continue;
        }
        const float range = (float)scan->mm[i] / 1000.0f;
        const float angle = scan_angle(scan, i);
        const float x = range * cosf(angle) + SCAN_FORWARD_OFFSET_M;
        const float y = range * sinf(angle) + SCAN_LEFT_OFFSET_M;
        ++result.point_count;
        if (x >= fabsf(y)) {
            ++result.forward_count;
        } else if (-x >= fabsf(y)) {
            ++result.rear_count;
        } else if (y > 0.0f) {
            ++result.left_count;
        } else {
            ++result.right_count;
        }
        if (x > 0.0f && fabsf(y) < FOOTPRINT_HALF_WIDTH_M && x < result.forward_m) {
            result.forward_m = x;
        }
        const float center_range = sqrtf(x * x + y * y);
        if (center_range < result.nearest_m) {
            result.nearest_m = center_range;
        }
    }
    return result;
}

void Maze_Reset(MazeMap *map, MazeMatcher *matcher)
{
    memset(map->occupancy, 0, sizeof(map->occupancy));
    memset(map->inflated, 0, sizeof(map->inflated));
    memset(map->frontier_visited, 0, sizeof(map->frontier_visited));
    matcher->count = 0U;
}

uint8_t Maze_InArena(float x, float y)
{
    return (x >= 0.0f && x <= 3.5f && y >= 0.0f && y <= 3.5f) ? 1U : 0U;
}

static MazePoint scan_world(const MazeScan *scan, unsigned bin, const NavPose *pose)
{
    const float range = (float)scan->mm[bin] / 1000.0f;
    const float angle = pose->heading_rad + scan_angle(scan, bin);
    const float c = cosf(pose->heading_rad);
    const float s = sinf(pose->heading_rad);
    const MazePoint point = {
        pose->x_m + c * SCAN_FORWARD_OFFSET_M - s * SCAN_LEFT_OFFSET_M + cosf(angle) * range,
        pose->y_m + s * SCAN_FORWARD_OFFSET_M + c * SCAN_LEFT_OFFSET_M + sinf(angle) * range,
    };
    return point;
}

uint8_t Maze_MatchScan(MazeMatcher *matcher, const MazeScan *scan, NavPose *pose)
{
    MazePoint current[MAZE_SCAN_BINS / 2U];
    uint16_t count = 0U;
    for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; bin += 2U) {
        if (scan->mm[bin] != 0U && scan->mm[bin] <= 2500U) {
            current[count++] = scan_world(scan, bin, pose);
        }
    }
    if (count < ICP_MIN_PAIRS) {
        return 0U;
    }

    NavPose estimate = *pose;
    float first_mean = 0.0f;
    uint8_t accepted = 0U;
    /* Point-to-point ICP. Recompute correspondences after each rigid update. */
    for (unsigned iteration = 0U; iteration < 6U && matcher->count >= ICP_MIN_PAIRS;
         ++iteration) {
        uint16_t match[MAZE_SCAN_BINS / 2U];
        unsigned pairs = 0U;
        float x = 0.0f, y = 0.0f, u = 0.0f, v = 0.0f, error = 0.0f;
        for (unsigned i = 0U; i < count; ++i) {
            float best = ICP_GATE_SQ;
            match[i] = CELL_NONE;
            for (unsigned j = 0U; j < matcher->count; ++j) {
                const float dx = current[i].x_m - matcher->previous[j].x_m;
                const float dy = current[i].y_m - matcher->previous[j].y_m;
                const float d2 = dx * dx + dy * dy;
                if (d2 < best) {
                    best = d2;
                    match[i] = (uint16_t)j;
                }
            }
            if (match[i] != CELL_NONE) {
                ++pairs;
                x += current[i].x_m;
                y += current[i].y_m;
                u += matcher->previous[match[i]].x_m;
                v += matcher->previous[match[i]].y_m;
                error += best;
            }
        }
        if (pairs < ICP_MIN_PAIRS || pairs * 2U < count) {
            break;
        }
        const float mean = error / (float)pairs;
        if (iteration == 0U) {
            first_mean = mean;
        } else if (mean < 0.85f * first_mean && mean < 0.0081f &&
                   hypotf(estimate.x_m - pose->x_m, estimate.y_m - pose->y_m) <= 0.12f &&
                   fabsf(Nav_NormalizeRadians(estimate.heading_rad - pose->heading_rad)) <= 0.18f) {
            accepted = 1U;
            /* Keep the last correction supported by measured residuals. */
            break;
        }
        if (mean < 0.000004f) {
            break;
        }
        x /= (float)pairs;
        y /= (float)pairs;
        u /= (float)pairs;
        v /= (float)pairs;
        float dot = 0.0f, cross = 0.0f;
        float xx = 0.0f, yy = 0.0f, xy = 0.0f;
        for (unsigned i = 0U; i < count; ++i) {
            if (match[i] != CELL_NONE) {
                const float dx = current[i].x_m - x, dy = current[i].y_m - y;
                const float du = matcher->previous[match[i]].x_m - u;
                const float dv = matcher->previous[match[i]].y_m - v;
                dot += dx * du + dy * dv;
                cross += dx * dv - dy * du;
                xx += dx * dx;
                yy += dy * dy;
                xy += dx * dy;
            }
        }
        /* A single nearly straight wall cannot constrain both translations. */
        if (xx * yy - xy * xy < 0.006f * (xx + yy) * (xx + yy)) {
            break;
        }
        const float angle = atan2f(cross, dot);
        const float c = cosf(angle), s = sinf(angle);
        const float dx = estimate.x_m - x, dy = estimate.y_m - y;
        estimate.x_m = u + c * dx - s * dy;
        estimate.y_m = v + s * dx + c * dy;
        estimate.heading_rad = Nav_NormalizeRadians(estimate.heading_rad + angle);
        for (unsigned i = 0U; i < count; ++i) {
            const float px = current[i].x_m - x, py = current[i].y_m - y;
            current[i] = (MazePoint){ u + c * px - s * py, v + s * px + c * py };
        }
    }
    if (accepted) {
        *pose = estimate;
        memcpy(matcher->previous, current, count * sizeof(current[0]));
    } else {
        unsigned index = 0U;
        for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; bin += 2U) {
            if (scan->mm[bin] != 0U && scan->mm[bin] <= 2500U) {
                matcher->previous[index++] = scan_world(scan, bin, pose);
            }
        }
    }
    matcher->count = count;
    return accepted;
}

static int grid_coordinate(float meters)
{
    return (int)floorf((meters - MAZE_GRID_ORIGIN_M) / MAZE_CELL_M);
}

static uint16_t grid_cell(int x, int y)
{
    if (x < 0 || y < 0 || x >= (int)MAZE_GRID_SIDE || y >= (int)MAZE_GRID_SIDE) {
        return CELL_NONE;
    }
    return (uint16_t)(y * (int)MAZE_GRID_SIDE + x);
}

static uint16_t world_cell(float x, float y)
{
    return grid_cell(grid_coordinate(x), grid_coordinate(y));
}

static void trace(MazeMap *map, uint8_t *hits, int x, int y, int x2, int y2)
{
    const int dx = x2 >= x ? x2 - x : x - x2;
    const int dy = y2 >= y ? y2 - y : y - y2;
    const int sx = x2 >= x ? 1 : -1;
    const int sy = y2 >= y ? 1 : -1;
    int error = dx - dy;
    const uint8_t valid_end = grid_cell(x2, y2) != CELL_NONE;
    for (;;) {
        const uint16_t cell = grid_cell(x, y);
        if (cell == CELL_NONE) {
            return;
        }
        const int at_end = x == x2 && y == y2;
        int8_t *odds = &map->occupancy[cell];
        if (at_end && valid_end) {
            hits[cell / 8U] |= (uint8_t)(1U << (cell % 8U));
            return;
        }
        /* Preserve hit cells when a neighboring ray grazes the same wall. */
        if (*odds > -12 && (x - x2) * (x - x2) + (y - y2) * (y - y2) > 2) {
            --*odds;
        }
        const int twice_error = 2 * error;
        if (twice_error > -dy) {
            error -= dy;
            x += sx;
        }
        if (twice_error < dx) {
            error += dx;
            y += sy;
        }
    }
}

uint8_t Maze_ValidSettings(int32_t directions, int32_t step_mm, int32_t inflation_mm)
{
    return (directions == 4 || directions == 8) &&
           step_mm >= MAZE_STEP_MIN_MM && step_mm <= MAZE_STEP_MAX_MM &&
           inflation_mm >= 0;
}

void Maze_Inflate(MazeMap *map, uint16_t inflation_mm)
{
    /* Squared Euclidean distance transform: nearest wall in each row, then
       the lower envelope of the resulting parabolas along each column. */
    const int side = MAZE_GRID_SIDE;
    for (int y = 0; y < side; ++y) {
        int wall = -side;
        for (int x = 0; x < side; ++x) {
            const unsigned cell = (unsigned)(y * side + x);
            if (map->occupancy[cell] >= OCCUPIED) wall = x;
            map->distance[cell] = wall >= 0 ? (uint16_t)((x - wall) * (x - wall)) : CELL_NONE;
        }
        wall = side;
        for (int x = side - 1; x >= 0; --x) {
            const unsigned cell = (unsigned)(y * side + x);
            if (map->occupancy[cell] >= OCCUPIED) wall = x;
            const int d = (x - wall) * (x - wall);
            if (wall < side && d < map->distance[cell]) map->distance[cell] = (uint16_t)d;
        }
    }
    const uint32_t max_sq = (uint32_t)inflation_mm * inflation_mm / (FINE_CELL_MM * FINE_CELL_MM);
    for (int x = 0; x < side; ++x) {
        int16_t first_row[MAZE_GRID_SIDE];
        uint8_t site[MAZE_GRID_SIDE];
        int count = 0;
        for (int y = 0; y < side; ++y) {
            const unsigned d = map->distance[y * side + x];
            if (d == CELL_NONE) continue;
            int start = INT16_MIN;
            while (count > 0) {
                const int prev = site[count - 1];
                const int numerator = (int)d + y * y - map->distance[prev * side + x] - prev * prev;
                const int denom = 2 * (y - prev);
                start = numerator >= 0 ? (numerator + denom - 1) / denom : numerator / denom;
                if (start > first_row[count - 1]) break;
                --count;
            }
            site[count] = (uint8_t)y;
            first_row[count] = count == 0 ? INT16_MIN : (int16_t)start;
            ++count;
        }
        int candidate = 0;
        for (int y = 0; y < side; ++y) {
            while (candidate + 1 < count && first_row[candidate + 1] <= y) ++candidate;
            uint8_t inflated = 0U;
            if (count != 0) {
                const int row = site[candidate];
                const int dy = y - row;
                inflated = (uint32_t)(map->distance[row * side + x] + dy * dy) <= max_sq;
            }
            map->inflated[y * side + x] = inflated;
        }
    }
}

void Maze_UpdateMapWithInflation(MazeMap *map, const MazeScan *scan, const NavPose *pose,
                                 uint16_t inflation_mm)
{
    uint8_t hits[MAZE_GRID_CELLS / 8U] = {0};
    const float c = cosf(pose->heading_rad), s = sinf(pose->heading_rad);
    const int x = grid_coordinate(pose->x_m + c * SCAN_FORWARD_OFFSET_M - s * SCAN_LEFT_OFFSET_M);
    const int y = grid_coordinate(pose->y_m + s * SCAN_FORWARD_OFFSET_M + c * SCAN_LEFT_OFFSET_M);
    for (unsigned i = 0U; i < MAZE_SCAN_BINS; ++i) {
        if (scan->mm[i] != 0U) {
            const MazePoint hit = scan_world(scan, i, pose);
            trace(map, hits, x, y, grid_coordinate(hit.x_m), grid_coordinate(hit.y_m));
        }
    }
    for (unsigned cell = 0U; cell < MAZE_GRID_CELLS; ++cell) {
        if ((hits[cell / 8U] & (1U << (cell % 8U))) != 0U) {
            int8_t *odds = &map->occupancy[cell];
            if (*odds <= 0) *odds = 1;
            else if (*odds < 13) *odds += 2;
        }
    }
    Maze_Inflate(map, inflation_mm);
}

void Maze_UpdateMap(MazeMap *map, const MazeScan *scan, const NavPose *pose)
{
    Maze_UpdateMapWithInflation(map, scan, pose, MAZE_INFLATION_DEFAULT_MM);
}

static const int8_t neighbor_dx[] = { 1, 0, -1, 0, 1, -1, -1, 1 };
static const int8_t neighbor_dy[] = { 0, 1, 0, -1, 1, 1, -1, -1 };
static const uint8_t reverse_dir[] = { 2, 3, 0, 1, 6, 7, 4, 5 };

static uint16_t neighbor_of(uint16_t cell, unsigned direction)
{
    return grid_cell((int)(cell % MAZE_GRID_SIDE) + neighbor_dx[direction],
                     (int)(cell / MAZE_GRID_SIDE) + neighbor_dy[direction]);
}

static unsigned manhattan(uint16_t cell, uint16_t target)
{
    int dx = (int)(cell % MAZE_GRID_SIDE) - (int)(target % MAZE_GRID_SIDE);
    int dy = (int)(cell / MAZE_GRID_SIDE) - (int)(target / MAZE_GRID_SIDE);
    return (unsigned)((dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy));
}

static unsigned score(const MazeMap *map, uint16_t cell)
{
    if (map->lattice_directions != 0U) {
        const float dx = fabsf((float)(cell % MAZE_GRID_SIDE) - map->target_col);
        const float dy = fabsf((float)(cell / MAZE_GRID_SIDE) - map->target_row);
        const float diagonal = map->lattice_directions == 8U ? fminf(dx, dy) : 0.0f;
        return map->distance[cell] + (unsigned)(10.0f * (dx + dy) - 6.0f * diagonal);
    }
    return map->distance[cell] +
           (map->target == CELL_NONE ? 0U : manhattan(cell, map->target));
}

static void heap_set(MazeMap *map, uint16_t index, uint16_t cell)
{
    map->heap[index] = cell;
    map->heap_index[cell] = index;
}

static void heap_push_or_decrease(MazeMap *map, uint16_t cell)
{
    uint16_t index = map->heap_index[cell];
    if (index == CELL_NONE) {
        index = map->heap_count++;
    }
    const unsigned priority = score(map, cell);
    while (index > 0U) {
        const uint16_t parent = (index - 1U) / 2U;
        if (priority >= score(map, map->heap[parent])) {
            break;
        }
        heap_set(map, index, map->heap[parent]);
        index = parent;
    }
    heap_set(map, index, cell);
}

static uint16_t heap_pop(MazeMap *map)
{
    const uint16_t first = map->heap[0];
    const uint16_t last = map->heap[--map->heap_count];
    map->heap_index[first] = CELL_NONE;
    if (map->heap_count != 0U) {
        uint16_t index = 0U;
        while (2U * index + 1U < map->heap_count) {
            uint16_t child = 2U * index + 1U;
            if (child + 1U < map->heap_count &&
                score(map, map->heap[child + 1U]) < score(map, map->heap[child])) {
                ++child;
            }
            if (score(map, last) <= score(map, map->heap[child])) {
                break;
            }
            heap_set(map, index, map->heap[child]);
            index = child;
        }
        heap_set(map, index, last);
    }
    return first;
}

static uint8_t free_cell(const MazeMap *map, uint16_t cell)
{
    return cell != CELL_NONE && map->occupancy[cell] < 0 && !map->inflated[cell];
}

static uint8_t is_frontier(const MazeMap *map, uint16_t cell)
{
    if (map->distance[cell] < EXPLORE_MIN_DISTANCE ||
        (map->frontier_visited[cell / 8U] & (1U << (cell % 8U))) != 0U) {
        return 0U;
    }
    for (unsigned direction = 0U; direction < 4U; ++direction) {
        const uint16_t next = neighbor_of(cell, direction);
        if (next != CELL_NONE && map->occupancy[next] == 0 && !map->inflated[next]) {
            return 1U;
        }
    }
    return 0U;
}

static uint16_t search(MazeMap *map, uint16_t first, uint16_t goal)
{
    memset(map->distance, 0xFF, sizeof(map->distance));
    memset(map->heap_index, 0xFF, sizeof(map->heap_index));
    map->heap_count = 0U;
    map->target = goal;
    map->lattice_directions = 0U;
    map->distance[first] = 0U;
    heap_push_or_decrease(map, first);
    while (map->heap_count != 0U) {
        const uint16_t cell = heap_pop(map);
        if (cell == goal || (goal == CELL_NONE && is_frontier(map, cell))) {
            return cell;
        }
        const uint16_t distance = map->distance[cell] + 1U;
        for (unsigned direction = 0U; direction < 4U; ++direction) {
            const uint16_t next = neighbor_of(cell, direction);
            if (free_cell(map, next) && distance < map->distance[next]) {
                map->distance[next] = distance;
                map->predecessor[next] = (uint8_t)((direction + 2U) % 4U);
                heap_push_or_decrease(map, next);
            }
        }
    }
    return CELL_NONE;
}

static NavWaypoint at_cell(uint16_t cell)
{
    return (NavWaypoint){ MAZE_GRID_ORIGIN_M + ((float)(cell % MAZE_GRID_SIDE) + 0.5f) * MAZE_CELL_M,
                          MAZE_GRID_ORIGIN_M + ((float)(cell / MAZE_GRID_SIDE) + 0.5f) * MAZE_CELL_M,
                          0U };
}

uint32_t Maze_Plan(MazeMap *map, const NavPose *start, float goal_x, float goal_y,
                   uint8_t explore, NavWaypoint *path, uint32_t capacity)
{
    const uint16_t first = world_cell(start->x_m, start->y_m);
    const uint16_t goal = world_cell(goal_x, goal_y);
    if (first == CELL_NONE || goal == CELL_NONE || capacity == 0U) {
        return 0U;
    }
    uint16_t target = (first == goal || free_cell(map, goal)) ?
                      search(map, first, goal) : CELL_NONE;
    if (target == CELL_NONE && explore) {
        target = search(map, first, CELL_NONE);
    }
    if (target == CELL_NONE) {
        return 0U;
    }

    /* Reuse the empty open-set storage to hold the path in reverse order. */
    unsigned cells = 0U;
    for (uint16_t cursor = target; cursor != first;
         cursor = neighbor_of(cursor, map->predecessor[cursor])) {
        map->heap[cells++] = cursor;
    }
    uint32_t count = 0U;
    while (cells > 1U && count < capacity) {
        const uint16_t cell = map->heap[--cells];
        if (map->predecessor[cell] != map->predecessor[map->heap[cells - 1U]]) {
            path[count++] = at_cell(cell);
        }
    }
    if (count < capacity) {
        path[count] = target == goal ? (NavWaypoint){ goal_x, goal_y, 1U } : at_cell(target);
        ++count;
    }
    return count;
}

void Maze_MarkFrontier(MazeMap *map, float x, float y)
{
    const uint16_t cell = world_cell(x, y);
    if (cell != CELL_NONE) {
        map->frontier_visited[cell / 8U] |= (uint8_t)(1U << (cell % 8U));
    }
}

uint8_t Maze_WaypointBlocked(const MazeMap *map, const NavWaypoint *waypoint)
{
    return !free_cell(map, world_cell(waypoint->x_m, waypoint->y_m));
}

typedef enum { SEGMENT_OPEN, SEGMENT_UNKNOWN, SEGMENT_BLOCKED } SegmentState;

static SegmentState cell_state(const MazeMap *map, uint16_t cell)
{
    if (cell == CELL_NONE || map->inflated[cell]) {
        return SEGMENT_BLOCKED;
    }
    return map->occupancy[cell] < 0 ? SEGMENT_OPEN : SEGMENT_UNKNOWN;
}

static SegmentState segment_state(const MazeMap *map, NavWaypoint from, NavWaypoint to)
{
    const float dx = to.x_m - from.x_m, dy = to.y_m - from.y_m;
    const unsigned steps = (unsigned)ceilf(fmaxf(fabsf(dx), fabsf(dy)) / (MAZE_CELL_M * 0.4f));
    SegmentState state = SEGMENT_OPEN;
    int previous_x = grid_coordinate(from.x_m), previous_y = grid_coordinate(from.y_m);
    for (unsigned step = 1U; step <= steps; ++step) {
        const float progress = (float)step / (float)steps;
        const int x = grid_coordinate(from.x_m + progress * dx);
        const int y = grid_coordinate(from.y_m + progress * dy);
        SegmentState next = cell_state(map, grid_cell(x, y));
        if (x != previous_x && y != previous_y) {
            /* Include both squares at a diagonal crossing, even at a grid vertex. */
            const SegmentState a = cell_state(map, grid_cell(x, previous_y));
            const SegmentState b = cell_state(map, grid_cell(previous_x, y));
            if (a > next) next = a;
            if (b > next) next = b;
        }
        if (next == SEGMENT_BLOCKED) return next;
        if (next > state) state = next;
        previous_x = x;
        previous_y = y;
    }
    return state;
}

uint8_t Maze_SegmentBlocked(const MazeMap *map, const NavPose *start,
                            const NavWaypoint *waypoint)
{
    return segment_state(map, (NavWaypoint){ start->x_m, start->y_m, 0U }, *waypoint) ==
           SEGMENT_BLOCKED;
}

typedef struct {
    float x, y, step;
    unsigned cols, rows;
    uint8_t directions;
} LatticeGeometry;

typedef struct {
    NavWaypoint points[2];
    unsigned count;
} Connector;

static NavWaypoint lattice_point(const LatticeGeometry *grid, uint16_t node)
{
    return (NavWaypoint){ grid->x + grid->step * (float)(node % MAZE_GRID_SIDE),
                          grid->y + grid->step * (float)(node / MAZE_GRID_SIDE), 0U };
}

static uint8_t lattice_contains(const LatticeGeometry *grid, uint16_t node)
{
    return node != CELL_NONE && node % MAZE_GRID_SIDE < grid->cols &&
           node / MAZE_GRID_SIDE < grid->rows;
}

static uint8_t visited_point(const MazeMap *map, NavWaypoint point)
{
    const uint16_t cell = world_cell(point.x_m, point.y_m);
    return cell == CELL_NONE || (map->frontier_visited[cell / 8U] & (1U << (cell % 8U)));
}

uint8_t Maze_PlanDetour(const MazeMap *map, const MazeSettings *settings, const NavPose *start,
                       float blocked_heading, float goal_x, float goal_y, NavWaypoint *out)
{
    if (!Maze_ValidSettings(settings->directions, settings->step_mm, settings->inflation_mm) ||
        !Maze_InArena(start->x_m, start->y_m) || !isfinite(blocked_heading)) return 0U;
    const NavWaypoint from = { start->x_m, start->y_m, 0U };
    const float limit = fminf(0.70f, settings->step_mm / 1000.0f);
    const float minimum = fminf(0.15f, limit);
    const float blocked_sector = Nav_DegreesToRadians(180.0f / settings->directions);
    const unsigned steps = (unsigned)ceilf(limit / MAZE_CELL_M);
    float best_cost = INFINITY;
    for (unsigned dir = 0U; dir < settings->directions; ++dir) {
        const float dx = (float)neighbor_dx[dir], dy = (float)neighbor_dy[dir];
        const float turn = fabsf(Nav_NormalizeRadians(atan2f(dy, dx) - blocked_heading));
        if (turn <= blocked_sector) continue;
        const float unit = dir < 4U ? 1.0f : 0.70710678118f;
        for (unsigned i = 1U; i <= steps; ++i) {
            const float travel = limit * (float)i / (float)steps;
            const NavWaypoint to = { from.x_m + unit * dx * travel,
                                     from.y_m + unit * dy * travel, 0U };
            if (!Maze_InArena(to.x_m, to.y_m) || segment_state(map, from, to) != SEGMENT_OPEN) break;
            if (travel + 0.001f < minimum || visited_point(map, to)) continue;
            const float cost = hypotf(goal_x - to.x_m, goal_y - to.y_m) - 0.35f * travel;
            if (cost < best_cost) {
                best_cost = cost;
                *out = to;
            }
        }
    }
    return isfinite(best_cost);
}

/* Join an off-lattice pose using the selected headings. The final point is exact. */
static uint8_t connect_points(const MazeMap *map, const LatticeGeometry *grid,
                              NavWaypoint from, NavWaypoint to, Connector *result)
{
    const float dx = to.x_m - from.x_m, dy = to.y_m - from.y_m;
    const float ax = fabsf(dx), ay = fabsf(dy);
    result->count = 0U;
    if (fmaxf(ax, ay) > grid->step + 0.001f) return 0U;
    if (fmaxf(ax, ay) < 0.001f) return 1U;

    const float diagonal = grid->directions == 8U ? fminf(ax, ay) : 0.0f;
    const NavWaypoint bends[] = {
        { from.x_m + copysignf(diagonal, dx), from.y_m + copysignf(diagonal, dy), 0U },
        { to.x_m - copysignf(diagonal, dx), to.y_m - copysignf(diagonal, dy), 0U },
        { to.x_m, from.y_m, 0U },
        { from.x_m, to.y_m, 0U }
    };
    const unsigned first = diagonal > 0.001f ? 0U : 2U;
    for (unsigned i = first; i < 4U; ++i) {
        const NavWaypoint bend = bends[i];
        if (segment_state(map, from, bend) != SEGMENT_OPEN ||
            segment_state(map, bend, to) != SEGMENT_OPEN) continue;
        if (fmaxf(fabsf(bend.x_m - from.x_m), fabsf(bend.y_m - from.y_m)) > 0.001f &&
            fmaxf(fabsf(bend.x_m - to.x_m), fabsf(bend.y_m - to.y_m)) > 0.001f) {
            result->points[result->count++] = bend;
        }
        result->points[result->count++] = to;
        return 1U;
    }
    return 0U;
}

static unsigned connector_cost(const LatticeGeometry *grid, NavWaypoint from,
                                const Connector *connector)
{
    float length = 0.0f;
    for (unsigned i = 0U; i < connector->count; ++i) {
        const NavWaypoint to = connector->points[i];
        const float dx = fabsf(to.x_m - from.x_m), dy = fabsf(to.y_m - from.y_m);
        const float diagonal = fminf(dx, dy);
        length += 10.0f * (dx + dy) - 6.0f * diagonal;
        from = to;
    }
    return (unsigned)ceilf(length / grid->step);
}

static uint16_t lattice_search(MazeMap *map, const LatticeGeometry *grid, uint16_t first,
                               NavWaypoint goal, uint8_t frontier, Connector *finish)
{
    memset(map->distance, 0xFF, sizeof(map->distance));
    memset(map->heap_index, 0xFF, sizeof(map->heap_index));
    map->heap_count = 0U;
    map->target = CELL_NONE;
    map->lattice_directions = frontier ? 0U : grid->directions;
    map->target_col = (goal.x_m - grid->x) / grid->step;
    map->target_row = (goal.y_m - grid->y) / grid->step;
    map->distance[first] = 0U;
    heap_push_or_decrease(map, first);
    uint16_t best = CELL_NONE;
    unsigned best_cost = UINT16_MAX;
    while (map->heap_count != 0U) {
        const uint16_t cell = heap_pop(map);
        if (score(map, cell) >= best_cost) break;
        const NavWaypoint point = lattice_point(grid, cell);
        if (!frontier) {
            Connector candidate;
            if (connect_points(map, grid, point, goal, &candidate)) {
                const unsigned cost = map->distance[cell] + connector_cost(grid, point, &candidate);
                if (cost < best_cost) {
                    best_cost = cost;
                    best = cell;
                    *finish = candidate;
                }
            }
        }

        uint8_t has_unknown = 0U;
        for (unsigned direction = 0U; direction < grid->directions; ++direction) {
            const uint16_t next = neighbor_of(cell, direction);
            if (!lattice_contains(grid, next)) continue;
            const SegmentState state = segment_state(map, point, lattice_point(grid, next));
            if (state == SEGMENT_UNKNOWN) has_unknown = 1U;
            const unsigned distance = map->distance[cell] +
                (direction < 4U ? GRID_COST_AXIS : GRID_COST_DIAGONAL);
            if (state == SEGMENT_OPEN && distance < map->distance[next]) {
                map->distance[next] = (uint16_t)distance;
                map->predecessor[next] = reverse_dir[direction];
                heap_push_or_decrease(map, next);
            }
        }
        if (frontier && cell != first && has_unknown && !visited_point(map, point)) return cell;
    }
    return best;
}

static uint32_t probe_frontier(const MazeMap *map, const LatticeGeometry *grid,
                               NavWaypoint from, NavWaypoint goal, NavWaypoint *out)
{
    float best_cost = INFINITY;
    /* A short, known free approach can expose the rest of an unknown corridor. */
    for (unsigned dir = 0U; dir < grid->directions; ++dir) {
        NavWaypoint furthest = from;
        for (float step = MAZE_CELL_M; step <= grid->step + 0.001f; step += MAZE_CELL_M) {
            const NavWaypoint next = { from.x_m + step * neighbor_dx[dir],
                                       from.y_m + step * neighbor_dy[dir], 0U };
            if (!Maze_InArena(next.x_m, next.y_m)) break;
            const SegmentState state = segment_state(map, from, next);
            if (state != SEGMENT_OPEN) {
                const float distance = hypotf(furthest.x_m - from.x_m, furthest.y_m - from.y_m);
                const float cost = hypotf(goal.x_m - furthest.x_m, goal.y_m - furthest.y_m);
                if (state == SEGMENT_UNKNOWN && distance >= 0.095f &&
                    cost < best_cost && !visited_point(map, furthest)) {
                    best_cost = cost;
                    *out = furthest;
                }
                break;
            }
            furthest = next;
        }
    }
    return isfinite(best_cost) ? 1U : 0U;
}

uint32_t Maze_PlanLattice(MazeMap *map, const MazeLattice *lattice, const NavPose *start,
                          float goal_x, float goal_y, uint8_t explore,
                          NavWaypoint *path, uint32_t capacity, uint8_t *frontier)
{
    *frontier = 0U;
    const MazeSettings settings = lattice->settings;
    if (!Maze_ValidSettings(settings.directions, settings.step_mm, settings.inflation_mm) ||
        !Maze_InArena(goal_x, goal_y) || !isfinite(start->x_m) || !isfinite(start->y_m) ||
        capacity == 0U) return 0U;

    const int origin_x = lattice->anchor_x_mm % settings.step_mm;
    const int origin_y = lattice->anchor_y_mm % settings.step_mm;
    const LatticeGeometry grid = {
        (float)origin_x / 1000.0f, (float)origin_y / 1000.0f,
        (float)settings.step_mm / 1000.0f,
        (unsigned)((MAZE_ARENA_MM - origin_x) / settings.step_mm + 1),
        (unsigned)((MAZE_ARENA_MM - origin_y) / settings.step_mm + 1),
        settings.directions
    };
    const NavWaypoint from = { start->x_m, start->y_m, 0U };
    const NavWaypoint goal = { goal_x, goal_y, 1U };
    if (hypotf(goal_x - from.x_m, goal_y - from.y_m) <= 0.025f) {
        path[0] = goal;
        return 1U;
    }
    const int col = (int)lroundf((from.x_m - grid.x) / grid.step);
    const int row = (int)lroundf((from.y_m - grid.y) / grid.step);
    uint16_t first = CELL_NONE;
    Connector entrance = {0};
    float nearest = INFINITY;
    for (int y = row - 1; y <= row + 1; ++y) {
        for (int x = col - 1; x <= col + 1; ++x) {
            const uint16_t node = grid_cell(x, y);
            if (!lattice_contains(&grid, node)) continue;
            const NavWaypoint point = lattice_point(&grid, node);
            const float distance = hypotf(point.x_m - from.x_m, point.y_m - from.y_m);
            if (distance >= nearest) continue;
            Connector candidate = {0};
            if (distance <= 0.035f || connect_points(map, &grid, from, point, &candidate)) {
                first = node;
                nearest = distance;
                entrance = candidate;
            }
        }
    }
    Connector finish = {0};
    uint16_t target = CELL_NONE;
    if (first != CELL_NONE) {
        target = lattice_search(map, &grid, first, goal, 0U, &finish);
        if (target == CELL_NONE && explore) {
            target = lattice_search(map, &grid, first, goal, 1U, &finish);
            *frontier = target != CELL_NONE;
        }
    }
    if (target == CELL_NONE) {
        const uint32_t count = explore ? probe_frontier(map, &grid, from, goal, path) : 0U;
        *frontier = count != 0U;
        return count;
    }

    unsigned cells = 0U;
    for (uint16_t cursor = target; cursor != first;
         cursor = neighbor_of(cursor, map->predecessor[cursor])) {
        map->heap[cells++] = cursor;
    }
    uint32_t count = 0U;
    for (unsigned i = 0U; i < entrance.count && count < capacity; ++i) {
        path[count++] = entrance.points[i];
    }
    while (cells != 0U && count < capacity) {
        path[count++] = lattice_point(&grid, map->heap[--cells]);
    }
    for (unsigned i = 0U; i < finish.count && count < capacity; ++i) {
        path[count++] = finish.points[i];
    }
    if (cells != 0U) {
        *frontier = 0U;
        return count;
    }
    if (count == 0U && !*frontier && finish.count == 0U &&
        segment_state(map, from, goal) == SEGMENT_OPEN) {
        path[count++] = goal;
    }
    if (count != 0U && !*frontier && !path[count - 1U].terminal) {
        /* An exactly coincident lattice goal needs no connector segment. */
        NavWaypoint *last = &path[count - 1U];
        if (hypotf(last->x_m - goal_x, last->y_m - goal_y) < 0.002f) *last = goal;
    }
    return count;
}
