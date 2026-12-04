#include "maze.h"

#include <math.h>
#include <string.h>

#define SCAN_MAX_MM 4500U
#define SCAN_MIN_MM MAZE_SELF_MASK_MM
#define SCAN_ANGLE_RAD 0.03490658504f
/* RPLIDAR bins increase clockwise as viewed from above. Verify the front bin
 * with an obstacle straight ahead and adjust the offset for the mount. */
#define SCAN_ANGLE_SIGN (-1.0f)
#define SCAN_FORWARD_OFFSET_M 0.0f
#define SCAN_LEFT_OFFSET_M 0.0f
#define FOOTPRINT_HALF_WIDTH_M 0.145f
#define GRID_COST_AXIS 10U
#define GRID_COST_DIAGONAL 14U
#define OCCUPIED 3
#define CELL_NONE UINT16_MAX
#define ICP_GATE_SQ (0.20f * 0.20f)
#define ICP_MIN_PAIRS 18U

static float scan_angle(int16_t yaw_cdeg, unsigned bin)
{
    return SCAN_ANGLE_SIGN * (float)bin * SCAN_ANGLE_RAD +
           Nav_DegreesToRadians(yaw_cdeg / 100.0f);
}

static void set_bit(uint8_t *bits, unsigned cell)
{
    bits[cell / 8U] |= (uint8_t)(1U << (cell % 8U));
}

static uint8_t test_bit(const uint8_t *bits, unsigned cell)
{
    return (bits[cell / 8U] & (1U << (cell % 8U))) != 0U;
}

static unsigned range_gap(uint16_t a, uint16_t b)
{
    return a >= b ? (unsigned)(a - b) : (unsigned)(b - a);
}

void Maze_FilterScan(const MazeScan *scan, MazeScan *filtered)
{
    /* Defer writes so callers can filter in place without copying a scan to the stack. */
    uint8_t removed[(MAZE_SCAN_BINS + 7U) / 8U] = {0};
    for (unsigned i = 0U; i < MAZE_SCAN_BINS; ++i) {
        const uint16_t range = scan->mm[i];
        if (range == 0U) continue;
        uint16_t left = 0U, right = 0U;
        uint8_t continuous = 0U;
        for (unsigned offset = 1U; offset <= 2U; ++offset) {
            const uint16_t a = scan->mm[(i + MAZE_SCAN_BINS - offset) % MAZE_SCAN_BINS];
            const uint16_t b = scan->mm[(i + offset) % MAZE_SCAN_BINS];
            const unsigned tolerance = 120U + (unsigned)range * offset / 5U;
            if ((a && range_gap(a, range) <= tolerance) ||
                (b && range_gap(b, range) <= tolerance)) continuous = 1U;
            if (!left) left = a;
            if (!right) right = b;
        }
        if (continuous) continue;
        /* A sparse near return can be a slender obstacle. Remove it only when
           agreeing background returns bracket a large discontinuity. */
        if (range > 1200U ||
            (left > range && right > range && range_gap(left, range) > 300U &&
             range_gap(right, range) > 300U && range_gap(left, right) <= 180U)) {
            set_bit(removed, i);
        }
    }
    *filtered = *scan;
    for (unsigned i = 0U; i < MAZE_SCAN_BINS; ++i) {
        if (test_bit(removed, i)) filtered->mm[i] = 0U;
    }
}

uint8_t Maze_CellInflated(const MazeMap *map, unsigned cell)
{
    return cell < MAZE_GRID_CELLS && test_bit(map->inflated, cell);
}

enum {
    SELF_ECHO_MAX_MM = 140,
    SELF_ECHO_OUTLINE_MM = 160,
    SELF_ECHO_BACKGROUND_MM = 220,
    SELF_ECHO_APPROACH_LOW_MM = 150,
    SELF_ECHO_APPROACH_HIGH_MM = 260,
    SELF_ECHO_TOLERANCE_MM = 12,
    SELF_ECHO_CLOSER_MM = 6,
    SELF_ECHO_MAX_WIDTH = 10,
    SELF_ECHO_MAX_GAP_MS = 250,
    SELF_ECHO_FRAMES = 3,
    SELF_ECHO_COUNT_MASK = 3,
    SELF_ECHO_PROVEN = 1U << 2,
    SELF_ECHO_APPROACHING = 1U << 3,
    SELF_ECHO_PREVIOUS_APPROACH = 1U << 4,
    SELF_ECHO_PREVIOUS_NEAR = 1U << 5
};

static unsigned echo_bin(int bin)
{
    return (unsigned)(bin + (int)MAZE_SCAN_BINS) % MAZE_SCAN_BINS;
}

static uint8_t echo_near(uint16_t range)
{
    return range != 0U && range >= SCAN_MIN_MM && range <= SELF_ECHO_MAX_MM;
}

static void echo_forget(MazeSelfEchoBin *bin)
{
    bin->state &= (uint8_t)~(SELF_ECHO_PROVEN | SELF_ECHO_COUNT_MASK);
}

static uint8_t echo_open_flank(const MazeScan *raw, int edge, int direction, uint8_t *outline)
{
    uint8_t far = 0U, other = 0U;
    *outline = 0U;
    for (int i = 1; i <= 2; ++i) {
        const uint16_t range = raw->mm[echo_bin(edge + direction * i)];
        if (range == 0U || range < SCAN_MIN_MM) continue;
        if (range > SELF_ECHO_BACKGROUND_MM) far = 1U;
        else other = 1U;
        if (range <= SELF_ECHO_OUTLINE_MM) *outline = 1U;
    }
    return far && !other;
}

static uint8_t echo_moved(const MazeSelfEchoBin *track, int x, int y, int heading, unsigned bin)
{
    const int dx = x - track->anchor_x_mm, dy = y - track->anchor_y_mm;
    int angle = heading - track->anchor_heading_mrad;
    if (angle < 0) angle = -angle;
    if (angle > 3142) angle = 6283 - angle;
    /* Check the components first so even a large odometry jump cannot overflow a square. */
    if (angle < 200 && dx > -40 && dx < 40 && dy > -40 && dy < 40 && dx * dx + dy * dy < 1600)
        return 0U;

    /* A turn about the reflecting point itself is consistent with a stationary obstacle. */
    const float previous = scan_angle(0, bin) + track->anchor_heading_mrad * 0.001f;
    const float current = scan_angle(0, bin) + heading * 0.001f;
    const float ex = dx + track->reference_mm * (cosf(current) - cosf(previous));
    const float ey = dy + track->reference_mm * (sinf(current) - sinf(previous));
    return ex * ex + ey * ey >= SELF_ECHO_TOLERANCE_MM * SELF_ECHO_TOLERANCE_MM;
}

void Maze_SuppressSelfEcho(const MazeScan *raw, const NavPose *odometry, uint32_t session,
                           MazeSelfEchoHistory *history, MazeScan *filtered)
{
    if (history->session != session || history->yaw_cdeg != filtered->yaw_cdeg) {
        memset(history, 0, sizeof(*history));
        history->session = session;
        history->yaw_cdeg = filtered->yaw_cdeg;
    }
    const uint32_t elapsed = raw->stamp_ms - history->stamp_ms;
    if (history->has_stamp && elapsed == 0U) return;
    const uint8_t fresh = history->has_stamp && elapsed <= SELF_ECHO_MAX_GAP_MS;
    const uint8_t valid_pose = isfinite(odometry->heading_rad) &&
        fabsf(odometry->x_m) <= 32.0f && fabsf(odometry->y_m) <= 32.0f &&
        fabsf(odometry->heading_rad) <= 3.142f;
    const int x = valid_pose ? (int)lroundf(odometry->x_m * 1000.0f) : 0;
    const int y = valid_pose ? (int)lroundf(odometry->y_m * 1000.0f) : 0;
    const int heading = valid_pose ? (int)lroundf(odometry->heading_rad * 1000.0f) : 0;
    history->stamp_ms = raw->stamp_ms;
    history->has_stamp = 1U;

    unsigned gap = MAZE_SCAN_BINS;
    for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; ++bin) {
        MazeSelfEchoBin *track = &history->bins[bin];
        const uint16_t range = raw->mm[bin];
        if (range > SELF_ECHO_APPROACH_HIGH_MM) track->state &= (uint8_t)~SELF_ECHO_APPROACHING;
        if (echo_near(range)) {
            /* A nearer return can occlude a learned reflector even inside its match band. */
            if ((fresh && (track->state & SELF_ECHO_PREVIOUS_APPROACH)) ||
                ((track->state & SELF_ECHO_PROVEN) && range + SELF_ECHO_CLOSER_MM <= track->reference_mm)) {
                track->state |= SELF_ECHO_APPROACHING;
            }
            if (track->state & SELF_ECHO_APPROACHING) filtered->mm[bin] = range;
        } else {
            gap = bin;
            echo_forget(track);
        }
        if (!fresh || !valid_pose || (track->state & SELF_ECHO_APPROACHING)) echo_forget(track);
        track->state &= (uint8_t)~SELF_ECHO_PREVIOUS_APPROACH;
        if (range >= SELF_ECHO_APPROACH_LOW_MM && range <= SELF_ECHO_APPROACH_HIGH_MM)
            track->state |= SELF_ECHO_PREVIOUS_APPROACH;
    }

    /* Begin at a gap so a narrow cluster crossing zero degrees is handled as one. */
    if (gap == MAZE_SCAN_BINS) {
        for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; ++bin) echo_forget(&history->bins[bin]);
    } else {
        for (int offset = 1; offset < (int)MAZE_SCAN_BINS;) {
            const int first = (int)gap + offset;
            if (!echo_near(raw->mm[echo_bin(first)])) {
                ++offset;
                continue;
            }
            int width = 1;
            while (echo_near(raw->mm[echo_bin(first + width)])) ++width;
            offset += width;

            const int last = first + width - 1;
            uint8_t left_outline, right_outline;
            const uint8_t left_open = echo_open_flank(raw, first, -1, &left_outline);
            const uint8_t right_open = echo_open_flank(raw, last, 1, &right_outline);
            const uint8_t overlap = left_outline && right_outline;
            const uint8_t narrowed = fresh &&
                ((history->bins[echo_bin(first - 1)].state | history->bins[echo_bin(last + 1)].state) &
                 SELF_ECHO_PREVIOUS_NEAR);
            uint8_t eligible = valid_pose && width >= 2 && width <= SELF_ECHO_MAX_WIDTH &&
                               left_open && right_open && !narrowed;
            for (int i = first; i <= last; ++i) {
                if (history->bins[echo_bin(i)].state & SELF_ECHO_APPROACHING) eligible = 0U;
            }
            uint8_t proven = eligible;
            for (int i = first; i <= last; ++i) {
                const unsigned bin = echo_bin(i);
                const uint16_t range = raw->mm[bin];
                MazeSelfEchoBin *track = &history->bins[bin];
                if (!eligible) {
                    echo_forget(track);
                    if (overlap) filtered->mm[bin] = range;
                    continue;
                }
                unsigned frames = track->state & SELF_ECHO_COUNT_MASK;
                if (frames == 0U || range_gap(range, track->reference_mm) > SELF_ECHO_TOLERANCE_MM) {
                    echo_forget(track);
                    track->anchor_x_mm = (int16_t)x;
                    track->anchor_y_mm = (int16_t)y;
                    track->anchor_heading_mrad = (int16_t)heading;
                    track->reference_mm = (uint8_t)range;
                    frames = 0U;
                }
                if (frames < SELF_ECHO_FRAMES) ++frames;
                track->state = (uint8_t)((track->state & ~SELF_ECHO_COUNT_MASK) | frames);
                if (frames >= SELF_ECHO_FRAMES && !(track->state & SELF_ECHO_PROVEN) &&
                    echo_moved(track, x, y, heading, bin)) track->state |= SELF_ECHO_PROVEN;
                if (!(track->state & SELF_ECHO_PROVEN)) proven = 0U;
            }
            if (proven) {
                for (int i = first; i <= last; ++i) filtered->mm[echo_bin(i)] = 0U;
            } else if (overlap) {
                /* Keep the flanks of a real contour, including any isolated raw edge. */
                for (int i = 1; i <= 2; ++i) {
                    const unsigned left = echo_bin(first - i), right = echo_bin(last + i);
                    if (raw->mm[left] >= SCAN_MIN_MM && raw->mm[left] <= SELF_ECHO_OUTLINE_MM)
                        filtered->mm[left] = raw->mm[left];
                    if (raw->mm[right] >= SCAN_MIN_MM && raw->mm[right] <= SELF_ECHO_OUTLINE_MM)
                        filtered->mm[right] = raw->mm[right];
                }
            }
        }
    }
    for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; ++bin) {
        history->bins[bin].state &= (uint8_t)~SELF_ECHO_PREVIOUS_NEAR;
        if (echo_near(raw->mm[bin])) history->bins[bin].state |= SELF_ECHO_PREVIOUS_NEAR;
    }
}

void Maze_ScanPoint(MazeScan *scan, uint16_t angle_q6, uint16_t distance_q2)
{
    const unsigned bin = ((angle_q6 + 64U) / 128U) % MAZE_SCAN_BINS;
    const uint16_t mm = (distance_q2 + 2U) / 4U;
    if (distance_q2 >= SCAN_MIN_MM * 4U && mm <= SCAN_MAX_MM &&
        (scan->mm[bin] == 0U || mm < scan->mm[bin])) {
        scan->mm[bin] = mm;
    }
}

MazeClearance Maze_ClearanceAtYaw(const MazeScan *scan, int16_t yaw_cdeg)
{
    MazeClearance result = { .forward_m = (float)SCAN_MAX_MM / 1000.0f,
                             .nearest_m = (float)SCAN_MAX_MM / 1000.0f,
                             .nose_m = (float)SCAN_MAX_MM / 1000.0f };
    for (unsigned i = 0U; i < MAZE_SCAN_BINS; ++i) {
        if (scan->mm[i] == 0U) {
            continue;
        }
        const float range = (float)scan->mm[i] / 1000.0f;
        const float angle = scan_angle(yaw_cdeg, i);
        const float x = range * cosf(angle) + SCAN_FORWARD_OFFSET_M;
        const float y = range * sinf(angle) + SCAN_LEFT_OFFSET_M;
        ++result.point_count;
        if (x >= fabsf(y)) {
            ++result.forward_count;
            if (fabsf(y) <= 0.26794919f * x) {
                ++result.ahead_count;
                result.nose_m = fminf(result.nose_m, x);
            }
        } else if (-x >= fabsf(y)) {
            ++result.rear_count;
        } else if (y > 0.0f) {
            ++result.left_count;
            result.left_m += fminf(0.70f, range);
        } else {
            ++result.right_count;
            result.right_m += fminf(0.70f, range);
        }
        if (x > 0.0f && fabsf(y) < FOOTPRINT_HALF_WIDTH_M && x < result.forward_m) {
            result.forward_m = x;
        }
        const float center_range = sqrtf(x * x + y * y);
        if (center_range < result.nearest_m) {
            result.nearest_m = center_range;
        }
    }
    if (result.left_count) result.left_m /= result.left_count;
    if (result.right_count) result.right_m /= result.right_count;
    return result;
}

MazeClearance Maze_Clearance(const MazeScan *scan)
{
    return Maze_ClearanceAtYaw(scan, scan->yaw_cdeg);
}

void Maze_Reset(MazeMap *map, MazeMatcher *matcher)
{
    memset(map->occupancy, 0, sizeof(map->occupancy));
    memset(map->inflated, 0, sizeof(map->inflated));
    memset(map->wall_dist_cm, UINT8_MAX, sizeof(map->wall_dist_cm));
    matcher->count = 0U;
}

uint8_t Maze_InArena(float x, float y)
{
    return (x >= 0.0f && x <= 3.5f && y >= 0.0f && y <= 3.5f) ? 1U : 0U;
}

uint8_t Maze_PoseWithinArena(const NavPose *pose)
{
    const float margin = 0.10f;
    const float limit = MAZE_ARENA_MM / 1000.0f + margin;
    return pose->x_m >= -margin && pose->x_m <= limit &&
           pose->y_m >= -margin && pose->y_m <= limit;
}

static MazePoint scan_world(const MazeScan *scan, unsigned bin, const NavPose *pose)
{
    const float range = (float)scan->mm[bin] / 1000.0f;
    const float angle = pose->heading_rad + scan_angle(scan->yaw_cdeg, bin);
    const float c = cosf(pose->heading_rad);
    const float s = sinf(pose->heading_rad);
    const MazePoint point = {
        pose->x_m + c * SCAN_FORWARD_OFFSET_M - s * SCAN_LEFT_OFFSET_M + cosf(angle) * range,
        pose->y_m + s * SCAN_FORWARD_OFFSET_M + c * SCAN_LEFT_OFFSET_M + sinf(angle) * range,
    };
    return point;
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


typedef struct {
    float xx, xy, yy;
    float xw, yw, ww;
    float bx, by, bw;
    float squared_error;
    unsigned count;
} IcpSystem;

static float cell_center(int index)
{
    return MAZE_GRID_ORIGIN_M + (index + 0.5f) * MAZE_CELL_M;
}

static uint8_t occupied_at(const MazeMap *map, int x, int y)
{
    const uint16_t cell = grid_cell(x, y);
    return cell != CELL_NONE && map->occupancy[cell] >= OCCUPIED;
}

/* A local occupied-cell fit rejects intersections and supplies a wall normal. */
static uint8_t occupied_normal(const MazeMap *map, int col, int row, MazePoint *center, MazePoint *normal)
{
    int count = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            if (!occupied_at(map, col + x, row + y)) continue;
            ++count;
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
            syy += y * y;
        }
    }
    if (count < 3) return 0U;
    const float xx = (float)(sxx * count - sx * sx);
    const float yy = (float)(syy * count - sy * sy);
    const float xy = (float)(sxy * count - sx * sy);
    const float diff = xx - yy;
    const float gap = sqrtf(diff * diff + 4.0f * xy * xy);
    if (xx + yy - gap > 0.40f * (xx + yy + gap) || gap < 1.0f) return 0U;
    const float tx = diff >= 0.0f ? gap + diff : 2.0f * xy;
    const float ty = diff >= 0.0f ? 2.0f * xy : gap - diff;
    const float length = sqrtf(tx * tx + ty * ty);
    *normal = (MazePoint){ -ty / length, tx / length };
    *center = (MazePoint){ cell_center(col) + MAZE_CELL_M * sx / count,
                           cell_center(row) + MAZE_CELL_M * sy / count };
    return 1U;
}

static uint8_t nearest_wall(const MazeMap *map, float x, float y, int *col, int *row)
{
    const int ix = grid_coordinate(x), iy = grid_coordinate(y);
    const int last = (int)MAZE_GRID_SIDE - 1;
    const int min_x = ix < 4 ? 0 : ix - 4, max_x = ix > last - 4 ? last : ix + 4;
    const int min_y = iy < 4 ? 0 : iy - 4, max_y = iy > last - 4 ? last : iy + 4;
    float best = ICP_GATE_SQ;
    uint8_t found = 0U;
    for (int cy = min_y; cy <= max_y; ++cy) {
        const float dy = cell_center(cy) - y;
        const float dy_sq = dy * dy;
        if (dy_sq >= best) continue;
        const int8_t *line = &map->occupancy[cy * MAZE_GRID_SIDE];
        for (int cx = min_x; cx <= max_x; ++cx) {
            if (line[cx] < OCCUPIED) continue;
            const float dx = cell_center(cx) - x;
            const float sq = dx * dx + dy_sq;
            if (sq < best) {
                best = sq;
                *col = cx;
                *row = cy;
                found = 1U;
            }
        }
    }
    return found;
}

static IcpSystem match_scan(const MazeMap *map, const MazeMatcher *matcher, const NavPose *pose)
{
    IcpSystem sys = {0};
    const float c = cosf(pose->heading_rad), s = sinf(pose->heading_rad);
    for (unsigned i = 0U; i < matcher->count; ++i) {
        const MazePoint p = matcher->points[i];
        const float rx = c * p.x_m - s * p.y_m, ry = s * p.x_m + c * p.y_m;
        const float x = pose->x_m + rx, y = pose->y_m + ry;
        int col, row;
        MazePoint center, normal;
        if (!nearest_wall(map, x, y, &col, &row) ||
            !occupied_normal(map, col, row, &center, &normal)) continue;
        const float nx = normal.x_m, ny = normal.y_m;
        const float residual = nx * (center.x_m - x) + ny * (center.y_m - y);
        const float yaw_term = ny * rx - nx * ry;
        sys.xx += nx * nx;
        sys.xy += nx * ny;
        sys.yy += ny * ny;
        sys.xw += nx * yaw_term;
        sys.yw += ny * yaw_term;
        sys.ww += yaw_term * yaw_term;
        sys.bx += nx * residual;
        sys.by += ny * residual;
        sys.bw += yaw_term * residual;
        sys.squared_error += residual * residual;
        ++sys.count;
    }
    return sys;
}

/* The information matrix is the sum of outer products of the wall normals. */
static uint8_t dominant_normal(const IcpSystem *h, MazePoint *axis)
{
    const float difference = h->xx - h->yy;
    const float twice_xy = 2.0f * h->xy;
    const float gap = sqrtf(difference * difference + twice_xy * twice_xy);
    const float trace = h->xx + h->yy;
    if (trace - gap >= 0.15f * (trace + gap)) return 0U;
    const float x = difference >= 0.0f ? gap + difference : twice_xy;
    const float y = difference >= 0.0f ? twice_xy : gap - difference;
    const float norm = sqrtf(x * x + y * y);
    *axis = (MazePoint){ x / norm, y / norm };
    return 1U;
}

static uint8_t icp_increment(const IcpSystem *h, const MazePoint *axis, NavPose *step)
{
    float ux, uy, vx, vy;
    if (axis) {
        const float x = axis->x_m, y = axis->y_m;
        const float normal_weight = x * x * h->xx + 2.0f * x * y * h->xy + y * y * h->yy;
        if (normal_weight < 1.0f) return 0U;
        const float residual = (x * h->bx + y * h->by) / normal_weight;
        const float cross = (x * h->xw + y * h->yw) / normal_weight;
        ux = x * residual;
        uy = y * residual;
        vx = x * cross;
        vy = y * cross;
    } else {
        const float determinant = h->xx * h->yy - h->xy * h->xy;
        if (determinant < 1.0f) return 0U;
        ux = (h->yy * h->bx - h->xy * h->by) / determinant;
        uy = (h->xx * h->by - h->xy * h->bx) / determinant;
        vx = (h->yy * h->xw - h->xy * h->yw) / determinant;
        vy = (h->xx * h->yw - h->xy * h->xw) / determinant;
    }
    const float yaw_weight = h->ww - h->xw * vx - h->yw * vy;
    if (yaw_weight < 0.02f) return 0U;
    const float yaw = (h->bw - h->xw * ux - h->yw * uy) / yaw_weight;
    *step = (NavPose){ ux - vx * yaw, uy - vy * yaw, yaw };
    return 1U;
}

uint8_t Maze_MatchScanToMap(const MazeMap *map, MazeMatcher *matcher, const MazeScan *scan, NavPose *pose)
{
    if (!Maze_InArena(pose->x_m, pose->y_m) || !isfinite(pose->heading_rad)) return 0U;
    matcher->count = 0U;
    for (unsigned bin = 0U; bin < MAZE_SCAN_BINS; bin += 2U) {
        if (!scan->mm[bin] || scan->mm[bin] > 2500U) continue;
        matcher->points[matcher->count++] = scan_world(scan, bin, &(NavPose){0});
    }
    if (matcher->count < ICP_MIN_PAIRS) return 0U;

    NavPose estimate = *pose;
    IcpSystem match = match_scan(map, matcher, &estimate);
    if (match.count < ICP_MIN_PAIRS) return 0U;
    const unsigned initial_count = match.count;
    const float initial_mse = match.squared_error / match.count;
    MazePoint axis;
    const uint8_t degenerate = dominant_normal(&match, &axis);
    for (unsigned iter = 0U; iter < 6U; ++iter) {
        NavPose step;
        if (!icp_increment(&match, degenerate ? &axis : NULL, &step)) return 0U;
        estimate.x_m += step.x_m;
        estimate.y_m += step.y_m;
        estimate.heading_rad = Nav_NormalizeRadians(estimate.heading_rad + step.heading_rad);
        const float dx = estimate.x_m - pose->x_m, dy = estimate.y_m - pose->y_m;
        if (dx * dx + dy * dy > 0.055f * 0.055f ||
            fabsf(Nav_NormalizeRadians(estimate.heading_rad - pose->heading_rad)) > 0.08f ||
            !Maze_InArena(estimate.x_m, estimate.y_m)) return 0U;
        match = match_scan(map, matcher, &estimate);
        if (match.count < ICP_MIN_PAIRS || match.count * 10U < initial_count * 9U) return 0U;
        if (iter >= 3U && fabsf(step.x_m) < 0.002f && fabsf(step.y_m) < 0.002f &&
            fabsf(step.heading_rad) < 0.002f) break;
    }

    const float mse = match.squared_error / match.count;
    if (mse >= 0.006f || initial_mse - mse < 0.000015f || mse >= 0.94f * initial_mse) return 0U;
    *pose = estimate;
    return 1U;
}

static void trace(MazeMap *map, int x, int y, int x2, int y2)
{
    const int dx = x2 >= x ? x2 - x : x - x2;
    const int dy = y2 >= y ? y2 - y : y - y2;
    const int sx = x2 >= x ? 1 : -1;
    const int sy = y2 >= y ? 1 : -1;
    int error = dx - dy;
    for (;;) {
        const uint16_t cell = grid_cell(x, y);
        if (cell == CELL_NONE) return;
        if (x == x2 && y == y2) {
            set_bit(map->work.scan.hits, cell);
            return;
        }
        /* Cells close to a hit do not provide free-space evidence. */
        if ((x - x2) * (x - x2) + (y - y2) * (y - y2) > 2) {
            set_bit(map->work.scan.misses, cell);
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
            map->work.edt.distance_sq[cell] = wall >= 0 ? (uint16_t)((x - wall) * (x - wall)) : CELL_NONE;
        }
        wall = side;
        for (int x = side - 1; x >= 0; --x) {
            const unsigned cell = (unsigned)(y * side + x);
            if (map->occupancy[cell] >= OCCUPIED) wall = x;
            const int d = (x - wall) * (x - wall);
            if (wall < side && d < map->work.edt.distance_sq[cell]) map->work.edt.distance_sq[cell] = (uint16_t)d;
        }
    }
    memset(map->inflated, 0, sizeof(map->inflated));
    int16_t *first_row = map->work.edt.first_row;
    uint8_t *site = map->work.edt.site;
    for (int x = 0; x < side; ++x) {
        int count = 0;
        for (int y = 0; y < side; ++y) {
            const unsigned d = map->work.edt.distance_sq[y * side + x];
            if (d == CELL_NONE) continue;
            int start = INT16_MIN;
            while (count > 0) {
                const int prev = site[count - 1];
                const int numerator = (int)d + y * y - map->work.edt.distance_sq[prev * side + x] - prev * prev;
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
            const unsigned cell = (unsigned)(y * side + x);
            unsigned distance_sq = UINT16_MAX;
            if (count != 0) {
                const int row = site[candidate];
                const int dy = y - row;
                distance_sq = (unsigned)(map->work.edt.distance_sq[row * side + x] + dy * dy);
            }
            const unsigned distance_cm = count == 0 ? UINT8_MAX :
                (unsigned)(sqrtf((float)distance_sq) * (MAZE_CELL_MM / 10U) + 0.5f);
            map->wall_dist_cm[cell] = distance_cm < UINT8_MAX ? (uint8_t)distance_cm : UINT8_MAX;
            /* Use the distance before saturation so large NAV radii still work. */
            if (count != 0 && (distance_cm < UINT8_MAX ? distance_cm * 10U <= inflation_mm :
                distance_sq * MAZE_CELL_MM * MAZE_CELL_MM <= (uint32_t)inflation_mm * inflation_mm)) {
                set_bit(map->inflated, cell);
            }
        }
    }
}

void Maze_UpdateMapWithInflation(MazeMap *map, const MazeScan *scan, const NavPose *pose,
                                 uint16_t inflation_mm)
{
    memset(&map->work.scan, 0, sizeof(map->work.scan));
    const float c = cosf(pose->heading_rad), s = sinf(pose->heading_rad);
    const int x = grid_coordinate(pose->x_m + c * SCAN_FORWARD_OFFSET_M - s * SCAN_LEFT_OFFSET_M);
    const int y = grid_coordinate(pose->y_m + s * SCAN_FORWARD_OFFSET_M + c * SCAN_LEFT_OFFSET_M);
    for (unsigned i = 0U; i < MAZE_SCAN_BINS; ++i) {
        if (scan->mm[i] != 0U) {
            const MazePoint hit = scan_world(scan, i, pose);
            trace(map, x, y, grid_coordinate(hit.x_m), grid_coordinate(hit.y_m));
        }
    }
    for (unsigned cell = 0U; cell < MAZE_GRID_CELLS; ++cell) {
        int8_t *odds = &map->occupancy[cell];
        if (test_bit(map->work.scan.hits, cell)) {
            *odds = *odds <= 0 ? OCCUPIED : (*odds >= 9 ? 12 : (int8_t)(*odds + 3));
        } else if (test_bit(map->work.scan.misses, cell) && *odds > -8) {
            --*odds;
        }
    }
    Maze_Inflate(map, inflation_mm);
}

void Maze_UpdateMap(MazeMap *map, const MazeScan *scan, const NavPose *pose)
{
    Maze_UpdateMapWithInflation(map, scan, pose, MAZE_INFLATION_DEFAULT_MM);
}


void Maze_LocalMap(const MazeMap *map, const NavPose *pose, NavDwaGrid *grid)
{
    const int half = (int)NAV_DWA_GRID_SIDE / 2;
    const int start_x = grid_coordinate(pose->x_m) - half;
    const int start_y = grid_coordinate(pose->y_m) - half;
    grid->origin_x_m = MAZE_GRID_ORIGIN_M + start_x * MAZE_CELL_M;
    grid->origin_y_m = MAZE_GRID_ORIGIN_M + start_y * MAZE_CELL_M;
    for (unsigned y = 0; y < NAV_DWA_GRID_SIDE; ++y) {
        for (unsigned x = 0; x < NAV_DWA_GRID_SIDE; ++x) {
            const uint16_t cell = grid_cell(start_x + (int)x, start_y + (int)y);
            grid->wall_cm[y * NAV_DWA_GRID_SIDE + x] =
                cell == CELL_NONE ? 0U : map->wall_dist_cm[cell];
        }
    }
}

void Maze_LocalScan(const MazeScan *scan, const NavPose *odometry, NavDwaGrid *grid)
{
    const float half = 0.5f * NAV_DWA_GRID_SIDE * NAV_DWA_CELL_M;
    grid->origin_x_m = odometry->x_m - half;
    grid->origin_y_m = odometry->y_m - half;
    memset(grid->wall_cm, UINT8_MAX, sizeof(grid->wall_cm));
    for (unsigned bin = 0; bin < MAZE_SCAN_BINS; ++bin) {
        if (!scan->mm[bin] || scan->mm[bin] > 1450U) continue;
        const MazePoint hit = scan_world(scan, bin, odometry);
        const float hx = (hit.x_m - grid->origin_x_m) / NAV_DWA_CELL_M;
        const float hy = (hit.y_m - grid->origin_y_m) / NAV_DWA_CELL_M;
        const int col = (int)floorf(hx), row = (int)floorf(hy);
        for (int y = row - 5; y <= row + 5; ++y) {
            if (y < 0 || y >= (int)NAV_DWA_GRID_SIDE) continue;
            const float dy = (y + 0.5f - hy) * NAV_DWA_CELL_M;
            for (int x = col - 5; x <= col + 5; ++x) {
                if (x < 0 || x >= (int)NAV_DWA_GRID_SIDE) continue;
                const float dx = (x + 0.5f - hx) * NAV_DWA_CELL_M;
                const float sq = dx * dx + dy * dy;
                uint8_t *distance = &grid->wall_cm[y * NAV_DWA_GRID_SIDE + x];
                const float current = *distance * 0.01f;
                if (sq < current * current) *distance = (uint8_t)(100.0f * sqrtf(sq) + 0.5f);
            }
        }
    }
}

enum {
    ARENA_OFFSET = (MAZE_GRID_SIDE - MAZE_ARENA_SIDE) / 2U,
    CENTER_CLEARANCE_CM = 35,
    FRONTIER_PROGRESS_MS = 5000
};
#define FRONTIER_RADIUS_M 0.20f
#define FRONTIER_BLACKLIST_M 0.30f
#define GOAL_RADIUS_M 0.15f

static const int8_t neighbor_dx[] = { 1, 0, -1, 0, 1, -1, -1, 1 };
static const int8_t neighbor_dy[] = { 0, 1, 0, -1, 1, 1, -1, -1 };
static const uint8_t reverse_dir[] = { 2, 3, 0, 1, 6, 7, 4, 5 };

static uint16_t arena_cell(int x, int y)
{
    if (x < 0 || y < 0 || x >= (int)MAZE_ARENA_SIDE || y >= (int)MAZE_ARENA_SIDE) {
        return CELL_NONE;
    }
    return (uint16_t)(y * (int)MAZE_ARENA_SIDE + x);
}

static uint16_t arena_world_cell(float x, float y)
{
    if (!Maze_InArena(x, y)) return CELL_NONE;
    const int last = (int)MAZE_ARENA_SIDE - 1;
    const int col = grid_coordinate(x) - ARENA_OFFSET;
    const int row = grid_coordinate(y) - ARENA_OFFSET;
    return arena_cell(col > last ? last : col, row > last ? last : row);
}

static unsigned map_index(uint16_t cell)
{
    return (cell / MAZE_ARENA_SIDE + ARENA_OFFSET) * MAZE_GRID_SIDE +
           cell % MAZE_ARENA_SIDE + ARENA_OFFSET;
}

static NavWaypoint at_cell(uint16_t cell)
{
    return (NavWaypoint){ ((float)(cell % MAZE_ARENA_SIDE) + 0.5f) * MAZE_CELL_M,
                          ((float)(cell / MAZE_ARENA_SIDE) + 0.5f) * MAZE_CELL_M, 0U };
}

static uint16_t neighbor_of(uint16_t cell, unsigned direction)
{
    return arena_cell((int)(cell % MAZE_ARENA_SIDE) + neighbor_dx[direction],
                      (int)(cell / MAZE_ARENA_SIDE) + neighbor_dy[direction]);
}

static uint8_t free_cell(const MazeMap *map, uint16_t cell)
{
    return cell != CELL_NONE && map->occupancy[map_index(cell)] < 0 &&
           !Maze_CellInflated(map, map_index(cell));
}

static uint8_t can_enter(const MazeMap *map, uint16_t from, uint16_t to)
{
    if (to == CELL_NONE) return 0U;
    const unsigned last = map_index(from), next = map_index(to);
    if (!Maze_CellInflated(map, last)) return free_cell(map, to);
    /* While recovering, allow only strictly increasing clearance. On leaving
       inflation the destination must be known free, as in normal travel. */
    return map->occupancy[last] < OCCUPIED &&
           (free_cell(map, to) || (Maze_CellInflated(map, next) &&
            map->occupancy[next] < OCCUPIED && map->wall_dist_cm[next] > map->wall_dist_cm[last]));
}

static unsigned wall_penalty(const MazeMap *map, uint16_t cell)
{
    const unsigned cm = map->wall_dist_cm[map_index(cell)];
    if (cm >= CENTER_CLEARANCE_CM) return 0U;
    const unsigned margin = CENTER_CLEARANCE_CM - cm;
    return margin * margin / 8U;
}

static unsigned grid_distance(uint16_t from, uint16_t to, unsigned directions)
{
    const int dx = (int)(from % MAZE_ARENA_SIDE) - (int)(to % MAZE_ARENA_SIDE);
    const int dy = (int)(from / MAZE_ARENA_SIDE) - (int)(to / MAZE_ARENA_SIDE);
    const unsigned x = (unsigned)(dx < 0 ? -dx : dx);
    const unsigned y = (unsigned)(dy < 0 ? -dy : dy);
    const unsigned diagonal = directions == 8U ? (x < y ? x : y) : 0U;
    return GRID_COST_AXIS * (x + y) - (2U * GRID_COST_AXIS - GRID_COST_DIAGONAL) * diagonal;
}

typedef struct {
    unsigned count;
    uint16_t goal;
    uint8_t directions;
} RouteSearch;

static uint32_t priority(const MazeMap *map, const RouteSearch *search, uint16_t cell)
{
    return map->work.route.cost[cell] +
           (search->goal == CELL_NONE ? 0U : grid_distance(cell, search->goal, search->directions));
}

static void heap_set(MazeMap *map, unsigned index, uint16_t cell)
{
    map->work.route.nodes[index] = cell;
    map->work.route.heap_index[cell] = (uint16_t)index;
}

static void heap_push_or_decrease(MazeMap *map, RouteSearch *search, uint16_t cell)
{
    unsigned index = map->work.route.heap_index[cell];
    if (index == CELL_NONE) index = search->count++;
    const uint32_t cost = priority(map, search, cell);
    while (index > 0U) {
        const unsigned parent = (index - 1U) / 2U;
        const uint16_t parent_cell = map->work.route.nodes[parent];
        if (cost >= priority(map, search, parent_cell)) break;
        heap_set(map, index, parent_cell);
        index = parent;
    }
    heap_set(map, index, cell);
}

static uint16_t heap_pop(MazeMap *map, RouteSearch *search)
{
    const uint16_t first = map->work.route.nodes[0];
    const uint16_t last = map->work.route.nodes[--search->count];
    map->work.route.heap_index[first] = CELL_NONE;
    if (search->count == 0U) return first;
    unsigned index = 0U;
    while (2U * index + 1U < search->count) {
        unsigned child = 2U * index + 1U;
        if (child + 1U < search->count &&
            priority(map, search, map->work.route.nodes[child + 1U]) <
            priority(map, search, map->work.route.nodes[child])) ++child;
        if (priority(map, search, last) <= priority(map, search, map->work.route.nodes[child])) break;
        heap_set(map, index, map->work.route.nodes[child]);
        index = child;
    }
    heap_set(map, index, last);
    return first;
}

static uint8_t search_route(MazeMap *map, uint16_t first, uint16_t goal, uint8_t directions)
{
    memset(map->work.route.cost, 0xFF, sizeof(map->work.route.cost));
    memset(map->work.route.heap_index, 0xFF, sizeof(map->work.route.heap_index));
    RouteSearch search = { .goal = goal, .directions = directions };
    map->work.route.cost[first] = 0U;
    heap_push_or_decrease(map, &search, first);
    while (search.count) {
        const uint16_t cell = heap_pop(map, &search);
        if (cell == goal) return 1U;
        for (unsigned d = 0U; d < directions; ++d) {
            const uint16_t next = neighbor_of(cell, d);
            if (!can_enter(map, cell, next)) continue;
            if (d >= 4U &&
                (!free_cell(map, neighbor_of(cell, neighbor_dx[d] > 0 ? 0U : 2U)) ||
                 !free_cell(map, neighbor_of(cell, neighbor_dy[d] > 0 ? 1U : 3U)))) continue;
            const uint32_t cost = map->work.route.cost[cell] +
                (d < 4U ? GRID_COST_AXIS : GRID_COST_DIAGONAL) + wall_penalty(map, next);
            if (cost >= map->work.route.cost[next]) continue;
            map->work.route.cost[next] = cost;
            map->work.route.predecessor[next] = reverse_dir[d];
            heap_push_or_decrease(map, &search, next);
        }
    }
    return 0U;
}

static uint8_t clear_cell(const MazeMap *map, uint16_t cell, unsigned clearance_cm)
{
    return free_cell(map, cell) && map->wall_dist_cm[map_index(cell)] >= clearance_cm;
}

/* Traverse the continuous segment, checking both side cells at a grid corner.
   When smoothing, also estimate the integrated cost of travelling near walls. */
static uint8_t clear_line(const MazeMap *map, NavWaypoint from, NavWaypoint to,
                          unsigned clearance_cm, float *wall_cost)
{
    uint16_t cell = arena_world_cell(from.x_m, from.y_m);
    const uint16_t end = arena_world_cell(to.x_m, to.y_m);
    if (cell == CELL_NONE || end == CELL_NONE ||
        map->occupancy[map_index(cell)] >= OCCUPIED) return 0U;

    const float dx = to.x_m - from.x_m, dy = to.y_m - from.y_m;
    int x = (int)(cell % MAZE_ARENA_SIDE), y = (int)(cell / MAZE_ARENA_SIDE);
    const int end_x = (int)(end % MAZE_ARENA_SIDE), end_y = (int)(end / MAZE_ARENA_SIDE);
    const int sx = dx < 0.0f ? -1 : 1, sy = dy < 0.0f ? -1 : 1;
    const float delta_x = dx == 0.0f ? INFINITY : MAZE_CELL_M / fabsf(dx);
    const float delta_y = dy == 0.0f ? INFINITY : MAZE_CELL_M / fabsf(dy);
    float tx = x == end_x ? INFINITY : ((x + (sx > 0)) * MAZE_CELL_M - from.x_m) / dx;
    float ty = y == end_y ? INFINITY : ((y + (sy > 0)) * MAZE_CELL_M - from.y_m) / dy;
    float previous = 0.0f, penalty = 0.0f;
    while (cell != end) {
        const float t = fmaxf(previous, fminf(tx, ty));
        penalty += (t - previous) * wall_penalty(map, cell);
        previous = t;
        if (fabsf(tx - ty) <= 0.00001f) {
            if (!clear_cell(map, arena_cell(x + sx, y), clearance_cm) ||
                !clear_cell(map, arena_cell(x, y + sy), clearance_cm)) return 0U;
            x += sx;
            y += sy;
            tx = x == end_x ? INFINITY : tx + delta_x;
            ty = y == end_y ? INFINITY : ty + delta_y;
        } else if (tx < ty) {
            x += sx;
            tx = x == end_x ? INFINITY : tx + delta_x;
        } else {
            y += sy;
            ty = y == end_y ? INFINITY : ty + delta_y;
        }
        const uint16_t next = arena_cell(x, y);
        if (!can_enter(map, cell, next) ||
            (clearance_cm && !clear_cell(map, next, clearance_cm))) return 0U;
        cell = next;
    }
    if (wall_cost) {
        penalty += fmaxf(0.0f, 1.0f - previous) * wall_penalty(map, end);
        *wall_cost = penalty * hypotf(dx, dy) / MAZE_CELL_M;
    }
    return 1U;
}

uint8_t Maze_SegmentBlocked(const MazeMap *map, const NavPose *start, const NavWaypoint *waypoint)
{
    const NavWaypoint from = { start->x_m, start->y_m, 0U };
    return !clear_line(map, from, *waypoint, 0U, NULL);
}

static uint32_t route_waypoints(MazeMap *map, uint16_t first, uint16_t target,
                                 const NavPose *start, NavWaypoint finish, unsigned clearance_cm,
                                 NavWaypoint *path, uint32_t capacity)
{
    unsigned remaining = 0U;
    for (uint16_t cell = target; cell != first; cell = neighbor_of(cell, map->work.route.predecessor[cell])) {
        map->work.route.nodes[remaining++] = cell;
    }
    NavWaypoint from = { start->x_m, start->y_m, 0U };
    if (remaining == 0U) {
        path[0] = finish;
        return 1U;
    }

    uint32_t count = 0U;
    uint16_t anchor = first;
    while (remaining != 0U && count < capacity) {
        unsigned best = remaining - 1U;
        const uint16_t adjacent = map->work.route.nodes[best];
        NavWaypoint next = best == 0U ? finish : at_cell(adjacent);
        if (!clear_line(map, from, next, 0U, NULL)) return count;

        if (clear_cell(map, anchor, clearance_cm)) {
            unsigned misses = 0U;
            for (unsigned candidate = best; candidate > 0U && misses < 2U;) {
                --candidate;
                const uint16_t cell = map->work.route.nodes[candidate];
                const NavWaypoint point = candidate == 0U ? finish : at_cell(cell);
                const uint32_t skipped_cost = map->work.route.cost[cell] - map->work.route.cost[anchor];
                const unsigned straight_cost = grid_distance(anchor, cell, 8U);
                float wall_cost;
                if (clear_line(map, from, point, clearance_cm, &wall_cost) &&
                    wall_cost + straight_cost <= skipped_cost + 3.0f) {
                    best = candidate;
                    next = point;
                    misses = 0U;
                } else {
                    ++misses;
                }
            }
        }
        path[count++] = next;
        from = next;
        anchor = map->work.route.nodes[best];
        remaining = best;
    }
    return count;
}

void Maze_RejectFrontier(MazeExplorer *explorer)
{
    if (!explorer->has_target) return;
    explorer->blacklist[explorer->blacklist_next] = explorer->target;
    explorer->blacklist_next = (explorer->blacklist_next + 1U) % MAZE_FRONTIER_BLACKLIST_SIZE;
    if (explorer->blacklist_count < MAZE_FRONTIER_BLACKLIST_SIZE) ++explorer->blacklist_count;
    explorer->has_target = 0U;
}

static uint8_t blacklisted(const MazeExplorer *explorer, NavWaypoint point)
{
    for (unsigned i = 0U; i < explorer->blacklist_count; ++i) {
        const float dx = point.x_m - explorer->blacklist[i].x_m;
        const float dy = point.y_m - explorer->blacklist[i].y_m;
        if (dx * dx + dy * dy <= FRONTIER_BLACKLIST_M * FRONTIER_BLACKLIST_M) return 1U;
    }
    return 0U;
}

static uint8_t frontier_cell(const MazeMap *map, uint16_t cell)
{
    if (!free_cell(map, cell)) return 0U;
    for (unsigned i = 0U; i < 4U; ++i) {
        const uint16_t next = neighbor_of(cell, i);
        if (next != CELL_NONE && map->occupancy[map_index(next)] == 0) return 1U;
    }
    return 0U;
}

static uint8_t unknown_near(const MazeMap *map, MazePoint point)
{
    const int x = grid_coordinate(point.x_m) - ARENA_OFFSET;
    const int y = grid_coordinate(point.y_m) - ARENA_OFFSET;
    for (int dy = -4; dy <= 4; ++dy) {
        for (int dx = -4; dx <= 4; ++dx) {
            if (dx * dx + dy * dy > 16) continue;
            const uint16_t cell = arena_cell(x + dx, y + dy);
            if (cell != CELL_NONE && map->occupancy[map_index(cell)] == 0) return 1U;
        }
    }
    return 0U;
}

static float route_length(const MazeMap *map, uint16_t first, uint16_t last)
{
    unsigned axes = 0U, diagonals = 0U;
    while (last != first) {
        const unsigned direction = map->work.route.predecessor[last];
        if (direction < 4U) ++axes;
        else ++diagonals;
        last = neighbor_of(last, direction);
    }
    return (axes + 1.41421356f * diagonals) * MAZE_CELL_M;
}

static float frontier_score(NavWaypoint point, NavWaypoint goal, float length, unsigned size)
{
    return length + 1.2f * hypotf(point.x_m - goal.x_m, point.y_m - goal.y_m) -
           0.05f * (size < 15U ? size : 15U);
}

static unsigned collect_frontier(MazeMap *map, uint16_t seed, float *cx, float *cy)
{
    unsigned count = 1U;
    map->work.route.nodes[0] = seed;
    set_bit(map->work.route.visited, seed);
    for (unsigned head = 0U; head < count; ++head) {
        const uint16_t cell = map->work.route.nodes[head];
        const NavWaypoint point = at_cell(cell);
        *cx += point.x_m;
        *cy += point.y_m;
        for (unsigned d = 0U; d < 8U; ++d) {
            const uint16_t next = neighbor_of(cell, d);
            if (next == CELL_NONE || test_bit(map->work.route.visited, next) || !frontier_cell(map, next)) {
                continue;
            }
            set_bit(map->work.route.visited, next);
            map->work.route.nodes[count++] = next;
        }
    }
    *cx /= count;
    *cy /= count;
    return count;
}

static uint16_t select_frontier(MazeMap *map, MazeExplorer *explorer, uint16_t first,
                                const NavPose *start, NavWaypoint goal, uint32_t now)
{
    uint16_t locked = CELL_NONE;
    if (explorer->has_target) {
        const uint16_t cell = arena_world_cell(explorer->target.x_m, explorer->target.y_m);
        if (!unknown_near(map, explorer->target)) {
            explorer->has_target = 0U;
        } else if (free_cell(map, cell) && map->work.route.cost[cell] != UINT32_MAX) {
            const float distance = hypotf(start->x_m - explorer->target.x_m,
                                          start->y_m - explorer->target.y_m);
            const float remaining = fmaxf(distance, route_length(map, first, cell));
            if (explorer->progress_ref_dist - remaining >= 0.08f) {
                explorer->progress_ref_dist = remaining;
                explorer->progress_stamp_ms = now;
            }
            if (distance <= 0.03f || now - explorer->progress_stamp_ms >= FRONTIER_PROGRESS_MS) {
                Maze_RejectFrontier(explorer);
            } else if (distance > FRONTIER_RADIUS_M) {
                locked = cell;
                explorer->target_score = frontier_score(at_cell(cell), goal, remaining,
                                                         explorer->target_cluster_size);
            }
        } else {
            Maze_RejectFrontier(explorer);
        }
    }
    const uint16_t nearby_target = explorer->has_target && locked == CELL_NONE ?
        arena_world_cell(explorer->target.x_m, explorer->target.y_m) : CELL_NONE;
    uint16_t best = CELL_NONE;
    float best_score = INFINITY, best_length = 0.0f;
    unsigned best_size = 0U;
    memset(map->work.route.visited, 0, sizeof(map->work.route.visited));
    for (uint16_t cell = 0U; cell < MAZE_ARENA_CELLS; ++cell) {
        if (test_bit(map->work.route.visited, cell) || !frontier_cell(map, cell)) continue;
        float cx = 0.0f, cy = 0.0f;
        const unsigned size = collect_frontier(map, cell, &cx, &cy);
        if (size < 3U) continue;
        uint16_t rep = CELL_NONE;
        float rank = INFINITY;
        uint8_t contains_locked = 0U;
        for (unsigned i = 0U; i < size; ++i) {
            const uint16_t node = map->work.route.nodes[i];
            if (node == locked) {
                contains_locked = 1U;
                break;
            }
            if (node == first || map->work.route.cost[node] == UINT32_MAX) continue;
            const NavWaypoint point = at_cell(node);
            if (blacklisted(explorer, point)) continue;
            if (explorer->has_target && hypotf(point.x_m - explorer->target.x_m,
                                               point.y_m - explorer->target.y_m) <= FRONTIER_RADIUS_M) continue;
            const float dx = point.x_m - cx, dy = point.y_m - cy;
            const unsigned cm = map->wall_dist_cm[map_index(node)];
            const float quality = dx * dx + dy * dy -
                0.001f * (cm < CENTER_CLEARANCE_CM ? cm : CENTER_CLEARANCE_CM);
            if (quality < rank) {
                rep = node;
                rank = quality;
            }
        }
        if (contains_locked || rep == CELL_NONE) continue;
        const float length = route_length(map, first, rep);
        const float score = frontier_score(at_cell(rep), goal, length, size);
        if (score < best_score) {
            best = rep;
            best_score = score;
            best_length = length;
            best_size = size;
        }
    }

    if (locked != CELL_NONE &&
        !(best_score < explorer->target_score - 0.25f * fabsf(explorer->target_score))) return locked;
    if (best == CELL_NONE) return nearby_target;
    const NavWaypoint point = at_cell(best);
    explorer->target = (MazePoint){ point.x_m, point.y_m };
    explorer->target_score = best_score;
    explorer->progress_ref_dist = fmaxf(best_length, hypotf(start->x_m - point.x_m, start->y_m - point.y_m));
    explorer->target_stamp_ms = explorer->progress_stamp_ms = now;
    explorer->target_cluster_size = (uint16_t)best_size;
    explorer->has_target = 1U;
    return best;
}

static uint16_t nearby_goal(const MazeMap *map, uint16_t exact, NavWaypoint goal, uint8_t reachable)
{
    const int col = (int)(exact % MAZE_ARENA_SIDE), row = (int)(exact / MAZE_ARENA_SIDE);
    uint16_t best = CELL_NONE;
    float min_distance = GOAL_RADIUS_M + 0.00001f;
    for (int y = row - 3; y <= row + 3; ++y) {
        for (int x = col - 3; x <= col + 3; ++x) {
            const uint16_t next = arena_cell(x, y);
            if (!free_cell(map, next) || (reachable && map->work.route.cost[next] == UINT32_MAX)) continue;
            const NavWaypoint point = at_cell(next);
            const float distance = hypotf(point.x_m - goal.x_m, point.y_m - goal.y_m);
            if (distance < min_distance) {
                best = next;
                min_distance = distance;
            }
        }
    }
    return best;
}

uint32_t Maze_PlanRoute(MazeMap *map, MazeExplorer *explorer, const MazeSettings *settings,
                        const NavPose *start, float goal_x, float goal_y, uint8_t allow_frontiers,
                        uint32_t now, NavWaypoint *path, uint32_t capacity)
{
    const uint16_t first = arena_world_cell(start->x_m, start->y_m);
    const uint16_t goal_cell = arena_world_cell(goal_x, goal_y);
    if (capacity == 0U || first == CELL_NONE || goal_cell == CELL_NONE ||
        map->occupancy[map_index(first)] >= OCCUPIED ||
        (settings->directions != 4U && settings->directions != 8U)) return 0U;

    const unsigned radius_cm = settings->inflation_mm / 10U;
    const unsigned clearance_cm = radius_cm + 5U < 25U ? radius_cm + 5U : 25U;
    const NavWaypoint goal = { goal_x, goal_y, 1U };
    if (free_cell(map, goal_cell) && search_route(map, first, goal_cell, settings->directions)) {
        explorer->has_target = 0U;
        return route_waypoints(map, first, goal_cell, start, goal, clearance_cm, path, capacity);
    }

    const uint8_t goal_known = nearby_goal(map, goal_cell, goal, 0U) != CELL_NONE;
    if (!goal_known && !allow_frontiers) return 0U;
    /* Dijkstra also gives one shortest-path tree for all frontier representatives. */
    (void)search_route(map, first, CELL_NONE, settings->directions);
    if (goal_known) {
        const uint16_t target = nearby_goal(map, goal_cell, goal, 1U);
        if (target != CELL_NONE) {
            NavWaypoint finish = at_cell(target);
            finish.terminal = 1U;
            explorer->has_target = 0U;
            return route_waypoints(map, first, target, start, finish, clearance_cm, path, capacity);
        }
    }
    if (!allow_frontiers) return 0U;
    const uint16_t target = select_frontier(map, explorer, first, start, goal, now);
    if (target == CELL_NONE) return 0U;
    return route_waypoints(map, first, target, start, at_cell(target), clearance_cm, path, capacity);
}
