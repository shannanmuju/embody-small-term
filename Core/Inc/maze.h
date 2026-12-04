#ifndef MAZE_H
#define MAZE_H

#include "app_config.h"
#include "navigation.h"

#define MAZE_SCAN_BINS 180U
#define MAZE_GRID_SIDE 80U
#define MAZE_GRID_CELLS (MAZE_GRID_SIDE * MAZE_GRID_SIDE)
#define MAZE_CELL_MM 50U
#define MAZE_CELL_M (MAZE_CELL_MM / 1000.0f)
#define MAZE_TURN_STOP_M 0.15f
/* The course arena occupies [0, 3.5] m on both axes. */
#define MAZE_GRID_ORIGIN_M (-0.25f)
#define MAZE_ARENA_MM 3500
#define MAZE_ARENA_SIDE (MAZE_ARENA_MM / MAZE_CELL_MM)
#define MAZE_ARENA_CELLS (MAZE_ARENA_SIDE * MAZE_ARENA_SIDE)
#define MAZE_FRONTIER_BLACKLIST_SIZE 16U
#define MAZE_STEP_MIN_MM 100
#define MAZE_STEP_MAX_MM 1400
/* Beyond the fine map's diagonal, every cell is already within the radius. */
#define MAZE_INFLATION_FULL_MM 5587
#define MAZE_STEP_DEFAULT_MM 700
#define MAZE_INFLATION_DEFAULT_MM 180

typedef struct {
    uint16_t step_mm;
    uint16_t inflation_mm;
    uint8_t directions;
} MazeSettings;

typedef struct {
    uint16_t mm[MAZE_SCAN_BINS];
    uint32_t stamp_ms;
    int16_t yaw_cdeg;
} MazeScan;

typedef struct {
    int16_t anchor_x_mm, anchor_y_mm, anchor_heading_mrad;
    uint8_t reference_mm;
    uint8_t state;
} MazeSelfEchoBin;

typedef struct {
    MazeSelfEchoBin bins[MAZE_SCAN_BINS];
    uint32_t session;
    uint32_t stamp_ms;
    int16_t yaw_cdeg;
    uint8_t has_stamp;
} MazeSelfEchoHistory;

typedef struct {
    float x_m;
    float y_m;
} MazePoint;

typedef struct {
    MazePoint target;
    float target_score;
    float progress_ref_dist;
    uint32_t target_stamp_ms;
    uint32_t progress_stamp_ms;
    MazePoint blacklist[MAZE_FRONTIER_BLACKLIST_SIZE];
    uint16_t target_cluster_size;
    uint8_t has_target;
    uint8_t blacklist_count;
    uint8_t blacklist_next;
} MazeExplorer;

typedef struct {
    int8_t occupancy[MAZE_GRID_CELLS];
    uint8_t wall_dist_cm[MAZE_GRID_CELLS];
    uint8_t inflated[MAZE_GRID_CELLS / 8U];
    /* PlannerTask owns the map. Ray tracing, EDT and route search run in sequence. */
    union {
        struct {
            uint16_t distance_sq[MAZE_GRID_CELLS];
            int16_t first_row[MAZE_GRID_SIDE];
            uint8_t site[MAZE_GRID_SIDE];
        } edt;
        struct {
            uint8_t hits[MAZE_GRID_CELLS / 8U];
            uint8_t misses[MAZE_GRID_CELLS / 8U];
        } scan;
        struct {
            uint32_t cost[MAZE_ARENA_CELLS];
            uint16_t heap_index[MAZE_ARENA_CELLS];
            /* Reused as a BFS queue and then a reversed path after the heap is drained. */
            uint16_t nodes[MAZE_ARENA_CELLS];
            uint8_t predecessor[MAZE_ARENA_CELLS];
            uint8_t visited[(MAZE_ARENA_CELLS + 7U) / 8U];
        } route;
    } work;
} MazeMap;

typedef struct {
    MazePoint points[MAZE_SCAN_BINS / 2U];
    uint16_t count;
} MazeMatcher;

typedef struct {
    float forward_m;
    float nearest_m;
    float nose_m;
    float left_m;
    float right_m;
    uint16_t point_count;
    uint16_t forward_count;
    uint16_t ahead_count;
    uint16_t left_count;
    uint16_t right_count;
    uint16_t rear_count;
} MazeClearance;

void Maze_ScanPoint(MazeScan *scan, uint16_t angle_q6, uint16_t distance_q2);
void Maze_FilterScan(const MazeScan *scan, MazeScan *filtered);
/* raw retains the entire revolution. filtered is the separate prefiltered scan with mount yaw set. */
void Maze_SuppressSelfEcho(const MazeScan *raw, const NavPose *odometry, uint32_t session,
                           MazeSelfEchoHistory *history, MazeScan *filtered);
MazeClearance Maze_Clearance(const MazeScan *scan);
MazeClearance Maze_ClearanceAtYaw(const MazeScan *scan, int16_t yaw_cdeg);
void Maze_Reset(MazeMap *map, MazeMatcher *matcher);
uint8_t Maze_InArena(float x, float y);
uint8_t Maze_PoseWithinArena(const NavPose *pose);
uint8_t Maze_MatchScanToMap(const MazeMap *map, MazeMatcher *matcher, const MazeScan *scan,
                            NavPose *pose);
void Maze_UpdateMap(MazeMap *map, const MazeScan *scan, const NavPose *pose);
void Maze_UpdateMapWithInflation(MazeMap *map, const MazeScan *scan, const NavPose *pose,
                                 uint16_t inflation_mm);
uint8_t Maze_ValidSettings(int32_t directions, int32_t step_mm, int32_t inflation_mm);
void Maze_Inflate(MazeMap *map, uint16_t inflation_mm);
void Maze_LocalMap(const MazeMap *map, const NavPose *pose, NavDwaGrid *grid);
void Maze_LocalScan(const MazeScan *scan, const NavPose *odometry, NavDwaGrid *grid);
uint8_t Maze_CellInflated(const MazeMap *map, unsigned cell);
/* Goal-first for both legs. allow_frontiers also enables detouring on the return leg. */
uint32_t Maze_PlanRoute(MazeMap *map, MazeExplorer *explorer, const MazeSettings *settings,
                        const NavPose *start, float goal_x, float goal_y, uint8_t allow_frontiers,
                        uint32_t now, NavWaypoint *path, uint32_t capacity);
void Maze_RejectFrontier(MazeExplorer *explorer);
uint8_t Maze_SegmentBlocked(const MazeMap *map, const NavPose *start,
                            const NavWaypoint *waypoint);

#endif
