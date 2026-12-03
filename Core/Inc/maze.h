#ifndef MAZE_H
#define MAZE_H

#include "navigation.h"

#define MAZE_SCAN_BINS 180U
#define MAZE_GRID_SIDE 80U
#define MAZE_GRID_CELLS (MAZE_GRID_SIDE * MAZE_GRID_SIDE)
#define MAZE_CELL_M 0.05f
/* The course arena occupies [0, 3.5] m on both axes. */
#define MAZE_GRID_ORIGIN_M (-0.25f)
#define MAZE_ARENA_MM 3500
#define MAZE_STEP_MIN_MM 100
#define MAZE_STEP_MAX_MM 1400
/* Beyond the fine map's diagonal, every cell is already within the radius. */
#define MAZE_INFLATION_FULL_MM 5587
#define MAZE_STEP_DEFAULT_MM 700
#define MAZE_INFLATION_DEFAULT_MM 150

typedef struct {
    uint16_t step_mm;
    uint16_t inflation_mm;
    uint8_t directions;
} MazeSettings;

typedef struct {
    MazeSettings settings;
    int32_t anchor_x_mm;
    int32_t anchor_y_mm;
} MazeLattice;

typedef struct {
    uint16_t mm[MAZE_SCAN_BINS];
    uint32_t stamp_ms;
    int16_t yaw_cdeg;
} MazeScan;

typedef struct {
    float x_m;
    float y_m;
} MazePoint;

typedef struct {
    int8_t occupancy[MAZE_GRID_CELLS];
    uint8_t inflated[MAZE_GRID_CELLS];
    uint16_t distance[MAZE_GRID_CELLS];
    uint16_t heap[MAZE_GRID_CELLS];
    uint16_t heap_index[MAZE_GRID_CELLS];
    uint8_t predecessor[MAZE_GRID_CELLS];
    uint8_t frontier_visited[MAZE_GRID_CELLS / 8U];
    uint16_t heap_count;
    uint16_t target;
    float target_col, target_row;
    uint8_t lattice_directions;
} MazeMap;

typedef struct {
    MazePoint previous[MAZE_SCAN_BINS / 2U];
    uint16_t count;
} MazeMatcher;

typedef struct {
    float forward_m;
    float nearest_m;
    uint16_t point_count;
    uint16_t forward_count;
    uint16_t left_count;
    uint16_t right_count;
    uint16_t rear_count;
} MazeClearance;

void Maze_ScanPoint(MazeScan *scan, uint16_t angle_q6, uint16_t distance_q2);
void Maze_FilterScan(const MazeScan *scan, const MazeScan *previous, MazeScan *filtered);
MazeClearance Maze_Clearance(const MazeScan *scan);
void Maze_Reset(MazeMap *map, MazeMatcher *matcher);
uint8_t Maze_InArena(float x, float y);
uint8_t Maze_MatchScan(MazeMatcher *matcher, const MazeScan *scan, NavPose *pose);
void Maze_UpdateMap(MazeMap *map, const MazeScan *scan, const NavPose *pose);
void Maze_UpdateMapWithInflation(MazeMap *map, const MazeScan *scan, const NavPose *pose,
                                 uint16_t inflation_mm);
uint8_t Maze_ValidSettings(int32_t directions, int32_t step_mm, int32_t inflation_mm);
void Maze_Inflate(MazeMap *map, uint16_t inflation_mm);
uint32_t Maze_PlanLattice(MazeMap *map, const MazeLattice *lattice, const NavPose *start,
                          float goal_x, float goal_y, uint8_t explore,
                          NavWaypoint *path, uint32_t capacity, uint8_t *frontier);
uint8_t Maze_PlanDetour(const MazeMap *map, const MazeSettings *settings, const NavPose *start,
                       float blocked_heading, float goal_x, float goal_y, NavWaypoint *out);
uint32_t Maze_Plan(MazeMap *map, const NavPose *start, float goal_x, float goal_y,
                   uint8_t explore, NavWaypoint *path, uint32_t capacity);
void Maze_MarkFrontier(MazeMap *map, float x, float y);
uint8_t Maze_WaypointBlocked(const MazeMap *map, const NavWaypoint *waypoint);
uint8_t Maze_SegmentBlocked(const MazeMap *map, const NavPose *start,
                            const NavWaypoint *waypoint);

#endif
