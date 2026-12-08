#ifndef NAVIGATION_H
#define NAVIGATION_H

#include <stdint.h>

typedef struct {
    float x_m;
    float y_m;
    float heading_rad;
} NavPose;

typedef struct {
    float x_m;
    float y_m;
    uint8_t terminal;
} NavWaypoint;

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float output_limit;
    float previous_error;
    float integral;
    uint8_t initialized;
} NavPid;

typedef struct {
    float wheel_diameter_m;
    float wheel_track_m;
    float encoder_edges_per_wheel_rev;
} NavGeometry;

typedef struct {
    float x_m;
    float y_m;
} NavRoutePoint;

typedef struct {
    NavRoutePoint start;
    NavRoutePoint direction;
    float length_m;
    float heading_rad;
    float align_tolerance_rad;
    uint8_t aligning;
} NavLineTracker;

typedef enum {
    NAV_LINE_DRIVING,
    NAV_LINE_ARRIVED,
    NAV_LINE_OFF_COURSE
} NavLineStatus;

#define NAV_MAX_WAYPOINTS 64U

#define NAV_DWA_GRID_SIDE 33U
#define NAV_DWA_GRID_CELLS (NAV_DWA_GRID_SIDE * NAV_DWA_GRID_SIDE)
#define NAV_DWA_CELL_M 0.05f

typedef struct {
    float origin_x_m;
    float origin_y_m;
    uint8_t wall_cm[NAV_DWA_GRID_CELLS];
} NavDwaGrid;

typedef struct {
    float v_mps;
    float w_rps;
    uint8_t turning;
    int8_t recovery_turn;
} NavDwaState;

typedef struct {
    NavPose pose;
    NavPose odometry;
    NavRoutePoint lookahead;
    float terminal_remaining_m;
    float max_linear_mps;
    float v_mps;
    float w_rps;
    float front_m;
    float nearest_m;
    float left_m;
    float right_m;
    uint8_t min_clearance_cm;
    const NavDwaGrid *map;
    const NavDwaGrid *live;
} NavDwaInput;

uint16_t Nav_DriveSpeedLimit(uint16_t setting_mm_s, uint16_t cap_mm_s, uint8_t known_return);
NavLineStatus Nav_PathLookahead(const NavPose *pose, NavRoutePoint start, const NavWaypoint *path,
                                uint32_t count, uint32_t *index, NavRoutePoint *lookahead,
                                float *terminal_remaining_m);
/* Returns nonzero when no safe forward command exists and a new route is needed. */
uint8_t Nav_ComputeDwa(const NavDwaInput *input, NavDwaState *state);

uint32_t Nav_GenerateLine(float start_x_m, float start_y_m,
                          float target_x_m, float target_y_m,
                          float spacing_m, NavWaypoint *out,
                          uint32_t capacity);
uint32_t Nav_GeneratePolyline(float start_x_m, float start_y_m,
                              const NavRoutePoint *vertices,
                              uint32_t vertex_count, float spacing_m,
                              NavWaypoint *out, uint32_t capacity);
uint32_t Nav_GenerateDay4Route(float start_x_m, float start_y_m,
                               float target_x_m, float target_y_m,
                               NavWaypoint *out, uint32_t capacity);
uint8_t Nav_UpdateOdometry(NavPose *pose, int32_t left_delta_edges,
                           int32_t right_delta_edges, float dt_s,
                           const NavGeometry *geometry,
                           uint8_t gyro_valid, float gyro_heading_rad);
float Nav_PidStep(NavPid *pid, float error, float dt_s);
float Nav_NormalizeRadians(float angle_rad);
float Nav_DegreesToRadians(float angle_deg);
void Nav_BeginLine(NavLineTracker *line, NavRoutePoint start,
                   const NavWaypoint *goal, float current_heading_rad);
NavLineStatus Nav_TrackLine(NavLineTracker *line, const NavPose *pose,
                            float tolerance_m, float max_linear_mps,
                            float *linear_mps, float *angular_rps);
uint8_t Nav_CanReplanMissedWaypoint(const NavLineTracker *line, const NavPose *pose,
                                    const NavWaypoint *waypoint);
uint8_t Nav_TrackWaypoint(const NavPose *pose, const NavWaypoint *waypoint,
                          NavPid *heading_pid, NavPid *distance_pid,
                          float dt_s, float position_tolerance_m,
                          float max_linear_mps, float *linear_mps,
                          float *angular_rps);

#endif
