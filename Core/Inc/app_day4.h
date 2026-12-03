#ifndef APP_DAY4_H
#define APP_DAY4_H

#include "cmsis_os2.h"
#include "maze.h"

typedef struct {
    uint32_t sequence;
    uint8_t half;
} AppLidarBlock;

typedef enum {
    APP_NAV_STOP,
    APP_NAV_GOTO,
    APP_NAV_MAZE,
    APP_NAV_START,
    APP_NAV_RETURN,
    APP_NAV_ZERO,
    APP_NAV_SETTINGS,
    APP_NAV_GOAL,
    APP_NAV_DRIVE,
    APP_NAV_LIDAR,
    APP_NAV_INVALID = 255
} AppNavCommandType;

typedef enum {
    APP_COMMAND_NONE,
    APP_COMMAND_OK,
    APP_COMMAND_BUSY,
    APP_COMMAND_UNAVAILABLE,
    APP_COMMAND_INVALID,
    APP_COMMAND_QUEUE_FULL
} AppCommandResult;

typedef struct {
    uint16_t speed_mm_s, kp_milli, ki_milli, kd_milli;
} DriveTuning;

typedef struct {
    AppNavCommandType type;
    int32_t x_mm;
    int32_t y_mm;
    int32_t exit_x_mm;
    int32_t exit_y_mm;
    float heading_rad;
    uint32_t generation;
    MazeSettings settings;
    DriveTuning drive;
    int16_t lidar_yaw_cdeg;
} AppNavCommand;

typedef struct {
    MazeSettings settings;
    int32_t start_x_mm, start_y_mm, exit_x_mm, exit_y_mm;
    float start_heading_rad;
    NavWaypoint waypoint;
    float forward_m, nearest_m;
    uint32_t result_id;
    uint8_t configured, has_waypoint, lidar_live, has_map;
    AppNavCommandType command;
    AppCommandResult result;
    DriveTuning drive;
    uint16_t effective_speed_mm_s;
    int16_t lidar_yaw_cdeg;
} RobotControlStatus;

typedef enum {
    ROBOT_IDLE,
    ROBOT_READY,
    ROBOT_GOTO,
    ROBOT_EXPLORE,
    ROBOT_AT_EXIT,
    ROBOT_RETURN,
    ROBOT_DONE,
    ROBOT_STOPPED,
    ROBOT_FAULT
} RobotMode;

typedef enum {
    ROBOT_FAULT_NONE,
    ROBOT_FAULT_LIDAR,
    ROBOT_FAULT_ENCODER,
    ROBOT_FAULT_PLANNING,
    ROBOT_FAULT_TIMEOUT,
    ROBOT_FAULT_LINK,
    ROBOT_FAULT_OBSTACLE,
    ROBOT_FAULT_TIMING,
    ROBOT_FAULT_TRACKING
} RobotFault;

typedef struct {
    NavPose pose;
    float left_mps;
    float right_mps;
    float left_duty;
    float right_duty;
    uint32_t exit_ms;
    uint32_t return_ms;
    uint32_t mapped_scans;
    uint32_t icp_updates;
    RobotMode mode;
    RobotFault fault;
} RobotDiagnostics;

extern osMutexId_t I2cMutex;
extern volatile uint32_t command_queue_drops;
extern volatile RobotDiagnostics robot_diagnostics;
void AppDay4_Init(void);
void AppDay4_Start(void);
uint8_t AppDay4_PostCommand(const AppNavCommand *command);
uint8_t AppDay4_LidarNotifyFromISR(uint32_t sequence, uint8_t half);
uint8_t AppDay4_ImuSignalFromISR(void);
void AppDay4_PublishScan(const MazeScan *scan);
uint8_t AppDay4_ReadFilteredScan(MazeScan *scan, NavPose *pose);
void AppDay4_GetDiagnostics(RobotDiagnostics *out);
void AppDay4_GetControlStatus(RobotControlStatus *out);
void AppDay4_ReportCommand(AppNavCommandType type, AppCommandResult result);
uint32_t AppDay4_ReadMapRows(uint8_t first_row, uint8_t *rows);
void AppDay4_SetSpeedLimit(float speed_mps);
uint8_t AppDay4_IsNavigationConfigured(void);
void App_GetNavigationHeading(float *heading_rad, uint8_t *fresh);
uint8_t App_BluetoothIsLive(void);

#endif
