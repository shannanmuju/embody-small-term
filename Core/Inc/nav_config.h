#ifndef NAV_CONFIG_H
#define NAV_CONFIG_H

/* User-provided assembled dimensions: 67.8 mm diameter, 172.3 mm track. */
#define NAV_WHEEL_DIAMETER_M 0.0678f
#define NAV_WHEEL_TRACK_M 0.1723f
#define NAV_START_HEADING_RAD 1.57079632679f
/* User-provided total timer counts for one wheel revolution in TI12 mode. */
#define NAV_ENCODER_EDGES_PER_WHEEL_REV 1565.0f
#define NAV_POSITION_TOLERANCE_M 0.025f
#define NAV_MAZE_TERMINAL_TOLERANCE_M 0.050f
#define NAV_DRIVE_MIN_MM_S 50
#define NAV_DRIVE_MAX_MM_S 1000
#define NAV_DRIVE_DEFAULT_MM_S 320
#define NAV_DWA_LOOKAHEAD_M 0.36f
#define NAV_DWA_UPDATE_MS 20U
#define NAV_FRONTIER_REVIEW_MS 200U
#define NAV_DWA_FORWARD_STOP_M 0.145f
#define NAV_DWA_TURN_STOP_M 0.115f
#define NAV_DRIVE_DEFAULT_KP_MILLI 1500
#define NAV_DRIVE_DEFAULT_KI_MILLI 3000
#define NAV_DRIVE_DEFAULT_KD_MILLI 0
#define NAV_DRIVE_MAX_KP_MILLI 5000
#define NAV_DRIVE_MAX_KI_MILLI 5000
#define NAV_DRIVE_MAX_KD_MILLI 5000

/* Enable only after entering official coordinates and the physical start heading. */
#define NAV_BENCH_CONFIGURED 0
#define NAV_BENCH_START_X_MM 0
#define NAV_BENCH_START_Y_MM 0
#define NAV_BENCH_EXIT_X_MM 0
#define NAV_BENCH_EXIT_Y_MM 0
#define NAV_BENCH_HEADING_RAD NAV_START_HEADING_RAD

#endif
