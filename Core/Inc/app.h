#ifndef APP_H
#define APP_H
#include "main.h"
/* Inspect app_stats in CubeIDE Live Expressions. All counters are cumulative. */
typedef struct {
 uint32_t lidar_bytes, lidar_valid, lidar_filtered, lidar_bad_sync;
 uint32_t dma_ht, dma_tc, dma_overruns, lidar_process_us_max;
 uint32_t half_interval_us_last, half_interval_us_min, half_interval_us_max;
 uint32_t imu_samples, imu_ticks, imu_busy_skips, imu_errors, imu_timeouts;
 uint32_t tx_bytes, tx_frames, tx_queue_drops, point_queue_drops;
 uint32_t uart_ore, uart_fe, uart_ne, dma_errors, lidar_restarts;
 uint32_t tx_errors, tx_timeouts, imu_recoveries, imu_dt_us_max;
 uint32_t lidar_decimated, imu_cal_rejects, i2c_nack, i2c_bus_errors;
 uint32_t imu_no_fresh, lidar_streaming, imu_state, imu_whoami, imu_calibrated;
 uint32_t encoder_left_count, encoder_right_count;
 uint32_t nav_enabled, pc6_level, pc7_level;
} AppStats;
extern volatile AppStats app_stats;
void App_Init(void);
void App_LidarTaskStep(uint8_t has_block, uint32_t sequence, uint8_t half);
void App_ImuTaskStep(void);
void App_CommTaskStep(void);
void App_GetBluetoothDiagnostics(uint32_t *rx_bytes, uint32_t *valid_commands);
#endif
