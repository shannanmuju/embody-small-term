#ifndef APP_CONFIG_H
#define APP_CONFIG_H
/* Change these here, not in generated peripheral files. */
#define APP_USB_TELEMETRY 0 /* 0: HC-04 on USART3, 1: ST-Link VCP USART2 */
#define APP_BT_BAUD 115200U /* Must match the HC-04's saved UART setting. */
#define APP_USB_BAUD 115200U
#define APP_IMU_HZ 100U /* TIM6 period is overridden consistently in App_Init. */
#define APP_IMU_SEND_MS 50U
#define APP_LIDAR_DECIMATION 5U /* Decode all points, send one in five valid points. */
#define APP_DMA_SIZE 2048U /* two 1024-byte halves; intentionally not divisible by 5 */
#ifndef MAZE_SELF_MASK_MM
#define MAZE_SELF_MASK_MM 50U
#endif
#define APP_LIDAR_MIN_MM MAZE_SELF_MASK_MM
#define APP_LIDAR_MAX_MM 12000U
#define APP_GYRO_Z_SIGN (-1.0f) /* Installed MPU6050: verified CCW rotation must increase yaw. */
#define APP_CAL_SAMPLES 120U
#define APP_CAL_MAX_RAW_DPS 30.0f /* Allows MPU6050 static zero-rate offset. */
#define APP_CAL_GYRO_STD_DPS 1.20f
#define APP_CAL_ACCEL_STD_G 0.12f
#define APP_LIDAR_MOTOR_RPM 600U /* C1 nominal 10 Hz. */
/* Optional motion-confirmed self-echo suppression before mapping and clearance checks. */
#ifndef APP_LIDAR_CABLE_FILTER
#define APP_LIDAR_CABLE_FILTER 1
#endif
/* Bench mode keeps exploring or waiting for a route until STOP. Set 120000 for a timed run. */
#ifndef APP_MAZE_MISSION_TIMEOUT_MS
#define APP_MAZE_MISSION_TIMEOUT_MS 0U
#endif
#define APP_HOST_TIMEOUT_MS 6000U /* PC sends GO newline every 2 seconds. */
/* Optional external analog hardware, disabled for the existing wiring. */
#ifndef APP_ANALOG_INPUTS
#define APP_ANALOG_INPUTS 0
#endif
#define APP_TX_QUEUE 16U
#define APP_POINT_QUEUE 256U
#endif
