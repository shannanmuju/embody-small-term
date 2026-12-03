#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#define FRAME_MAX_PAYLOAD 224U
#define FRAME_MAX_SIZE (FRAME_MAX_PAYLOAD + 16U)
#define MSG_LIDAR 1U
#define MSG_IMU 2U
#define MSG_STATS 3U
#define MSG_ROBOT 4U
#define MSG_MAP 5U
#define MSG_CONTROL 6U
#define MSG_FILTERED_SCAN 7U
typedef struct { uint16_t angle_q6, distance_q2; uint8_t quality, start; } LidarPoint;
typedef struct {
 uint8_t descriptor[7], record[5], desc_n, record_n, streaming;
 uint32_t invalid_bytes, rejected, valid, scans;
} LidarParser;
void lidar_parser_reset(LidarParser *p, int require_descriptor);
/* Returns 1 only for a valid, range-filtered point. Partial records survive calls. */
int lidar_feed(LidarParser *p, uint8_t byte, LidarPoint *point);
uint16_t crc16_ccitt(const uint8_t *p, size_t n);
size_t frame_encode(uint8_t *out, uint8_t type, uint32_t seq, uint32_t ms,
                    const uint8_t *payload, uint16_t length);
void put_u16(uint8_t *p, uint16_t v);
void put_u32(uint8_t *p, uint32_t v);
int16_t read_be_i16(const uint8_t *p);
float heading_step(float heading, float z_dps, float dt);
#endif
