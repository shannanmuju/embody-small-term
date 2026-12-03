#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

void Motor_Init(void);
void Motor_Stop(void);
/* Signed, normalized PWM duties. Positive commands roll forward. */
void Motor_SetDuty(float left, float right);
/* Returns signed quadrature count deltas since the previous call. */
void Motor_TakeEncoderDeltas(int32_t *left_edges, int32_t *right_edges);
void Motor_GetEncoderCounts(int32_t *left_count, int32_t *right_count);
/* Bit 0/1 are left A/B; bit 2/3 are right A/B. */
uint8_t Motor_GetEncoderInputLevels(void);
uint8_t Motor_IsReady(void);

#endif
