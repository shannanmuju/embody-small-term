#include "motor_control.h"

#include "main.h"
#include "tim.h"
#include <math.h>

#define PWM_PRESCALER 0U
#define PWM_PERIOD 4499U
#define PWM_MAX_DUTY 0.95f
/* Positive deltas must represent forward rolling. Check both on the chassis. */
#define LEFT_ENCODER_SIGN 1
#define RIGHT_ENCODER_SIGN (-1)

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;

static uint32_t left_encoder_previous;
static uint32_t right_encoder_previous;
static uint32_t left_total_previous;
static uint32_t right_total_previous;
static int32_t left_encoder_total;
static int32_t right_encoder_total;
static int8_t previous_right_direction;
static int8_t previous_left_direction;
static uint8_t motor_ready;

static GPIO_InitTypeDef gpio_config(uint32_t pin, uint32_t alternate)
{
    GPIO_InitTypeDef gpio = { 0 };
    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = alternate;
    return gpio;
}

static GPIO_InitTypeDef encoder_gpio_config(uint32_t pin, uint32_t alternate)
{
    GPIO_InitTypeDef gpio = gpio_config(pin, alternate);
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    return gpio;
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
    GPIO_InitTypeDef gpio;

    if (timer->Instance == TIM4) {
        __HAL_RCC_TIM4_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        gpio = gpio_config(GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8,
                           GPIO_AF2_TIM4);
        HAL_GPIO_Init(GPIOB, &gpio);
    } else if (timer->Instance == TIM2) {
        __HAL_RCC_TIM2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio = gpio_config(GPIO_PIN_1, GPIO_AF1_TIM2);
        HAL_GPIO_Init(GPIOA, &gpio);
    }
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *timer)
{
    GPIO_InitTypeDef gpio;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    if (timer->Instance == TIM3) {
        __HAL_RCC_TIM3_CLK_ENABLE();
        gpio = encoder_gpio_config(GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM3);
        HAL_GPIO_Init(GPIOA, &gpio);
    } else if (timer->Instance == TIM8) {
        __HAL_RCC_TIM8_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();
        gpio = encoder_gpio_config(GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF3_TIM8);
        HAL_GPIO_Init(GPIOC, &gpio);
    }
}

static void configure_pwm_timer(TIM_HandleTypeDef *timer,
                                TIM_TypeDef *instance)
{
    timer->Instance = instance;
    timer->Init.Prescaler = PWM_PRESCALER;
    timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    timer->Init.Period = PWM_PERIOD;
    timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(timer) != HAL_OK) {
        Error_Handler();
    }
}

static void configure_pwm_channel(TIM_HandleTypeDef *timer, uint32_t channel)
{
    TIM_OC_InitTypeDef output = { 0 };
    output.OCMode = TIM_OCMODE_PWM1;
    output.Pulse = 0U;
    output.OCPolarity = TIM_OCPOLARITY_HIGH;
    output.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(timer, &output, channel) != HAL_OK) {
        Error_Handler();
    }
}

static void configure_encoder(TIM_HandleTypeDef *timer,
                              TIM_TypeDef *instance, uint32_t period)
{
    TIM_Encoder_InitTypeDef encoder = { 0 };
    TIM_MasterConfigTypeDef master = { 0 };

    timer->Instance = instance;
    timer->Init.Prescaler = 0U;
    timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    timer->Init.Period = period;
    timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    encoder.EncoderMode = TIM_ENCODERMODE_TI12;
    encoder.IC1Polarity = TIM_ICPOLARITY_RISING;
    encoder.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    encoder.IC1Prescaler = TIM_ICPSC_DIV1;
    encoder.IC1Filter = 4U;
    encoder.IC2Polarity = TIM_ICPOLARITY_RISING;
    encoder.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    encoder.IC2Prescaler = TIM_ICPSC_DIV1;
    encoder.IC2Filter = 4U;

    if (HAL_TIM_Encoder_Init(timer, &encoder) != HAL_OK) {
        Error_Handler();
    }
    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(timer, &master) != HAL_OK) {
        Error_Handler();
    }
}

static void set_bridge(TIM_HandleTypeDef *forward_timer, uint32_t forward_channel,
                       TIM_HandleTypeDef *reverse_timer, uint32_t reverse_channel,
                       float signed_duty, int8_t *previous_direction)
{
    const int8_t direction = (signed_duty > 0.0f) - (signed_duty < 0.0f);
    const float magnitude = fminf(fabsf(signed_duty), PWM_MAX_DUTY);
    const uint32_t compare = (uint32_t)(magnitude * (float)(PWM_PERIOD + 1U));

    if (direction != *previous_direction && *previous_direction != 0) {
        /* Give both preload registers time to latch zero before reversing. */
        __HAL_TIM_SET_COMPARE(forward_timer, forward_channel, 0U);
        __HAL_TIM_SET_COMPARE(reverse_timer, reverse_channel, 0U);
        *previous_direction = 0;
        return;
    }
    __HAL_TIM_SET_COMPARE(forward_timer, forward_channel, direction > 0 ? compare : 0U);
    __HAL_TIM_SET_COMPARE(reverse_timer, reverse_channel, direction < 0 ? compare : 0U);
    *previous_direction = direction;
}

void Motor_Init(void)
{
    configure_pwm_timer(&htim4, TIM4);
    configure_pwm_channel(&htim4, TIM_CHANNEL_1);
    configure_pwm_channel(&htim4, TIM_CHANNEL_2);
    configure_pwm_channel(&htim4, TIM_CHANNEL_3);
    configure_pwm_timer(&htim2, TIM2);
    configure_pwm_channel(&htim2, TIM_CHANNEL_2);

    configure_encoder(&htim3, TIM3, 0xFFFFU);
    configure_encoder(&htim8, TIM8, 0xFFFFU);

    if ((HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK) ||
        (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK) ||
        (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK)) {
        Error_Handler();
    }

    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    __HAL_TIM_SET_COUNTER(&htim8, 0U);
    left_encoder_previous = 0U;
    right_encoder_previous = 0U;
    left_total_previous = 0U;
    right_total_previous = 0U;
    left_encoder_total = 0;
    right_encoder_total = 0;
    motor_ready = 1U;
    Motor_Stop();
}

void Motor_SetDuty(float left, float right)
{
    if (!motor_ready || !isfinite(left) || !isfinite(right)) {
        Motor_Stop();
        return;
    }
    /* Bridge A drives the right wheel. Bridge B is reversed on this chassis. */
    set_bridge(&htim4, TIM_CHANNEL_1, &htim2, TIM_CHANNEL_2, right,
               &previous_right_direction);
    set_bridge(&htim4, TIM_CHANNEL_2, &htim4, TIM_CHANNEL_3, -left,
               &previous_left_direction);
}

void Motor_Stop(void)
{
    previous_left_direction = 0;
    previous_right_direction = 0;
    if (htim4.Instance == TIM4) {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0U);
    }
    if (htim2.Instance == TIM2) {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0U);
    }
    if (htim4.Instance == TIM4) {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
    }
}

static int32_t delta16(uint16_t current, uint16_t previous)
{
    const uint16_t delta = (uint16_t)(current - previous);
    return (delta <= INT16_MAX) ? (int32_t)delta
                                : (int32_t)delta - 0x10000;
}

static void update_encoder_totals(int32_t *left_delta, int32_t *right_delta)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t left_count = __HAL_TIM_GET_COUNTER(&htim3);
    const uint32_t right_count = __HAL_TIM_GET_COUNTER(&htim8);
    const int32_t left_change = LEFT_ENCODER_SIGN * delta16((uint16_t)left_count,
                                        (uint16_t)left_total_previous);
    const int32_t right_change = RIGHT_ENCODER_SIGN * delta16((uint16_t)right_count,
                                         (uint16_t)right_total_previous);

    left_total_previous = left_count;
    right_total_previous = right_count;
    left_encoder_total += left_change;
    right_encoder_total += right_change;
    if (left_delta != 0) {
        *left_delta = left_change;
    }
    if (right_delta != 0) {
        *right_delta = right_change;
    }
    if (primask == 0U) {
        __enable_irq();
    }
}

void Motor_TakeEncoderDeltas(int32_t *left_edges, int32_t *right_edges)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t left_count = __HAL_TIM_GET_COUNTER(&htim3);
    const uint32_t right_count = __HAL_TIM_GET_COUNTER(&htim8);
    const int32_t left_change = LEFT_ENCODER_SIGN * delta16((uint16_t)left_count,
                                        (uint16_t)left_encoder_previous);
    const int32_t right_change = RIGHT_ENCODER_SIGN * delta16((uint16_t)right_count,
                                         (uint16_t)right_encoder_previous);
    left_encoder_previous = left_count;
    right_encoder_previous = right_count;
    if (left_edges != 0) {
        *left_edges = left_change;
    }
    if (right_edges != 0) {
        *right_edges = right_change;
    }
    if (primask == 0U) {
        __enable_irq();
    }
}

void Motor_GetEncoderCounts(int32_t *left_count, int32_t *right_count)
{
    update_encoder_totals(0, 0);
    if (left_count != 0) {
        *left_count = left_encoder_total;
    }
    if (right_count != 0) {
        *right_count = right_encoder_total;
    }
}

uint8_t Motor_GetEncoderInputLevels(void)
{
    uint8_t levels = 0U;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6) == GPIO_PIN_SET) levels |= 1U;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7) == GPIO_PIN_SET) levels |= 2U;
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET) levels |= 4U;
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET) levels |= 8U;
    return levels;
}

uint8_t Motor_IsReady(void)
{
    return motor_ready;
}
