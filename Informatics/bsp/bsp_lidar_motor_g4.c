#include "bsp_lidar_motor.h"
#include "stm32g4xx_hal.h"

extern TIM_HandleTypeDef htim8;

#define LIDAR_MOTOR_PWM_HZ 10000U

static uint32_t get_tim8_clock_hz(void)
{
    uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
    /* On STM32G4, TIMxCLK equals PCLKx if APB prescaler == 1, otherwise 2 * PCLKx. */
    if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_HCLK_DIV1) {
        return pclk2 * 2U;
    }
    return pclk2;
}

int bsp_lidar_motor_start(void)
{
    if (htim8.Instance != TIM8) {
        return -1;
    }

    (void)HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);

    uint32_t tim_clk = get_tim8_clock_hz();
    if (tim_clk < LIDAR_MOTOR_PWM_HZ) {
        tim_clk = 170000000U;
    }

    uint32_t ticks = tim_clk / LIDAR_MOTOR_PWM_HZ;
    uint32_t psc = 0U;
    while ((ticks / (psc + 1U)) > 65536U) {
        psc++;
    }
    uint32_t arr = (ticks / (psc + 1U));
    if (arr > 0U) {
        arr -= 1U;
    }

    __HAL_TIM_SET_PRESCALER(&htim8, psc);
    __HAL_TIM_SET_AUTORELOAD(&htim8, arr);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0U);
    if (HAL_TIM_GenerateEvent(&htim8, TIM_EVENTSOURCE_UPDATE) != HAL_OK) {
        return -1;
    }

    if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1) != HAL_OK) {
        return -1;
    }

    __HAL_TIM_MOE_ENABLE(&htim8);
    return 0;
}

void bsp_lidar_motor_set_duty(uint16_t duty_permille)
{
    if (htim8.Instance != TIM8) {
        return;
    }

    if (duty_permille > 1000U) {
        duty_permille = 1000U;
    }

    uint32_t period_ticks = __HAL_TIM_GET_AUTORELOAD(&htim8) + 1U;
    uint32_t ccr = ((uint32_t)duty_permille * period_ticks + 500U) / 1000U;
    if (ccr > period_ticks) {
        ccr = period_ticks;
    }

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, ccr);
}
