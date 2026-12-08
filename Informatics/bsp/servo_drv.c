#include "servo_drv.h"
#include <stddef.h>

static uint32_t get_timer_clock_hz(const TIM_TypeDef *inst)
{
    uint32_t pclk;
    uint32_t ppre;

    if ((inst == TIM1) || (inst == TIM8) || (inst == TIM15) ||
        (inst == TIM16) || (inst == TIM17)) {
        pclk = HAL_RCC_GetPCLK2Freq();
        ppre = (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
    } else {
        pclk = HAL_RCC_GetPCLK1Freq();
        ppre = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    }

    // Sur STM32, si le diviseur APB est != 1 (ppre >= 4), l'horloge timer vaut 2 x PCLK
    return (ppre >= 4U) ? (pclk * 2U) : pclk;
}

static bool configure_timer_50hz(TIM_HandleTypeDef *htim)
{
    uint32_t tim_clk = get_timer_clock_hz(htim->Instance);
    uint32_t div_mhz = tim_clk / 1000000U;
    if ((div_mhz == 0U) || (div_mhz > 0x10000U)) {
        return false;
    }

    uint32_t target_psc = div_mhz - 1U;
    uint32_t target_arr = SERVO_DRV_PERIOD_US - 1U;

    if ((htim->Instance->PSC != target_psc) ||
        (__HAL_TIM_GET_AUTORELOAD(htim) != target_arr)) {
        __HAL_TIM_SET_PRESCALER(htim, target_psc);
        __HAL_TIM_SET_AUTORELOAD(htim, target_arr);
        // Force le rechargement immediat du prescaler et de l'autoreload
        HAL_TIM_GenerateEvent(htim, TIM_EVENTSOURCE_UPDATE);
    }

    return true;
}

bool servo_drv_init(servo_drv_t * const me, const servo_drv_cfg_t *cfg)
{
    if ((me == NULL) || (cfg == NULL) || (cfg->htim == NULL) || (cfg->htim->Instance == NULL)) {
        return false;
    }

    me->cfg = *cfg;
    if (me->cfg.min_us == 0U) me->cfg.min_us = SERVO_DRV_PULSE_MIN_US;
    if (me->cfg.max_us == 0U) me->cfg.max_us = SERVO_DRV_PULSE_MAX_US;
    if ((me->cfg.min_us >= me->cfg.max_us) || (me->cfg.max_us >= SERVO_DRV_PERIOD_US)) {
        return false;
    }

    if (!configure_timer_50hz(me->cfg.htim)) {
        return false;
    }

    me->pulse_us = 0U;
    me->attached = false;
    __HAL_TIM_SET_COMPARE(me->cfg.htim, me->cfg.channel, 0U);

    return (HAL_TIM_PWM_Start(me->cfg.htim, me->cfg.channel) == HAL_OK);
}

void servo_drv_set_pulse_us(servo_drv_t * const me, uint16_t pulse_us)
{
    if ((me == NULL) || (me->cfg.htim == NULL)) return;

    if (pulse_us == 0U) {
        servo_drv_release(me);
        return;
    }

    if (pulse_us < me->cfg.min_us) pulse_us = me->cfg.min_us;
    if (pulse_us > me->cfg.max_us) pulse_us = me->cfg.max_us;

    me->pulse_us = pulse_us;
    me->attached = true;
    __HAL_TIM_SET_COMPARE(me->cfg.htim, me->cfg.channel, pulse_us);
}

void servo_drv_release(servo_drv_t * const me)
{
    if ((me == NULL) || (me->cfg.htim == NULL)) return;
    me->pulse_us = 0U;
    me->attached = false;
    __HAL_TIM_SET_COMPARE(me->cfg.htim, me->cfg.channel, 0U);
}

uint16_t servo_drv_get_pulse_us(const servo_drv_t * const me)
{
    if (me == NULL) return 0U;
    return me->pulse_us;
}

bool servo_drv_is_attached(const servo_drv_t * const me)
{
    if (me == NULL) return false;
    return me->attached;
}
