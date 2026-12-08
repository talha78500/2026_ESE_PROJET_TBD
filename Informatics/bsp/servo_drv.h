#ifndef BSP_SERVO_DRV_H
#define BSP_SERVO_DRV_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"

/**
 * @file servo_drv.h
 * @brief Couche BSP (Board Support Package) pour le pilotage PWM 50 Hz des servomoteurs.
 *        Utilise un timer STM32 configure a 1 us/tick (periode 20 000 us = 50 Hz).
 */

#define SERVO_DRV_FREQ_HZ       50U
#define SERVO_DRV_PERIOD_US     20000U
#define SERVO_DRV_PULSE_MIN_US  500U
#define SERVO_DRV_PULSE_MAX_US  2500U

typedef struct {
    TIM_HandleTypeDef *htim;     // Timer PWM (ex: &htim4)
    uint32_t           channel;  // TIM_CHANNEL_1, TIM_CHANNEL_2, ...
    uint16_t           min_us;   // Largeur min en us (0 => SERVO_DRV_PULSE_MIN_US)
    uint16_t           max_us;   // Largeur max en us (0 => SERVO_DRV_PULSE_MAX_US)
} servo_drv_cfg_t;

typedef struct {
    servo_drv_cfg_t cfg;
    uint16_t        pulse_us;    // Derniere impulsion appliquee (0 = relache)
    bool            attached;
} servo_drv_t;

/** @brief Configure le timer a 50 Hz (1 us/tick) si necessaire et demarre la sortie PWM a 0 (relachee) */
bool servo_drv_init(servo_drv_t * const me, const servo_drv_cfg_t *cfg);

/** @brief Applique une largeur d'impulsion en us (bornee entre min_us et max_us ; 0 relache le servo) */
void servo_drv_set_pulse_us(servo_drv_t * const me, uint16_t pulse_us);

/** @brief Coupe la generation d'impulsion (CCR = 0) pour relacher le couple du servomoteur */
void servo_drv_release(servo_drv_t * const me);

/** @brief Retourne la derniere largeur d'impulsion en us (0 si relache) */
uint16_t servo_drv_get_pulse_us(const servo_drv_t * const me);

/** @brief Indique si une impulsion valide est actuellement envoyee au servomoteur */
bool servo_drv_is_attached(const servo_drv_t * const me);

#endif /* BSP_SERVO_DRV_H */
