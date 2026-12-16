#ifndef APP_SERVO_H
#define APP_SERVO_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"

/**
 * @file servo.h
 * @brief Couche Applicative (APP) pour les servomoteurs et la pince attrape-canette.
 *        Orchestre SERVO1 (PA11 / TIM4_CH1) et SERVO2 (PA12 / TIM4_CH2) via servo_drv.
 */

#ifndef SERVO_ANGLE_MAX_DEG
#define SERVO_ANGLE_MAX_DEG         180U
#endif

#ifndef SERVO_1_OPEN_DEG_DEFAULT
#define SERVO_1_OPEN_DEG_DEFAULT    40U
#endif
#ifndef SERVO_1_CLOSE_DEG_DEFAULT
#define SERVO_1_CLOSE_DEG_DEFAULT   120U
#endif

#ifndef SERVO_2_OPEN_DEG_DEFAULT
#define SERVO_2_OPEN_DEG_DEFAULT    40U
#endif
#ifndef SERVO_2_CLOSE_DEG_DEFAULT
#define SERVO_2_CLOSE_DEG_DEFAULT   120U
#endif

/* Masque par defaut des servos pilotes par open/close sans argument (0x01=S1, 0x02=S2, 0x03=S1+S2) */
#ifndef SERVO_GRIPPER_MASK_DEFAULT
#define SERVO_GRIPPER_MASK_DEFAULT  0x03U
#endif

/* Anti pic de courant : les servos rejoignent leur consigne progressivement (rampe)
 * au lieu de sauter d'un coup, et le servo 2 de la pince demarre apres le servo 1.
 * SERVO_RAMP_US_PER_S = 0 -> mouvement instantane (ancien comportement). */
#ifndef SERVO_RAMP_US_PER_S
#define SERVO_RAMP_US_PER_S         3000U   /* 3000 us/s : ~90 deg en 0,33 s (plage 500..2500 us) */
#endif
#ifndef SERVO_STAGGER_MS
#define SERVO_STAGGER_MS            150U    /* decalage entre S1 et S2 pour open/close de la pince */
#endif

typedef enum {
    SERVO_1 = 0,
    SERVO_2,
    SERVO_COUNT
} servo_id_t;

typedef enum {
    GRIPPER_STATE_RELEASED = 0,
    GRIPPER_STATE_OPEN,
    GRIPPER_STATE_CLOSED,
    GRIPPER_STATE_CUSTOM
} gripper_state_t;

typedef struct {
    bool     initialized;
    bool     attached;
    uint16_t angle_deg;
    uint16_t pulse_us;
    uint16_t min_us;
    uint16_t max_us;
    uint16_t open_deg;
    uint16_t close_deg;
} servo_info_t;

/** @brief Initialise les 2 servomoteurs sur le timer fourni (ex: &htim4 -> PA11/PA12) */
bool servo_init(TIM_HandleTypeDef *htim_pwm);

/** @brief Positionne un servomoteur en degres (0..SERVO_ANGLE_MAX_DEG) */
bool servo_set_angle(servo_id_t id, uint16_t angle_deg);

/** @brief A appeler periodiquement (RobotTask, 5 ms) : fait avancer les rampes des servos */
void servo_process(void);

/** @brief Positionne un servomoteur directement par largeur d'impulsion en us (0 = relache, sans rampe) */
bool servo_set_pulse_us(servo_id_t id, uint16_t pulse_us);

/** @brief Relache un servomoteur (coupe les impulsions PWM) */
void servo_release(servo_id_t id);

/** @brief Relache tous les servomoteurs */
void servo_release_all(void);

/** @brief Configure les angles memorises Ouvert / Ferme d'un servomoteur (0..180 deg) */
bool servo_set_positions(servo_id_t id, uint16_t open_deg, uint16_t close_deg);

/** @brief Configure la plage PWM en microsecondes d'un servomoteur (ex: 500..2500 ou 1000..2000) */
bool servo_set_bounds_us(servo_id_t id, uint16_t min_us, uint16_t max_us);

/** @brief Definit le masque des servos actifs pour la pince (bit0 = S1, bit1 = S2) */
bool servo_set_gripper_mask(uint8_t mask);

/** @brief Retourne le masque courant de la pince */
uint8_t servo_get_gripper_mask(void);

/** @brief Deplace un servomoteur vers sa position Ouverte memorisee */
bool servo_open(servo_id_t id);

/** @brief Deplace un servomoteur vers sa position Fermee memorisee */
bool servo_close(servo_id_t id);

/** @brief Ouvre la pince (tous les servos du masque pince vers leur position Ouverte) */
bool servo_gripper_open(void);

/** @brief Ferme la pince (tous les servos du masque pince vers leur position Fermee) */
bool servo_gripper_close(void);

/** @brief Retourne l'etat logique actuel de la pince */
gripper_state_t servo_get_gripper_state(void);

/** @brief Retourne les informations d'un servomoteur (NULL si id invalide) */
const servo_info_t* servo_get_info(servo_id_t id);

/** @brief Affiche l'etat des servomoteurs et des positions Ouverte / Fermee sur la console */
void servo_print_diagnostics(void);

#endif /* APP_SERVO_H */
