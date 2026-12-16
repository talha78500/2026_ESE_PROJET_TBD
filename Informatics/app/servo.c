#include "servo.h"
#include "servo_drv.h"
#include <stdio.h>

static servo_drv_t     s_drv[SERVO_COUNT];
static servo_info_t    s_info[SERVO_COUNT];
static uint8_t         s_gripper_mask  = SERVO_GRIPPER_MASK_DEFAULT;
static gripper_state_t s_gripper_state = GRIPPER_STATE_RELEASED;

/* Rampe : impulsion reellement envoyee (s_cur_us, 0 = rien envoye) et consigne (s_tgt_us).
 * Le mouvement ne commence qu'a partir de s_start_ms (decalage S1 / S2). */
static uint16_t        s_cur_us[SERVO_COUNT];
static uint16_t        s_tgt_us[SERVO_COUNT];
static uint32_t        s_start_ms[SERVO_COUNT];
static uint32_t        s_last_ms;

static bool id_valid(servo_id_t id)
{
    return ((unsigned)id < SERVO_COUNT) && s_info[id].initialized;
}

static uint16_t angle_to_us(const servo_info_t *info, uint16_t angle_deg)
{
    if (angle_deg > SERVO_ANGLE_MAX_DEG) angle_deg = SERVO_ANGLE_MAX_DEG;
    uint32_t span = (uint32_t)info->max_us - (uint32_t)info->min_us;
    return (uint16_t)(info->min_us + ((angle_deg * span + (SERVO_ANGLE_MAX_DEG / 2U)) / SERVO_ANGLE_MAX_DEG));
}

static uint16_t us_to_angle(const servo_info_t *info, uint16_t pulse_us)
{
    if (pulse_us <= info->min_us) return 0U;
    if (pulse_us >= info->max_us) return SERVO_ANGLE_MAX_DEG;
    uint32_t span = (uint32_t)info->max_us - (uint32_t)info->min_us;
    return (uint16_t)(((uint32_t)(pulse_us - info->min_us) * SERVO_ANGLE_MAX_DEG + (span / 2U)) / span);
}

static void refresh_gripper_state(void)
{
    bool any_attached = false;
    bool all_open     = true;
    bool all_closed   = true;
    bool any_in_mask  = false;

    for (int i = 0; i < SERVO_COUNT; i++) {
        if ((s_gripper_mask & (1U << i)) == 0U) continue;
        any_in_mask = true;
        if (!s_info[i].attached) {
            all_open   = false;
            all_closed = false;
            continue;
        }
        any_attached = true;
        if (s_info[i].angle_deg != s_info[i].open_deg)  all_open   = false;
        if (s_info[i].angle_deg != s_info[i].close_deg) all_closed = false;
    }

    if (!any_in_mask || !any_attached) {
        s_gripper_state = GRIPPER_STATE_RELEASED;
    } else if (all_open) {
        s_gripper_state = GRIPPER_STATE_OPEN;
    } else if (all_closed) {
        s_gripper_state = GRIPPER_STATE_CLOSED;
    } else {
        s_gripper_state = GRIPPER_STATE_CUSTOM;
    }
}

bool servo_init(TIM_HandleTypeDef *htim_pwm)
{
    if (htim_pwm == NULL) return false;

    const uint32_t channels[SERVO_COUNT]    = { TIM_CHANNEL_1, TIM_CHANNEL_2 };
    const uint16_t open_defs[SERVO_COUNT]   = { SERVO_1_OPEN_DEG_DEFAULT, SERVO_2_OPEN_DEG_DEFAULT };
    const uint16_t close_defs[SERVO_COUNT]  = { SERVO_1_CLOSE_DEG_DEFAULT, SERVO_2_CLOSE_DEG_DEFAULT };

    for (int i = 0; i < SERVO_COUNT; i++) {
        const servo_drv_cfg_t cfg = {
            .htim    = htim_pwm,
            .channel = channels[i],
            .min_us  = SERVO_DRV_PULSE_MIN_US,
            .max_us  = SERVO_DRV_PULSE_MAX_US
        };
        if (!servo_drv_init(&s_drv[i], &cfg)) {
            return false;
        }
        s_info[i] = (servo_info_t){
            .initialized = true,
            .attached    = false,
            .angle_deg   = open_defs[i],
            .pulse_us    = 0U,
            .min_us      = SERVO_DRV_PULSE_MIN_US,
            .max_us      = SERVO_DRV_PULSE_MAX_US,
            .open_deg    = open_defs[i],
            .close_deg   = close_defs[i]
        };
    }

    s_gripper_mask  = (uint8_t)(SERVO_GRIPPER_MASK_DEFAULT & 0x03U);
    if (s_gripper_mask == 0U) s_gripper_mask = 0x01U;
    s_gripper_state = GRIPPER_STATE_RELEASED;
    return true;
}

static void output_us(servo_id_t id, uint16_t us)
{
    servo_drv_set_pulse_us(&s_drv[id], us);
    s_cur_us[id]        = servo_drv_get_pulse_us(&s_drv[id]);
    s_info[id].pulse_us = s_cur_us[id];
}

/* Fixe la consigne ; le mouvement est fait par servo_process() a partir de now + delay_ms. */
static bool move_to(servo_id_t id, uint16_t angle_deg, uint32_t delay_ms)
{
    if (!id_valid(id) || (angle_deg > SERVO_ANGLE_MAX_DEG)) return false;

    s_tgt_us[id]         = angle_to_us(&s_info[id], angle_deg);
    s_start_ms[id]       = HAL_GetTick() + delay_ms;
    s_info[id].attached  = true;
    s_info[id].angle_deg = angle_deg;     /* angle = consigne (pour status / etat pince) */
    if (SERVO_RAMP_US_PER_S == 0U && delay_ms == 0U) output_us(id, s_tgt_us[id]);
    refresh_gripper_state();
    return true;
}

bool servo_set_angle(servo_id_t id, uint16_t angle_deg)
{
    return move_to(id, angle_deg, 0U);
}

void servo_process(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt  = now - s_last_ms;
    s_last_ms = now;

    for (int i = 0; i < SERVO_COUNT; i++) {
        if (!s_info[i].initialized || !s_info[i].attached || s_tgt_us[i] == 0U) continue;
        if ((int32_t)(now - s_start_ms[i]) < 0) continue;            /* decalage pas encore ecoule */
        if (s_cur_us[i] == s_tgt_us[i]) continue;

        /* Premier mouvement apres un relachement : position inconnue -> on envoie la consigne. */
        if (s_cur_us[i] == 0U || SERVO_RAMP_US_PER_S == 0U) {
            output_us((servo_id_t)i, s_tgt_us[i]);
            continue;
        }
        uint32_t pas = (SERVO_RAMP_US_PER_S * dt) / 1000U;
        if (pas == 0U) pas = 1U;
        int32_t ecart = (int32_t)s_tgt_us[i] - (int32_t)s_cur_us[i];
        if ((uint32_t)(ecart < 0 ? -ecart : ecart) <= pas) {
            output_us((servo_id_t)i, s_tgt_us[i]);
        } else {
            output_us((servo_id_t)i, (uint16_t)((int32_t)s_cur_us[i] + (ecart > 0 ? (int32_t)pas : -(int32_t)pas)));
        }
    }
}

bool servo_set_pulse_us(servo_id_t id, uint16_t pulse_us)
{
    if (!id_valid(id)) return false;

    if (pulse_us == 0U) {
        servo_release(id);
        return true;
    }

    if ((pulse_us < s_info[id].min_us) || (pulse_us > s_info[id].max_us)) {
        return false;
    }

    output_us(id, pulse_us);              /* reglage direct en us : sans rampe */
    s_tgt_us[id]         = s_cur_us[id];
    s_info[id].attached  = true;
    s_info[id].angle_deg = us_to_angle(&s_info[id], s_info[id].pulse_us);
    refresh_gripper_state();
    return true;
}

void servo_release(servo_id_t id)
{
    if (!id_valid(id)) return;
    servo_drv_release(&s_drv[id]);
    s_info[id].attached = false;
    s_info[id].pulse_us = 0U;
    s_cur_us[id]        = 0U;
    s_tgt_us[id]        = 0U;
    refresh_gripper_state();
}

void servo_release_all(void)
{
    for (int i = 0; i < SERVO_COUNT; i++) {
        servo_release((servo_id_t)i);
    }
}

bool servo_set_positions(servo_id_t id, uint16_t open_deg, uint16_t close_deg)
{
    if (!id_valid(id) || (open_deg > SERVO_ANGLE_MAX_DEG) || (close_deg > SERVO_ANGLE_MAX_DEG)) {
        return false;
    }

    s_info[id].open_deg  = open_deg;
    s_info[id].close_deg = close_deg;
    refresh_gripper_state();
    return true;
}

bool servo_set_bounds_us(servo_id_t id, uint16_t min_us, uint16_t max_us)
{
    if (!id_valid(id) ||
        (min_us < 300U) ||
        (max_us > 2700U) ||
        (min_us >= max_us)) {
        return false;
    }

    s_info[id].min_us     = min_us;
    s_info[id].max_us     = max_us;
    s_drv[id].cfg.min_us  = min_us;
    s_drv[id].cfg.max_us  = max_us;

    if (s_info[id].attached) {
        return servo_set_angle(id, s_info[id].angle_deg);
    }
    return true;
}

bool servo_set_gripper_mask(uint8_t mask)
{
    mask &= 0x03U;
    if (mask == 0U) return false;
    s_gripper_mask = mask;
    refresh_gripper_state();
    return true;
}

uint8_t servo_get_gripper_mask(void)
{
    return s_gripper_mask;
}

bool servo_open(servo_id_t id)
{
    if (!id_valid(id)) return false;
    return servo_set_angle(id, s_info[id].open_deg);
}

bool servo_close(servo_id_t id)
{
    if (!id_valid(id)) return false;
    return servo_set_angle(id, s_info[id].close_deg);
}

/* Pince : les servos du masque demarrent l'un apres l'autre (SERVO_STAGGER_MS)
 * pour ne pas additionner leurs pics de courant sur le 5 V. */
static bool gripper_move(bool open)
{
    bool ok = true;
    uint32_t delay = 0U;
    for (int i = 0; i < SERVO_COUNT; i++) {
        if ((s_gripper_mask & (1U << i)) == 0U) continue;
        if (!id_valid((servo_id_t)i)) { ok = false; continue; }
        uint16_t deg = open ? s_info[i].open_deg : s_info[i].close_deg;
        if (!move_to((servo_id_t)i, deg, delay)) ok = false;
        delay += SERVO_STAGGER_MS;
    }
    return ok;
}

bool servo_gripper_open(void)
{
    return gripper_move(true);
}

bool servo_gripper_close(void)
{
    return gripper_move(false);
}

gripper_state_t servo_get_gripper_state(void)
{
    return s_gripper_state;
}

const servo_info_t* servo_get_info(servo_id_t id)
{
    if ((unsigned)id >= SERVO_COUNT) return NULL;
    return &s_info[id];
}

void servo_print_diagnostics(void)
{
    static const char *grip_str[] = { "RELACHEE", "OUVERTE", "FERMEE", "PERSONNALISEE" };
    static const char *pin_str[SERVO_COUNT] = { "PA11", "PA12" };
    const char *mask_str = (s_gripper_mask == 0x03U) ? "1+2" : ((s_gripper_mask == 0x02U) ? "2" : "1");

    printf("[SERVO] Pince : %s (mask=%s)\r\n", grip_str[s_gripper_state], mask_str);
    for (int i = 0; i < SERVO_COUNT; i++) {
        const servo_info_t *s = &s_info[i];
        if (!s->initialized) {
            printf("[SERVO] S%d (%s) : NON INIT\r\n", i + 1, pin_str[i]);
            continue;
        }
        printf("[SERVO] S%d (%s) : %u deg (%u us, %s) | Open=%u deg, Close=%u deg | Lim=[%u..%u us]\r\n",
               i + 1, pin_str[i],
               (unsigned)s->angle_deg, (unsigned)s->pulse_us,
               s->attached ? "ACTIF" : "RELACHE",
               (unsigned)s->open_deg, (unsigned)s->close_deg,
               (unsigned)s->min_us, (unsigned)s->max_us);
    }
}
