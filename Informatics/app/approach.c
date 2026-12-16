#include "approach.h"
#include "localization.h"
#include "motor.h"

#include <stdint.h>
#include <stdio.h>

#define APPROACH_SPEED_PERMILLE   300U
#define APPROACH_MIN_TURN_DEG     3.0f     /* en dessous, on ne tourne pas */
#define APPROACH_MAX_TRAVEL_MM    1500.0f  /* securite. TODO : diagonale de la table */

typedef enum { APPROACH_IDLE = 0, APPROACH_TURNING, APPROACH_DRIVING } approach_state_t;

static approach_state_t s_state = APPROACH_IDLE;
static uint32_t         s_move_id;      /* mouvement lance par l'approche */
static float            s_x_mm, s_y_mm, s_standoff_mm;
static bool             s_succeeded;

static void current_aim(float *dist_mm, float *turn_deg)
{
    const motor_odom_t *odom = motor_get_odom();
    const loc_pose_t pose = { odom->x_mm, odom->y_mm, odom->theta_rad };
    loc_aim(&pose, s_x_mm, s_y_mm, dist_mm, turn_deg);
}

static void finish(const char *message, bool succeeded)
{
    s_succeeded = succeeded;
    s_state = APPROACH_IDLE;
    printf("\r\n[GOTO] %s\r\n", message);
}

/* Avance de ce qu'il reste, recalcule apres la rotation */
static bool start_drive(void)
{
    float dist, turn;
    current_aim(&dist, &turn);

    int32_t travel = (int32_t)(dist - s_standoff_mm);
    if (travel <= 0) {
        finish("Deja assez pres", true);
        return true;
    }
    if (!motor_move_distance_mm(travel, APPROACH_SPEED_PERMILLE)) {
        finish("Moteurs indisponibles", false);
        return false;
    }
    s_move_id = motor_get_move_id();
    s_state = APPROACH_DRIVING;
    return true;
}

bool approach_start(float x_mm, float y_mm, float standoff_mm)
{
    if (s_state != APPROACH_IDLE || motor_is_moving()) return false;
    s_succeeded = false;

    s_x_mm = x_mm;
    s_y_mm = y_mm;
    s_standoff_mm = standoff_mm;

    float dist, turn;
    current_aim(&dist, &turn);
    if (dist - standoff_mm > APPROACH_MAX_TRAVEL_MM) return false;

    printf("[GOTO] Cible a %.0f mm, rotation %.0f deg\r\n", (double)dist, (double)turn);

    if (turn > APPROACH_MIN_TURN_DEG || turn < -APPROACH_MIN_TURN_DEG) {
        int32_t deg = (int32_t)(turn + ((turn > 0.0f) ? 0.5f : -0.5f));
        if (!motor_turn_angle_deg(deg, APPROACH_SPEED_PERMILLE)) return false;
        s_move_id = motor_get_move_id();
        s_state = APPROACH_TURNING;
        return true;
    }
    return start_drive();
}

void approach_process(void)
{
    if (s_state == APPROACH_IDLE) return;

    /* Une autre commande a lance un mouvement : on lui laisse la main */
    if (motor_get_move_id() != s_move_id) {
        finish("Annule par une autre commande", false);
        return;
    }
    if (motor_is_moving()) return;

    /* stop, blocage, batterie ou OTA : ne surtout pas enchainer */
    if (!motor_last_move_completed()) {
        finish("Interrompu avant la fin", false);
        return;
    }

    if (s_state == APPROACH_TURNING) {
        (void)start_drive();
    } else {
        finish("Arrive", true);
    }
}

bool approach_succeeded(void)
{
    return s_succeeded;
}

bool approach_is_active(void)
{
    return s_state != APPROACH_IDLE;
}
