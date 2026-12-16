#ifndef APP_MISSION_H
#define APP_MISSION_H

/* FSM de mission (voir docs/diagrams/03_State_machine.md).
 * Logique pure : aucun appel HAL. Le robot est pilote a travers mission_ops_t,
 * ce qui permet de tester la mission sur PC (tests/test_mission.c). */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "localization.h"

typedef enum {
    ST_ATTENTE_DEPART = 0,
    ST_DETECTION,
    ST_REPOSITIONNEMENT,
    ST_SELECTION,
    ST_APPROCHE,          /* premiere partie du trajet */
    ST_REVISEE,           /* arret et nouveau scan avant la fin */
    ST_APPROCHE_FINALE,
    ST_IDENTIFICATION,
    ST_SAISIE,
    ST_TRANSPORT,
    ST_DEPOT,
    ST_RECUL,
    ST_FIN_MISSION,
    ST_DEFAUT
} mission_state_t;

typedef enum { MISSION_BUSY = 0, MISSION_OK, MISSION_FAIL } mission_result_t;

/* Actions fournies par le robot (ou par le test). Aucune n'est bloquante. */
typedef struct {
    void *ctx;
    void (*get_pose)(void *ctx, loc_pose_t *pose);
    bool (*sensors_start)(void *ctx);
    /* MISSION_OK quand un scan fait robot arrete, apres since_ms, est disponible */
    mission_result_t (*scan)(void *ctx, uint32_t since_ms, loc_detection_t *dets, size_t *n);
    bool (*go_to)(void *ctx, float x_mm, float y_mm, float standoff_mm);
    bool (*turn)(void *ctx, int deg);
    bool (*back)(void *ctx, int mm);
    mission_result_t (*motion)(void *ctx);
    void (*stop)(void *ctx);
    bool (*gripper)(void *ctx, bool close);
    bool (*color_start)(void *ctx);
    mission_result_t (*color_poll)(void *ctx, loc_color_t *color);
    void (*log)(void *ctx, const char *message);
} mission_ops_t;

typedef struct {
    const mission_ops_t *ops;
    loc_t          *loc;          /* memoire des canettes et zones de depot */
    mission_state_t state;
    uint32_t        entered_ms;
    int             target;       /* indice de la canette visee, -1 si aucune */
    int             tries;        /* essais dans l'etat courant */
    int             relocations;  /* repositionnements faits */
} mission_t;

#define MISSION_STANDOFF_MM       200.0f  /* TODO : position de la pince / du capteur */
#define MISSION_REVISE_MM         120.0f  /* le nouveau scan se fait a standoff + 120 */
#define MISSION_GRIPPER_MS        800U
#define MISSION_SCAN_TIMEOUT_MS   4000U
#define MISSION_MOVE_TIMEOUT_MS   15000U
#define MISSION_COLOR_TIMEOUT_MS  3000U
#define MISSION_MAX_RELOCATIONS   2
#define MISSION_RELOCATION_DEG    90
#define MISSION_MAX_COLOR_TRIES   3
#define MISSION_BACK_MM           150

void mission_init(mission_t *m, const mission_ops_t *ops, loc_t *loc);
bool mission_start(mission_t *m, uint32_t now_ms);
void mission_abort(mission_t *m);                 /* arret d'urgence, depuis tout etat */
void mission_tick(mission_t *m, uint32_t now_ms); /* a appeler periodiquement */
bool mission_is_running(const mission_t *m);
const char *mission_state_name(mission_state_t state);

#endif /* APP_MISSION_H */
