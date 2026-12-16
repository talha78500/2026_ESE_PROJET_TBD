#include "mission.h"

static const char *const state_names[] = {
    "ATTENTE_DEPART", "DETECTION", "REPOSITIONNEMENT", "SELECTION", "APPROCHE",
    "REVISEE", "APPROCHE_FINALE", "IDENTIFICATION", "SAISIE", "TRANSPORT",
    "DEPOT", "RECUL", "FIN_MISSION", "DEFAUT"
};

const char *mission_state_name(mission_state_t state)
{
    return state_names[state];
}

static void say(mission_t *m, const char *message)
{
    m->ops->log(m->ops->ctx, message);
}

static void fault(mission_t *m, const char *why)
{
    m->ops->stop(m->ops->ctx);
    m->state = ST_DEFAUT;
    say(m, why);
}

static const loc_zone_t *zone_for(const loc_t *loc, loc_color_t color)
{
    for (int i = 0; i < LOC_MAX_ZONES; ++i) {
        if (loc->zones[i].radius_mm > 0.0f && loc->zones[i].color == color) {
            return &loc->zones[i];
        }
    }
    return NULL;
}

/* Change d'etat et lance l'action d'entree */
static void enter(mission_t *m, mission_state_t next, uint32_t now_ms)
{
    const mission_ops_t *o = m->ops;
    m->state = next;
    m->entered_ms = now_ms;
    say(m, mission_state_name(next));

    switch (next) {
    case ST_REPOSITIONNEMENT:
        if (!o->turn(o->ctx, MISSION_RELOCATION_DEG)) fault(m, "rotation refusee");
        break;

    case ST_SELECTION: {
        loc_pose_t pose;
        o->get_pose(o->ctx, &pose);
        m->target = loc_select_nearest(m->loc, &pose);
        break;
    }
    case ST_APPROCHE:
    case ST_APPROCHE_FINALE: {
        float standoff = MISSION_STANDOFF_MM +
                         ((next == ST_APPROCHE) ? MISSION_REVISE_MM : 0.0f);
        const loc_can_t *can = &m->loc->cans[m->target];
        if (!o->gripper(o->ctx, false) ||
            !o->go_to(o->ctx, can->x_mm, can->y_mm, standoff)) {
            fault(m, "approche refusee");
        }
        break;
    }
    case ST_IDENTIFICATION:
        if (!o->color_start(o->ctx)) fault(m, "capteur couleur absent");
        break;

    case ST_SAISIE:
        if (!o->gripper(o->ctx, true)) fault(m, "pince indisponible");
        break;

    case ST_TRANSPORT: {
        const loc_zone_t *z = zone_for(m->loc, m->loc->cans[m->target].color);
        if (z == NULL) {
            fault(m, "zone de depot non definie pour cette couleur");
        } else if (!o->go_to(o->ctx, z->x_mm, z->y_mm, MISSION_STANDOFF_MM)) {
            fault(m, "transport refuse");
        }
        break;
    }
    case ST_DEPOT:
        if (!o->gripper(o->ctx, false)) fault(m, "pince indisponible");
        break;

    case ST_RECUL:
        if (!o->back(o->ctx, MISSION_BACK_MM)) fault(m, "recul refuse");
        break;

    case ST_FIN_MISSION:
    case ST_DEFAUT:
        o->stop(o->ctx);
        break;

    default:
        break;
    }
}

void mission_init(mission_t *m, const mission_ops_t *ops, loc_t *loc)
{
    *m = (mission_t){ .ops = ops, .loc = loc, .state = ST_ATTENTE_DEPART, .target = -1 };
}

bool mission_is_running(const mission_t *m)
{
    return m->state != ST_ATTENTE_DEPART && m->state != ST_FIN_MISSION &&
           m->state != ST_DEFAUT;
}

bool mission_start(mission_t *m, uint32_t now_ms)
{
    if (mission_is_running(m) || !m->ops->sensors_start(m->ops->ctx)) return false;
    m->relocations = 0;
    m->tries = 0;
    m->target = -1;
    enter(m, ST_DETECTION, now_ms);
    return true;
}

void mission_abort(mission_t *m)
{
    if (!mission_is_running(m)) return;
    m->ops->stop(m->ops->ctx);
    m->state = ST_ATTENTE_DEPART;
    say(m, "mission arretee");
}

/* Attend la fin d'un mouvement, puis passe a l'etat suivant */
static void after_motion(mission_t *m, mission_state_t next, uint32_t now_ms)
{
    mission_result_t r = m->ops->motion(m->ops->ctx);
    if (r == MISSION_OK) {
        enter(m, next, now_ms);
    } else if (r == MISSION_FAIL) {
        fault(m, "mouvement interrompu");
    } else if (now_ms - m->entered_ms > MISSION_MOVE_TIMEOUT_MS) {
        fault(m, "mouvement trop long");
    }
}

/* MISSION_OK si un scan a ete integre a la memoire */
static mission_result_t read_scan(mission_t *m)
{
    loc_detection_t dets[LOC_MAX_CANS];
    size_t n = 0;
    mission_result_t r = m->ops->scan(m->ops->ctx, m->entered_ms, dets, &n);
    if (r == MISSION_OK) {
        loc_pose_t pose;
        m->ops->get_pose(m->ops->ctx, &pose);
        (void)loc_update_from_scan(m->loc, &pose, dets, n);
    }
    return r;
}

/* Abandonne la canette visee : elle ne sera plus choisie */
static void give_up(mission_t *m, uint32_t now_ms, const char *why)
{
    say(m, why);
    loc_set_status(m->loc, m->target, LOC_CAN_IGNORED);
    enter(m, ST_RECUL, now_ms);
}

void mission_tick(mission_t *m, uint32_t now_ms)
{
    const uint32_t elapsed = now_ms - m->entered_ms;

    switch (m->state) {
    case ST_DETECTION: {
        mission_result_t r = read_scan(m);
        if (r == MISSION_BUSY && elapsed <= MISSION_SCAN_TIMEOUT_MS) break;
        if (r == MISSION_FAIL || r == MISSION_BUSY) {
            say(m, "scan inexploitable");
        }
        loc_pose_t pose;
        m->ops->get_pose(m->ops->ctx, &pose);
        if (loc_select_nearest(m->loc, &pose) >= 0) {
            enter(m, ST_SELECTION, now_ms);
        } else if (m->relocations < MISSION_MAX_RELOCATIONS) {
            ++m->relocations;
            enter(m, ST_REPOSITIONNEMENT, now_ms);
        } else {
            enter(m, ST_FIN_MISSION, now_ms);
        }
        break;
    }
    case ST_REPOSITIONNEMENT:
        after_motion(m, ST_DETECTION, now_ms);
        break;

    case ST_SELECTION:
        m->tries = 0;
        enter(m, (m->target >= 0) ? ST_APPROCHE : ST_FIN_MISSION, now_ms);
        break;

    case ST_APPROCHE:
        after_motion(m, ST_REVISEE, now_ms);
        break;

    case ST_REVISEE:
        /* Sans nouveau scan, on garde la derniere position connue */
        if (read_scan(m) != MISSION_BUSY || elapsed > MISSION_SCAN_TIMEOUT_MS) {
            enter(m, ST_APPROCHE_FINALE, now_ms);
        }
        break;

    case ST_APPROCHE_FINALE:
        after_motion(m, ST_IDENTIFICATION, now_ms);
        break;

    case ST_IDENTIFICATION: {
        loc_color_t color = LOC_COLOR_UNKNOWN;
        mission_result_t r = m->ops->color_poll(m->ops->ctx, &color);
        if (r == MISSION_BUSY) {
            if (elapsed > MISSION_COLOR_TIMEOUT_MS) fault(m, "capteur couleur muet");
        } else if (r == MISSION_FAIL || color == LOC_COLOR_UNKNOWN) {
            if (++m->tries < MISSION_MAX_COLOR_TRIES) {
                enter(m, ST_IDENTIFICATION, now_ms);
            } else {
                give_up(m, now_ms, "couleur incertaine, canette ignoree");
            }
        } else {
            loc_set_color(m->loc, m->target, color);
            if (color == LOC_COLOR_BLUE) {
                give_up(m, now_ms, "canette bleue ignoree");
            } else {
                enter(m, ST_SAISIE, now_ms);
            }
        }
        break;
    }
    case ST_SAISIE:
        if (elapsed >= MISSION_GRIPPER_MS) enter(m, ST_TRANSPORT, now_ms);
        break;

    case ST_TRANSPORT:
        after_motion(m, ST_DEPOT, now_ms);
        break;

    case ST_DEPOT:
        if (elapsed >= MISSION_GRIPPER_MS) {
            loc_set_status(m->loc, m->target, LOC_CAN_DELIVERED);
            enter(m, ST_RECUL, now_ms);
        }
        break;

    case ST_RECUL:
        after_motion(m, ST_SELECTION, now_ms);
        break;

    default:
        break;
    }
}
