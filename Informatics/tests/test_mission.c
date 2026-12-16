#include "mission.h"

#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(c, msg) do { if (c) printf("ok     : %s\n", msg); \
                           else { printf("ECHEC : %s\n", msg); ++failures; } } while (0)

/* Faux robot : le test choisit ce que "voient" les capteurs */
typedef struct {
    mission_result_t scan_result, motion_result;
    loc_color_t color;
    bool color_present;
    int stops, goes, closes, turns, backs, reads;
} fake_t;

static void f_pose(void *c, loc_pose_t *p) { (void)c; *p = (loc_pose_t){0, 0, 0}; }
static bool f_sensors(void *c) { (void)c; return true; }
static mission_result_t f_scan(void *c, uint32_t since, loc_detection_t *d, size_t *n)
{
    fake_t *f = c; (void)since;
    *n = 1; d[0] = (loc_detection_t){180.0f, 300.0f};   /* une canette devant */
    return f->scan_result;
}
static bool f_go(void *c, float x, float y, float s) { fake_t *f = c; (void)x; (void)y; (void)s; ++f->goes; return true; }
static bool f_turn(void *c, int d) { fake_t *f = c; (void)d; ++f->turns; return true; }
static bool f_back(void *c, int d) { fake_t *f = c; (void)d; ++f->backs; return true; }
static mission_result_t f_motion(void *c) { return ((fake_t *)c)->motion_result; }
static void f_stop(void *c) { ++((fake_t *)c)->stops; }
static bool f_grip(void *c, bool close) { fake_t *f = c; if (close) ++f->closes; return true; }
static bool f_cstart(void *c) { fake_t *f = c; ++f->reads; return f->color_present; }
static mission_result_t f_cpoll(void *c, loc_color_t *col) { *col = ((fake_t *)c)->color; return MISSION_OK; }
static void f_log(void *c, const char *s) { (void)c; (void)s; }

static fake_t fake;
static mission_ops_t ops = { &fake, f_pose, f_sensors, f_scan, f_go, f_turn, f_back,
                             f_motion, f_stop, f_grip, f_cstart, f_cpoll, f_log };
static loc_t loc;
static mission_t m;

static void setup(loc_color_t color, bool with_zone)
{
    const loc_config_t cfg = { -5000, 5000, -5000, 5000, 30, 58, 22, 100, false };
    loc_init(&loc, &cfg);
    if (with_zone) loc.zones[0] = (loc_zone_t){ 0, 500, 100, LOC_COLOR_RED, false };
    fake = (fake_t){ .scan_result = MISSION_OK, .motion_result = MISSION_OK,
                     .color = color, .color_present = true };
    mission_init(&m, &ops, &loc);
    (void)mission_start(&m, 0);
}

static void run_until_done(void)
{
    for (uint32_t t = 100; t < 200000 && mission_is_running(&m); t += 100) mission_tick(&m, t);
}

static void run_until(mission_state_t s)
{
    for (uint32_t t = 100; t < 200000 && m.state != s && mission_is_running(&m); t += 100) mission_tick(&m, t);
}

int main(void)
{
    setup(LOC_COLOR_RED, true); run_until_done();
    CHECK(m.state == ST_FIN_MISSION && loc.cans[0].status == LOC_CAN_DELIVERED, "canette rouge livree");
    CHECK(fake.closes == 1 && fake.goes == 3, "deux temps d'approche puis transport");

    setup(LOC_COLOR_BLUE, true); run_until_done();
    CHECK(m.state == ST_FIN_MISSION && loc.cans[0].status == LOC_CAN_IGNORED, "bleue ignoree");
    CHECK(fake.closes == 0 && fake.backs == 1, "bleue : jamais saisie, recul");

    setup(LOC_COLOR_UNKNOWN, true); run_until_done();
    CHECK(loc.cans[0].status == LOC_CAN_IGNORED && fake.reads == 3, "couleur incertaine : 3 essais");

    setup(LOC_COLOR_GREEN, true); run_until_done();
    CHECK(m.state == ST_DEFAUT, "zone verte non definie : defaut");

    setup(LOC_COLOR_RED, true); fake.motion_result = MISSION_FAIL; run_until_done();
    CHECK(m.state == ST_DEFAUT && fake.stops > 0, "mouvement interrompu : defaut et arret");

    setup(LOC_COLOR_RED, true); fake.motion_result = MISSION_BUSY; run_until_done();
    CHECK(m.state == ST_DEFAUT, "mouvement sans fin : delai depasse");

    setup(LOC_COLOR_RED, true); fake.scan_result = MISSION_FAIL; run_until_done();
    CHECK(m.state == ST_FIN_MISSION && fake.turns == 2, "rien vu : 2 repositionnements puis fin");

    setup(LOC_COLOR_RED, true); fake.color_present = false; run_until_done();
    CHECK(m.state == ST_DEFAUT && fake.closes == 0, "capteur absent : defaut");

    setup(LOC_COLOR_RED, true); run_until(ST_IDENTIFICATION); mission_abort(&m);
    int goes = fake.goes; mission_tick(&m, 300000);
    CHECK(m.state == ST_ATTENTE_DEPART && fake.goes == goes, "arret d'urgence : plus aucune action");

    printf("\n%s (%d echec(s))\n", failures ? "ECHEC" : "TOUT EST OK", failures);
    return failures != 0;
}
