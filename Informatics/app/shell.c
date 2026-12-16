#include "shell.h"
#include "uart_console.h"
#include "motor.h"
#include "servo.h"
#include "lidar_app.h"
#include "localization.h"
#include "approach.h"
#include "color_id.h"
#include "color_reader.h"
#include "mission_robot.h"
#include "power.h"
#include "battery.h"
#include "ota.h"
#include "ia_policy.h"
#include "ia_drive.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SHELL_PROMPT  "> "

typedef int (*shell_handler_t)(int argc, char **argv);

typedef struct {
    const char     *name;
    const char     *usage;
    const char     *help;
    shell_handler_t fn;
} shell_cmd_t;

static char    s_line[SHELL_LINE_MAX];
static uint8_t s_len;
static char    s_prev;

/* ------------------------------------------------------------------------- */
/* Utilitaires de parsing                                                     */
/* ------------------------------------------------------------------------- */

static bool parse_long(const char *s, long *out){
    char *end = NULL;
    long  v   = strtol(s, &end, 10);
    if (end == s || *end != '\0') return false;
    *out = v;
    return true;
}

static bool parse_float(const char *s, float *out){
    char *end = NULL;
    float v   = strtof(s, &end);
    if (end == s || *end != '\0') return false;
    *out = v;
    return true;
}

/* "1" -> MOTOR_1, "2" -> MOTOR_2 */
static bool parse_motor_id(const char *s, motor_id_t *id){
    long v;
    if (!parse_long(s, &v) || v < 1 || v > (long)MOTOR_COUNT) return false;
    *id = (motor_id_t)(v - 1);
    return true;
}

/* ------------------------------------------------------------------------- */
/* Commandes                                                                  */
/* ------------------------------------------------------------------------- */

static int cmd_help(int argc, char **argv);

static int cmd_motor(int argc, char **argv){
    long speed;

    if (argc == 2 && (strcmp(argv[1], "diag") == 0 || strcmp(argv[1], "status") == 0)) {
        motor_print_diagnostics();
        return 0;
    }

    if (argc != 3 || !parse_long(argv[2], &speed)) {
        printf("Usage : motor <1|2|all> <-1000..1000> | motor diag\r\n");
        return -1;
    }
    if (speed < -1000 || speed > 1000) {
        printf("Erreur : vitesse hors limites (-1000..1000)\r\n");
        return -1;
    }

    if (strcmp(argv[1], "all") == 0) {
        if (!motor_drive((int16_t)speed)) {
            printf("Erreur : moteurs non initialises ou driver en veille\r\n");
            return -1;
        }
        printf("Moteurs all -> consigne: %ld (trim=%+d)\r\n", speed, motor_get_trim());
        return 0;
    }

    motor_id_t id;
    if (!parse_motor_id(argv[1], &id)) {
        printf("Usage : motor <1|2|all> <-1000..1000>\r\n");
        return -1;
    }
    if (!motor_set_speed(id, (int16_t)speed)) {
        printf("Erreur : moteur non initialise ou driver en veille\r\n");
        return -1;
    }
    printf("Moteur %d -> %ld\r\n", (int)id + 1, speed);
    return 0;
}

static int cmd_stop(int argc, char **argv){
    ia_drive_stop();   /* sinon l'IA relance les moteurs 100 ms plus tard */
    motor_id_t id;

    if (argc == 1 || (argc == 2 && strcmp(argv[1], "all") == 0)) {
        mission_robot_stop();
        motor_stop_all();
        printf("Tous les moteurs arretes\r\n");
        return 0;
    }
    if (argc == 2 && parse_motor_id(argv[1], &id)) {
        motor_stop(id);
        printf("Moteur %d arrete\r\n", (int)id + 1);
        return 0;
    }
    printf("Usage : stop [1|2|all]\r\n");
    return -1;
}

static int cmd_brake(int argc, char **argv){
    motor_id_t id;

    if (argc == 2 && strcmp(argv[1], "all") == 0) {
        for (int i = 0; i < MOTOR_COUNT; i++) motor_brake((motor_id_t)i);
        printf("Frein sur tous les moteurs\r\n");
        return 0;
    }
    if (argc == 2 && parse_motor_id(argv[1], &id)) {
        motor_brake(id);
        printf("Frein moteur %d\r\n", (int)id + 1);
        return 0;
    }
    printf("Usage : brake <1|2|all>\r\n");
    return -1;
}

static int cmd_status(int argc, char **argv){
    (void)argc; (void)argv;
    motor_print_diagnostics();
    return 0;
}

static int cmd_reset(int argc, char **argv){
    motor_id_t id;

    if (argc == 2 && strcmp(argv[1], "all") == 0) {
        for (int i = 0; i < MOTOR_COUNT; i++) motor_reset_position((motor_id_t)i);
        printf("Positions remises a zero\r\n");
        return 0;
    }
    if (argc == 2 && parse_motor_id(argv[1], &id)) {
        motor_reset_position(id);
        printf("Position moteur %d remise a zero\r\n", (int)id + 1);
        return 0;
    }
    printf("Usage : reset <1|2|all>\r\n");
    return -1;
}

static int cmd_power(int argc, char **argv){
    (void)argc; (void)argv;
    power_print_diagnostics();
    return 0;
}

static int cmd_battery(int argc, char **argv){
    (void)argc; (void)argv;
    battery_print_diagnostics();
    return 0;
}

static int cmd_charge(int argc, char **argv){
    long ichg_ma   = 1024;
    long iinlim_ma = 1500;

    if (argc == 2 && (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "stop") == 0 || strcmp(argv[1], "0") == 0)) {
        if (!power_disable_charge()) {
            printf("[POWER] Erreur : impossible de desactiver la charge BQ25896\r\n");
            return -1;
        }
        printf("[POWER] Charge desactivee (STANDBY)\r\n");
        power_print_diagnostics();
        return 0;
    }

    if (argc > 3 ||
        (argc >= 2 && (!parse_long(argv[1], &ichg_ma) || ichg_ma < 64 || ichg_ma > 3008)) ||
        (argc == 3 && (!parse_long(argv[2], &iinlim_ma) || iinlim_ma < 100 || iinlim_ma > 3250))) {
        printf("Usage : charge [off | ichg_ma 64..3008 [iinlim_ma 100..3250]] (defaut: 1024 1500)\r\n");
        return -1;
    }

    motor_stop_all();
    if (!power_enable_charge((uint16_t)ichg_ma, (uint16_t)iinlim_ma)) {
        printf("[POWER] Erreur : impossible d'activer la charge BQ25896\r\n");
        return -1;
    }

    HAL_Delay(150);
    printf("[POWER] Mode charge active (Ichg=%ld mA, IinLim=%ld mA)\r\n", ichg_ma, iinlim_ma);
    power_print_diagnostics();
    return 0;
}

static int cmd_boost(int argc, char **argv){
    static const char * const s_lim_str[] = {
        "0.5A", "0.75A", "1.2A", "1.4A", "1.65A", "1.875A", "2.15A"
    };
    long lim = 6;

    if (argc == 2) {
        if (!parse_long(argv[1], &lim) || lim < 0 || lim > 6) {
            printf("Usage : boost [lim 0..6] (0=0.5A, 2=1.2A, 6=2.15A)\r\n");
            return -1;
        }
    } else if (argc > 2) {
        printf("Usage : boost [lim 0..6]\r\n");
        return -1;
    }

    if (!power_enable_5v_boost_lim((uint8_t)lim)) {
        printf("[POWER] Erreur : impossible d'activer le Boost 5V\r\n");
        return -1;
    }

    printf("[POWER] Mode Boost 5V active (Ilim=%s)\r\n", s_lim_str[lim]);
    power_print_diagnostics();
    return 0;
}

static int cmd_shutdown(int argc, char **argv){
    (void)argc; (void)argv;
    power_shutdown();
    return 0;
}

static int cmd_ota(int argc, char **argv){
    (void)argc; (void)argv;
    ota_enter_bootloader();
    return 0;
}

/* ia                       : autotest (20 vecteurs)
 * ia go <dist_mm> <ang_deg> : conduite IA vers une cible (+ang = a gauche)
 * ia stop                  : arret
 * ia obs                   : affiche les 20 entrees + l'action choisie (sans bouger)
 * ia lidar <+1|-1> <offset>: sens et decalage du 0 LiDAR vs l'avant du robot
 * ia vit <lent> <rapide>   : pour-mille pour 0.10 et 0.15 m/s
 * ia log <0|1|2>             : affichage de chaque decision */
static int cmd_ia(int argc, char **argv){
    float a, b;
    if (argc == 1) { ia_policy_autotest(); return 0; }
    if (strcmp(argv[1], "go") == 0 && argc == 4 && parse_float(argv[2], &a) && parse_float(argv[3], &b)) {
        ia_drive_start(a, b); return 0;
    }
    if (strcmp(argv[1], "auto") == 0) { ia_drive_auto(); return 0; }
    if (strcmp(argv[1], "stop") == 0) { ia_drive_stop(); printf("IA arretee\r\n"); return 0; }
    if (strcmp(argv[1], "obs") == 0)  { ia_drive_print_obs(); return 0; }
    if (strcmp(argv[1], "lidar") == 0 && argc == 4 && parse_float(argv[2], &a) && parse_float(argv[3], &b)) {
        ia_drive_set_lidar((int8_t)((a < 0) ? -1 : 1), b); ia_drive_print_obs(); return 0;
    }
    if (strcmp(argv[1], "vit") == 0 && argc == 4 && parse_float(argv[2], &a) && parse_float(argv[3], &b)) {
        ia_drive_set_speeds((int16_t)a, (int16_t)b); printf("OK\r\n"); return 0;
    }
    if (strcmp(argv[1], "log") == 0 && argc == 3) { ia_drive_set_log(argv[2][0] - '0'); return 0; }
    if (strcmp(argv[1], "nav") == 0) {
        if (argc == 3) mission_robot_set_ia(strcmp(argv[2], "on") == 0);
        printf("Mission : trajets par %s\r\n", mission_robot_uses_ia() ? "l'IA" : "approach (rotation + ligne droite)");
        return 0;
    }
    printf("Usage : ia | ia auto | ia go <mm> <deg> | ia stop | ia obs | ia lidar <+1|-1> <deg> | ia vit <lent> <rapide> | ia log <0|1|2> | ia nav <on|off>\r\n");
    return 0;
}

static bool parse_opt_speed(int argc, char **argv, int idx, uint16_t *speed_out){
    long speed = 0;
    if (argc > idx) {
        if (!parse_long(argv[idx], &speed) || speed < 1 || speed > 1000) {
            printf("Erreur : vitesse hors limites (1..1000)\r\n");
            return false;
        }
    }
    *speed_out = (uint16_t)speed;
    return true;
}

static int cmd_move(int argc, char **argv){
    long     dist_mm;
    uint16_t speed = 0;

    if ((argc != 2 && argc != 3) || !parse_long(argv[1], &dist_mm)) {
        printf("Usage : move <distance_mm> [vitesse 1..1000]\r\n");
        return -1;
    }
    if (!parse_opt_speed(argc, argv, 2, &speed)) return -1;

    if (!motor_move_distance_mm((int32_t)dist_mm, speed)) {
        printf("Erreur : moteurs non initialises ou driver en veille\r\n");
        return -1;
    }

    if (dist_mm == 0) {
        printf("Distance nulle : moteurs arretes\r\n");
        return 0;
    }

    int32_t  abs_mm    = (dist_mm > 0) ? (int32_t)dist_mm : (int32_t)(-dist_mm);
    int32_t  ticks     = motor_mm_to_ticks((float)abs_mm);
    uint16_t eff_speed = (speed > 0) ? speed : MOTOR_MOVE_DEFAULT_SPEED;

    printf("Deplacement : %ld mm (%ld ticks), vitesse %u/1000 (tapez 'stop' pour annuler)\r\n",
           dist_mm, (long)ticks, eff_speed);
    return 0;
}

static int cmd_turn(int argc, char **argv){
    long     angle_deg;
    uint16_t speed = 0;

    if ((argc != 2 && argc != 3) || !parse_long(argv[1], &angle_deg)) {
        printf("Usage : turn <angle_deg> [vitesse 1..1000]\r\n");
        return -1;
    }
    if (!parse_opt_speed(argc, argv, 2, &speed)) return -1;

    if (!motor_turn_angle_deg((int32_t)angle_deg, speed)) {
        printf("Erreur : moteurs non initialises ou driver en veille\r\n");
        return -1;
    }

    if (angle_deg == 0) {
        printf("Angle nul : moteurs arretes\r\n");
        return 0;
    }

    int32_t  abs_deg   = (angle_deg > 0) ? (int32_t)angle_deg : (int32_t)(-angle_deg);
    int32_t  ticks     = motor_deg_to_ticks((float)abs_deg);
    uint16_t eff_speed = (speed > 0) ? speed : MOTOR_MOVE_DEFAULT_SPEED;

    printf("Rotation : %ld deg (%ld ticks/roue), vitesse %u/1000 (tapez 'stop' pour annuler)\r\n",
           angle_deg, (long)ticks, eff_speed);
    return 0;
}

static int cmd_cruise(int argc, char **argv){
    long speed;

    if (argc != 2 || !parse_long(argv[1], &speed) || speed < -1000 || speed > 1000) {
        printf("Usage : cruise <-1000..1000>\r\n");
        return -1;
    }
    if (!motor_cruise((int16_t)speed)) {
        printf("Erreur : moteurs non initialises ou driver en veille\r\n");
        return -1;
    }
    printf("Croisiere PID+trim -> %ld/1000 (tapez 'stop' pour arreter)\r\n", speed);
    return 0;
}

static int cmd_trim(int argc, char **argv){
    if (argc == 1) {
        int16_t t    = motor_get_trim();
        int32_t half = t / 2;
        printf("[MOTOR] Trim = %+d/1000 (M1 x%.3f, M2 x%.3f)\r\n",
               t, (double)(1000 - half) / 1000.0, (double)(1000 + (t - half)) / 1000.0);
        return 0;
    }

    long val;
    if (argc != 2 || !parse_long(argv[1], &val) || !motor_set_trim((int16_t)val)) {
        printf("Usage : trim [<%d..%d>] (ex: trim 40 si M1 > M2)\r\n",
               -MOTOR_TRIM_MAX, MOTOR_TRIM_MAX);
        return -1;
    }

    int16_t t    = motor_get_trim();
    int32_t half = t / 2;
    printf("[MOTOR] Trim = %+d/1000 (M1 x%.3f, M2 x%.3f)\r\n",
           t, (double)(1000 - half) / 1000.0, (double)(1000 + (t - half)) / 1000.0);
    return 0;
}

static void print_bias_status(void){
    float b    = motor_get_wheel_bias();
    float half = 0.0005f * b;
    printf("[MOTOR] Biais roues = %+.1f/1000 (M1 x%.4f, M2 x%.4f) [>0 corrige derive gauche]\r\n",
           (double)b, (double)(1.0f + half), (double)(1.0f - half));
}

static int cmd_bias(int argc, char **argv){
    if (argc == 1) {
        print_bias_status();
        return 0;
    }

    float val;
    if (argc != 2 || !parse_float(argv[1], &val) || !motor_set_wheel_bias(val)) {
        printf("Usage : bias [<%.0f..%.0f>] (ex: bias 5.1 si derive a gauche)\r\n",
               (double)(-MOTOR_WHEEL_BIAS_MAX), (double)MOTOR_WHEEL_BIAS_MAX);
        return -1;
    }

    print_bias_status();
    return 0;
}

static int cmd_odom(int argc, char **argv){
    if (argc == 2 && strcmp(argv[1], "reset") == 0) {
        motor_reset_odom();
        motor_reset_position(MOTOR_1);
        motor_reset_position(MOTOR_2);
        printf("[ODOM] Odometrie et compteurs remis a zero\r\n");
        return 0;
    }
    if (argc == 5 && strcmp(argv[1], "set") == 0) {
        float x, y, deg;
        if (parse_float(argv[2], &x) && parse_float(argv[3], &y) && parse_float(argv[4], &deg)) {
            motor_set_pose(x, y, deg * (3.14159265f / 180.0f));
            motor_print_odom();
            return 0;
        }
    }
    if (argc != 1) {
        printf("Usage : odom [reset | set x_mm y_mm cap_deg]\r\n");
        return -1;
    }

    motor_print_odom();
    return 0;
}

/* Memoire des canettes, pour les essais en console.
 * TODO : taille de la table, zones de depot et decalage LiDAR a mesurer.
 * Les bornes sont volontairement tres larges : aucun rejet pres des murs. */
static loc_t s_loc;
static bool  s_loc_ready = false;

static void cans_reset_memory(void){
    const loc_config_t cfg = {
        .min_x_mm = -5000.0f, .max_x_mm = 5000.0f,
        .min_y_mm = -5000.0f, .max_y_mm = 5000.0f,
        .wall_margin_mm     = 30.0f,
        .lidar_offset_mm    = 58.359f,
        .can_radius_mm      = 22.0f,
        .assoc_threshold_mm = 100.0f,
        .lidar_mirrored     = false,
    };
    /* les zones de depot saisies a la console sont conservees */
    loc_zone_t zones[LOC_MAX_ZONES];
    memcpy(zones, s_loc.zones, sizeof zones);
    loc_init(&s_loc, &cfg);
    memcpy(s_loc.zones, zones, sizeof zones);
    s_loc_ready = true;
}

static int cmd_cans(int argc, char **argv){
    if (argc == 2 && strcmp(argv[1], "reset") == 0) {
        cans_reset_memory();
        printf("[CANS] Memoire videe\r\n");
        return 0;
    }
    if (argc != 1) {
        printf("Usage : cans [reset]\r\n");
        return -1;
    }
    if (!s_loc_ready) {
        cans_reset_memory();
    }
    if (motor_is_moving()) {
        printf("[CANS] Robot en mouvement : attendre l'arret\r\n");
        return -1;
    }

    lidar_cans_result_t res = lidar_app_get_cans();
    if (res.status != LIDAR_CANS_VALID) {
        const char *why = (res.status == LIDAR_CANS_TOO_MANY)   ? "plus de 3 groupes"
                        : (res.status == LIDAR_CANS_INCOMPLETE) ? "tour incomplet"
                                                                : "pas de scan (lidar start ?)";
        printf("[CANS] Pas de resultat : %s\r\n", why);
        return -1;
    }

    loc_detection_t dets[LIDAR_CAN_CAPACITY];
    printf("[CANS] %u detection(s)\r\n", (unsigned)res.count);
    for (size_t i = 0; i < res.count; ++i) {
        dets[i] = (loc_detection_t){ res.cans[i].bearing_deg, res.cans[i].distance_mm };
        printf("  angle=%.1f deg  distance=%.0f mm\r\n",
               (double)dets[i].bearing_deg, (double)dets[i].distance_mm);
    }

    const motor_odom_t *odom = motor_get_odom();
    const loc_pose_t pose = { odom->x_mm, odom->y_mm, odom->theta_rad };
    (void)loc_update_from_scan(&s_loc, &pose, dets, res.count);

    printf("[CANS] Positions memorisees sur la table :\r\n");
    for (int k = 0; k < LOC_MAX_CANS; ++k) {
        if (s_loc.cans[k].used) {
            printf("  canette %d : X=%.0f  Y=%.0f mm\r\n",
                   k, (double)s_loc.cans[k].x_mm, (double)s_loc.cans[k].y_mm);
        }
    }
    return 0;
}

#define GOTO_DEFAULT_STANDOFF_MM 200.0f   /* TODO : mesurer la position de la pince */

static int cmd_goto(int argc, char **argv){
    float standoff = GOTO_DEFAULT_STANDOFF_MM;
    if (argc > 2 || (argc == 2 && (!parse_float(argv[1], &standoff) || standoff < 100.0f))) {
        printf("Usage : goto [distance_arret_mm >= 100]\r\n");
        return -1;
    }

    const motor_odom_t *odom = motor_get_odom();
    const loc_pose_t pose = { odom->x_mm, odom->y_mm, odom->theta_rad };
    int k = s_loc_ready ? loc_select_nearest(&s_loc, &pose) : -1;
    if (k < 0) {
        printf("[GOTO] Aucune canette memorisee : taper 'cans' d'abord\r\n");
        return -1;
    }
    if (!approach_start(s_loc.cans[k].x_mm, s_loc.cans[k].y_mm, standoff)) {
        printf("[GOTO] Refuse (robot en mouvement, cible trop loin ou moteurs en veille)\r\n");
        return -1;
    }
    return 0;
}

static int cmd_color(int argc, char **argv){
    (void)argv;
    if (argc != 1) {
        printf("Usage : color\r\n");
        return -1;
    }
    uint16_t c, r, g, b;
    if (!color_reader_raw(&c, &r, &g, &b)) {
        printf("[COLOR] Pas de mesure (capteur absent ou pas pret, reessayer)\r\n");
        return -1;
    }
    static const char *const names[] = { "incertaine", "ROUGE", "VERTE", "BLEUE" };
    printf("[COLOR] clear=%u R=%u G=%u B=%u -> %s\r\n",
           c, r, g, b, names[color_id_classify(c, r, g, b)]);
    return 0;
}

static int cmd_mission(int argc, char **argv){
    if (argc == 2 && strcmp(argv[1], "stop") == 0) {
        mission_robot_stop();
        return 0;
    }
    if (argc == 5 && strcmp(argv[1], "zone") == 0) {
        float x, y;
        int i = (strcmp(argv[2], "r") == 0) ? 0 : (strcmp(argv[2], "g") == 0) ? 1 : -1;
        if (i >= 0 && parse_float(argv[3], &x) && parse_float(argv[4], &y)) {
            s_loc.zones[i] = (loc_zone_t){ x, y, 100.0f,   /* TODO : rayon reel */
                                           (i == 0) ? LOC_COLOR_RED : LOC_COLOR_GREEN, false };
            printf("[MISSION] Zone %s en X=%.0f Y=%.0f\r\n", argv[2], (double)x, (double)y);
            return 0;
        }
    }
    if (argc == 2 && strcmp(argv[1], "start") == 0) {
        cans_reset_memory();
        if (!mission_robot_start(&s_loc)) {
            printf("[MISSION] Refuse (deja lancee ou LiDAR indisponible)\r\n");
            return -1;
        }
        return 0;
    }
    if (argc == 1) {
        printf("[MISSION] Etat : %s\r\n", mission_robot_state());
        return 0;
    }
    printf("Usage : mission [start | stop | zone r|g x_mm y_mm]\r\n");
    return -1;
}

static int cmd_pid(int argc, char **argv){
    if (argc == 1) {
        motor_pid_cfg_t p = motor_get_pid();
        printf("[MOTOR] PID = Kp:%.2f Ki:%.2f Kd:%.2f\r\n",
               (double)p.kp, (double)p.ki, (double)p.kd);
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "reset") == 0) {
        motor_set_pid(8.0f, 25.0f, 0.30f);
        printf("[MOTOR] PID reinitialise : Kp:8.00 Ki:25.00 Kd:0.30\r\n");
        return 0;
    }
    if (argc == 4) {
        float kp, ki, kd;
        if (!parse_float(argv[1], &kp) || !parse_float(argv[2], &ki) || !parse_float(argv[3], &kd) ||
            kp < 0.0f || ki < 0.0f || kd < 0.0f) {
            printf("Erreur : gains PID invalides (>= 0 attendu)\r\n");
            return -1;
        }
        motor_set_pid(kp, ki, kd);
        printf("[MOTOR] PID = Kp:%.2f Ki:%.2f Kd:%.2f\r\n",
               (double)kp, (double)ki, (double)kd);
        return 0;
    }

    printf("Usage : pid [<kp> <ki> <kd> | reset]\r\n");
    return -1;
}

static bool parse_servo_id(const char *s, servo_id_t *id){
    long v;
    if (!parse_long(s, &v) || v < 1 || v > (long)SERVO_COUNT) return false;
    *id = (servo_id_t)(v - 1);
    return true;
}

static int cmd_servo(int argc, char **argv){
    servo_id_t id;
    long v1, v2;

    if (argc == 1 || (argc == 2 && strcmp(argv[1], "status") == 0)) {
        servo_print_diagnostics();
        return 0;
    }

    if (strcmp(argv[1], "open") == 0 || strcmp(argv[1], "close") == 0 || strcmp(argv[1], "off") == 0) {
        bool is_open = (strcmp(argv[1], "open") == 0);
        bool is_off  = (strcmp(argv[1], "off") == 0);

        if (argc == 2) {
            if (is_off) servo_release_all();
            else if (!(is_open ? servo_gripper_open() : servo_gripper_close())) {
                printf("Erreur : servos non initialises\r\n");
                return -1;
            }
        } else if (argc == 3 && strcmp(argv[2], "all") == 0) {
            for (int i = 0; i < SERVO_COUNT; i++) {
                if (is_off) servo_release((servo_id_t)i);
                else if (!(is_open ? servo_open((servo_id_t)i) : servo_close((servo_id_t)i))) {
                    printf("Erreur : servo %d non initialise\r\n", i + 1);
                    return -1;
                }
            }
        } else if (argc == 3 && parse_servo_id(argv[2], &id)) {
            if (is_off) servo_release(id);
            else if (!(is_open ? servo_open(id) : servo_close(id))) {
                printf("Erreur : servo %d non initialise\r\n", (int)id + 1);
                return -1;
            }
        } else {
            printf("Usage : servo %s [1|2|all]\r\n", argv[1]);
            return -1;
        }
        servo_print_diagnostics();
        return 0;
    }

    if (strcmp(argv[1], "grip") == 0 && argc == 3) {
        uint8_t mask = 0U;
        if (strcmp(argv[2], "1") == 0) mask = 0x01U;
        else if (strcmp(argv[2], "2") == 0) mask = 0x02U;
        else if (strcmp(argv[2], "all") == 0 || strcmp(argv[2], "1+2") == 0) mask = 0x03U;
        if (mask == 0U || !servo_set_gripper_mask(mask)) {
            printf("Usage : servo grip <1|2|all>\r\n");
            return -1;
        }
        servo_print_diagnostics();
        return 0;
    }

    if (strcmp(argv[1], "cfg") == 0 && argc == 5 &&
        parse_servo_id(argv[2], &id) && parse_long(argv[3], &v1) && parse_long(argv[4], &v2)) {
        if (v1 < 0 || v2 < 0 ||
            v1 > (long)SERVO_ANGLE_MAX_DEG || v2 > (long)SERVO_ANGLE_MAX_DEG ||
            !servo_set_positions(id, (uint16_t)v1, (uint16_t)v2)) {
            printf("Usage : servo cfg <1|2> <open_0..%u> <close_0..%u>\r\n",
                   (unsigned)SERVO_ANGLE_MAX_DEG, (unsigned)SERVO_ANGLE_MAX_DEG);
            return -1;
        }
        servo_print_diagnostics();
        return 0;
    }

    if (strcmp(argv[1], "lim") == 0 && argc == 5 &&
        parse_servo_id(argv[2], &id) && parse_long(argv[3], &v1) && parse_long(argv[4], &v2)) {
        if (v1 < 300 || v1 > 2700 || v2 < 300 || v2 > 2700 ||
            !servo_set_bounds_us(id, (uint16_t)v1, (uint16_t)v2)) {
            printf("Usage : servo lim <1|2> <min_us 300..> <max_us ..2700>\r\n");
            return -1;
        }
        servo_print_diagnostics();
        return 0;
    }

    if (strcmp(argv[1], "us") == 0 && argc == 4 &&
        parse_servo_id(argv[2], &id) && parse_long(argv[3], &v1)) {
        if (v1 < 0 || v1 > 2700 || !servo_set_pulse_us(id, (uint16_t)v1)) {
            printf("Usage : servo us <1|2> <0 | min..max us>\r\n");
            return -1;
        }
        servo_print_diagnostics();
        return 0;
    }

    if (argc == 3 && parse_servo_id(argv[1], &id) && parse_long(argv[2], &v1)) {
        if (v1 < 0 || v1 > (long)SERVO_ANGLE_MAX_DEG || !servo_set_angle(id, (uint16_t)v1)) {
            printf("Usage : servo <1|2> <0..%u>\r\n", (unsigned)SERVO_ANGLE_MAX_DEG);
            return -1;
        }
        servo_print_diagnostics();
        return 0;
    }

    printf("Usage : servo [open|close|off [1|2|all] | <1|2> <deg> | cfg <1|2> <o> <f> | grip <1|2|all> | us <1|2> <us>]\r\n");
    return -1;
}

static int cmd_lidar(int argc, char **argv){
    if (argc == 1 || (argc == 2 && strcmp(argv[1], "status") == 0)) {
        lidar_app_print_diagnostics();
        return 0;
    }

    if (argc == 2 && strcmp(argv[1], "start") == 0) {
        if (!lidar_app_start()) {
            printf("Erreur : initialisation LiDAR impossible\r\n");
            return -1;
        }
        const power_info_t *pwr = power_get_info();
        if (pwr != NULL && !pwr->is_5v_active) {
            printf("[LIDAR] Attention : Boost +5V inactif (tapez 'boost' si sur batterie)\r\n");
        }
        printf("[LIDAR] Demarre (cible 5 Hz, stream BLE actif)\r\n");
        lidar_app_print_diagnostics();
        return 0;
    }

    if (argc == 2 && strcmp(argv[1], "stop") == 0) {
        lidar_app_stop();
        printf("[LIDAR] Arrete\r\n");
        return 0;
    }

    if (argc == 2 && strcmp(argv[1], "auto") == 0) {
        if (!lidar_app_set_target_hz(5U)) {
            return -1;
        }
        printf("[LIDAR] Regulation auto 5 Hz activee\r\n");
        return 0;
    }

    long val = 0;
    if (argc == 3 && strcmp(argv[1], "pwm") == 0 && parse_long(argv[2], &val)) {
        if (val < 0 || val > 1000 || !lidar_app_set_duty((uint16_t)val)) {
            printf("Usage : lidar pwm <0..1000>\r\n");
            return -1;
        }
        printf("[LIDAR] PWM manuel = %ld / 1000\r\n", val);
        return 0;
    }

    if (argc == 3 && strcmp(argv[1], "hz") == 0 && parse_long(argv[2], &val)) {
        if (val < 4 || val > 10 || !lidar_app_set_target_hz((uint8_t)val)) {
            printf("Usage : lidar hz <4..10>\r\n");
            return -1;
        }
        printf("[LIDAR] Cible regulation = %ld Hz\r\n", val);
        return 0;
    }

    if (argc == 3 && strcmp(argv[1], "stream") == 0) {
        if (strcmp(argv[2], "on") == 0) {
            lidar_app_set_stream(true);
            printf("[LIDAR] Stream BLE active\r\n");
            return 0;
        }
        if (strcmp(argv[2], "off") == 0) {
            lidar_app_set_stream(false);
            printf("[LIDAR] Stream BLE desactive\r\n");
            return 0;
        }
    }

    printf("Usage : lidar [start|stop|status|auto|hz <4..10>|pwm <0..1000>|stream <on|off>]\r\n");
    return -1;
}

static const shell_cmd_t s_cmds[] = {
    { "help",     "help",                        "Liste des commandes",               cmd_help     },
    { "motor",    "motor <1|2|all> <-1000..1000>", "Commande boucle ouverte (+trim)", cmd_motor    },
    { "cruise",   "cruise <-1000..1000>",        "Ligne droite continue sous PID",    cmd_cruise   },
    { "move",     "move <dist_mm> [vit 1..1000]", "Deplacement PID + trim (mm)",      cmd_move     },
    { "turn",     "turn <angle_deg> [vit 1..1000]", "Rotation PID sur place (deg)",   cmd_turn     },
    { "trim",     "trim [-500..500]",            "Affiche/regle correction M1 vs M2", cmd_trim     },
    { "bias",     "bias [-200..200]",            "Corrige derive G/D roues (mm/tick)", cmd_bias    },
    { "odom",     "odom [reset|set x y deg]",     "Pose (X,Y,Cap) + ticks M1 vs M2",   cmd_odom     },
    { "pid",      "pid [kp ki kd | reset]",      "Affiche/regle gains PID",           cmd_pid      },
    { "servo",    "servo [open|close|off|<1|2> <deg>]", "Pilote servos / pince canette", cmd_servo  },
    { "lidar",    "lidar [start|stop|status|pwm|hz]",   "Pilote LiDAR YDLIDAR X2",     cmd_lidar  },
    { "cans",     "cans [reset]",                "Canettes detectees + position table", cmd_cans },
    { "goto",     "goto [arret_mm]",             "Va vers la canette la plus proche", cmd_goto },
    { "color",    "color",                       "Mesure brute du capteur couleur",   cmd_color },
    { "mission",  "mission [start|stop|zone]",   "FSM de mission complete",           cmd_mission },
    { "stop",     "stop [1|2|all]",              "Arret en roue libre",               cmd_stop     },
    { "brake",    "brake <1|2|all>",             "Arret avec frein",                  cmd_brake    },
    { "status",   "status",                      "Diagnostic moteurs + odom + trim",  cmd_status   },
    { "reset",    "reset <1|2|all>",             "Remise a zero position brute",      cmd_reset    },
    { "power",    "power",                       "Diagnostic alimentation",           cmd_power    },
    { "battery",  "battery",                     "Diagnostic jauge de batterie",      cmd_battery  },
    { "charge",   "charge [off | ichg [iinlim]]", "Active/coupe la charge batterie", cmd_charge   },
    { "boost",    "boost",                       "Active le Boost 5V (OTG)",          cmd_boost    },
    { "ia",       "ia",                          "IA : test | auto | go <mm> <deg> | stop | obs", cmd_ia  },
    { "ota",      "ota",                        "Redemarre en mode OTA (UART3)",     cmd_ota      },
    { "shutdown", "shutdown",                    "Eteint le robot (Ship Mode)",       cmd_shutdown },
};
#define SHELL_CMD_COUNT  (sizeof(s_cmds) / sizeof(s_cmds[0]))

static int cmd_help(int argc, char **argv){
    (void)argc; (void)argv;
    printf("Commandes :\r\n");
    for (size_t i = 0; i < SHELL_CMD_COUNT; i++) {
        printf("  %-30s %s\r\n", s_cmds[i].usage, s_cmds[i].help);
    }
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Execution d'une ligne                                                      */
/* ------------------------------------------------------------------------- */

static void shell_execute(char *line){
    char *argv[SHELL_ARGV_MAX];
    int   argc = 0;
    char *p    = line;

    // Decoupage en place : les espaces deviennent des '\0'
    while (*p != '\0' && argc < SHELL_ARGV_MAX) {
        while (*p == ' ' || *p == '\t') *p++ = '\0';
        if (*p == '\0') break;
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') p++;
    }
    if (argc == 0) return;

    for (size_t i = 0; i < SHELL_CMD_COUNT; i++) {
        if (strcmp(argv[0], s_cmds[i].name) == 0) {
            s_cmds[i].fn(argc, argv);
            return;
        }
    }
    printf("Commande inconnue : %s (tapez 'help')\r\n", argv[0]);
}

/* ------------------------------------------------------------------------- */
/* API                                                                        */
/* ------------------------------------------------------------------------- */

void shell_init(void){
    // stdout non bufferise : l'echo et le prompt (sans '\n') partent immediatement
    setvbuf(stdout, NULL, _IONBF, 0);

    s_len  = 0;
    s_prev = 0;

    printf("\r\n=== Shell robot === (tapez 'help')\r\n");
    printf(SHELL_PROMPT);
}

void shell_process(void){
    uint8_t c;

    while (uart_console_read_byte(&c)) {
        if (c == '\r' || c == '\n') {
            // Gere les terminaux qui envoient \r\n : le \n apres un \r est ignore
            if (c == '\n' && s_prev == '\r') {
                s_prev = (char)c;
                continue;
            }
            s_prev = (char)c;

            printf("\r\n");
            s_line[s_len] = '\0';
            if (s_len > 0) {
                shell_execute(s_line);
            }
            s_len = 0;
            printf(SHELL_PROMPT);
        }
        else if (c == 0x08 || c == 0x7F) {          // Backspace / Delete
            s_prev = (char)c;
            if (s_len > 0) {
                s_len--;
                printf("\b \b");
            }
        }
        else if (c >= 32 && c < 127) {              // Caractere imprimable
            s_prev = (char)c;
            if (s_len < SHELL_LINE_MAX - 1) {
                s_line[s_len++] = (char)c;
                putchar(c);                         // Echo
            }
        }
    }
}
