/*
 * ia_drive.c - Conduite par l'IA vers une cible (test terrain)
 *
 * Reproduit cote STM32 ce que fait Simulation/robot_env.py :
 *   obs[0]  distance robot -> cible (m)
 *   obs[1]  angle de la cible dans le repere robot (rad, + = gauche)
 *   obs[2]  capteur avant : distance devant le chassis (m, 0..0.30)  [PROVISOIRE : estime au LiDAR]
 *   obs[3]  bras ouverts (1 si cible < 35 cm, comme la simulation)
 *   obs[4..19] 16 secteurs LiDAR : distance mini (m, 0..2), secteur i centre sur -180 + (i+0.5)*22.5 deg
 *
 * Action -> vitesses roues (m/s dans la simulation) -> pour-mille PWM boucle ouverte.
 * M1 = roue droite, M2 = roue gauche (montee face a face, signe MOTOR_CHASSIS_M2_SIGN).
 */
#include "ia_drive.h"
#include "ia_policy.h"
#include "motor.h"      /* inclut deja le HAL (HAL_GetTick) */
#include <math.h>
#include <stdio.h>

/* ---- Constantes reprises de robot_env.py ---- */
#define N_SECTEURS        16
#define LIDAR_MIN_M       0.12f     /* zone aveugle */
#define LIDAR_MAX_M       2.0f
#define RAYON_CHASSIS_M   0.0625f
#define PORTEE_AVANT_M    0.30f
#define DIST_OUVERTURE_M  0.35f
#define DIST_LECTURE_M    (0.0625f + 0.029f + 0.025f)   /* chassis + canette + capteur couleur */
#define TOL_LATERALE_M    0.03f     /* 2 cm en simulation, un peu plus large sur le terrain */
#define DEMI_CONE_AVANT   12.0f     /* deg : le capteur avant de la simu tire a -10/0/+10 deg */

#define PERIODE_MS        100U      /* une decision toutes les 100 ms (DT de la simulation) */
#define TIMEOUT_MS        60000U    /* securite : abandon apres 60 s */

#define PI_F 3.14159265f

/* Vitesses des 6 actions, roues (gauche, droite) en m/s : meme table que robot_env.py */
static const float k_roues[IA_N_ACTIONS][2] = {
    {  0.15f,  0.15f },   /* 0 tout droit   */
    {  0.10f,  0.15f },   /* 1 gauche       */
    {  0.15f,  0.10f },   /* 2 droite       */
    { -0.15f,  0.15f },   /* 3 pivot gauche */
    {  0.15f, -0.15f },   /* 4 pivot droite */
    { -0.10f, -0.10f },   /* 5 recul        */
};
static const char *const k_noms[IA_N_ACTIONS] = {
    "droit", "gauche", "droite", "pivot G", "pivot D", "recul"
};

/* ---- Etat ---- */
static bool     s_actif;
static float    s_cible_x_mm, s_cible_y_mm;      /* repere odometrie (reset au depart) */
static uint32_t s_t_derniere, s_t_depart;
static bool     s_verbose = true;

/* LiDAR : tour en cours (accumulation) et dernier tour complet */
static float    s_sect_cours[N_SECTEURS];
static float    s_avant_cours;
static float    s_sect[N_SECTEURS];
static float    s_avant;
static int8_t   s_lidar_sens   = -1;     /* X2 : angles croissants en sens horaire -> -1. A VERIFIER (ia lidar) */
static float    s_lidar_offset = 0.0f;   /* deg : orientation du 0 du LiDAR vs l'avant du robot. A VERIFIER */

static int16_t  s_p_lent   = 620;        /* pour-mille pour 0.10 m/s  (A CALIBRER) */
static int16_t  s_p_rapide = 750;        /* pour-mille pour 0.15 m/s  (A CALIBRER) */

static float ramener_deg(float a)
{
    while (a >= 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float ramener_rad(float a)
{
    while (a > PI_F)   a -= 2.0f * PI_F;
    while (a <= -PI_F) a += 2.0f * PI_F;
    return a;
}

static void raz_tour(void)
{
    for (int i = 0; i < N_SECTEURS; i++) s_sect_cours[i] = LIDAR_MAX_M;
    s_avant_cours = LIDAR_MAX_M;
}

/* Les tableaux statiques valent 0 au demarrage = "obstacle collé partout" : on les met a LIDAR_MAX. */
static void init_si_besoin(void)
{
    static bool fait = false;
    if (fait) return;
    fait = true;
    raz_tour();
    for (int i = 0; i < N_SECTEURS; i++) s_sect[i] = LIDAR_MAX_M;
    s_avant = LIDAR_MAX_M;
}

/* ------------------------------------------------------------------------- */
/* LiDAR                                                                      */
/* ------------------------------------------------------------------------- */

void ia_drive_lidar_point(float angle_deg, float distance_mm)
{
    init_si_besoin();
    float d = distance_mm * 0.001f;
    if (d < LIDAR_MIN_M) return;                     /* zone aveugle / invalide */
    if (d > LIDAR_MAX_M) d = LIDAR_MAX_M;

    float a = ramener_deg((float)s_lidar_sens * angle_deg + s_lidar_offset);   /* repere robot, + = gauche */
    int i = (int)((a + 180.0f) / 22.5f);
    if (i < 0) i = 0;
    if (i >= N_SECTEURS) i = N_SECTEURS - 1;
    if (d < s_sect_cours[i]) s_sect_cours[i] = d;

    if (fabsf(a) <= DEMI_CONE_AVANT && d < s_avant_cours) s_avant_cours = d;
}

void ia_drive_lidar_scan_end(void)
{
    init_si_besoin();
    for (int i = 0; i < N_SECTEURS; i++) s_sect[i] = s_sect_cours[i];
    s_avant = s_avant_cours;
    raz_tour();
}

/* ------------------------------------------------------------------------- */
/* Observation                                                                */
/* ------------------------------------------------------------------------- */

static void construire_obs(float obs[IA_N_ENTREES], float *x_local, float *y_local)
{
    init_si_besoin();
    const motor_odom_t *o = motor_get_odom();
    float dx = (s_cible_x_mm - o->x_mm) * 0.001f;
    float dy = (s_cible_y_mm - o->y_mm) * 0.001f;
    float c = cosf(o->theta_rad), s = sinf(o->theta_rad);

    *x_local =  c * dx + s * dy;     /* cible dans le repere robot */
    *y_local = -s * dx + c * dy;

    float dist = sqrtf(dx * dx + dy * dy);
    float avant = s_avant - RAYON_CHASSIS_M;
    if (avant < 0.0f) avant = 0.0f;
    if (avant > PORTEE_AVANT_M) avant = PORTEE_AVANT_M;

    obs[0] = dist;
    obs[1] = ramener_rad(atan2f(dy, dx) - o->theta_rad);
    obs[2] = avant;
    obs[3] = (dist < DIST_OUVERTURE_M) ? 1.0f : 0.0f;
    for (int i = 0; i < N_SECTEURS; i++) obs[4 + i] = s_sect[i];
}

static int16_t vers_permille(float v)
{
    if (v == 0.0f) return 0;
    float m = fabsf(v);
    /* 0.10 -> lent, 0.15 -> rapide, interpolation lineaire */
    float p = (float)s_p_lent + (m - 0.10f) * ((float)(s_p_rapide - s_p_lent) / 0.05f);
    if (p > 1000.0f) p = 1000.0f;
    return (int16_t)((v > 0.0f) ? p : -p);
}

static void appliquer_action(int a)
{
    /* Trim de l'equipe (commande 'trim') : comme motor_drive, M1 x(1 - trim/2000), M2 x(1 + trim/2000) */
    float t = (float)motor_get_trim() / 2000.0f;
    int16_t pg = (int16_t)((float)vers_permille(k_roues[a][0]) * (1.0f + t));
    int16_t pd = (int16_t)((float)vers_permille(k_roues[a][1]) * (1.0f - t));
    if (pg > 1000) pg = 1000;
    if (pg < -1000) pg = -1000;
    if (pd > 1000) pd = 1000;
    if (pd < -1000) pd = -1000;
    motor_set_speed(MOTOR_1, pd);                                   /* droite */
    motor_set_speed(MOTOR_2, (int16_t)(MOTOR_CHASSIS_M2_SIGN * pg)); /* gauche */
}

/* ------------------------------------------------------------------------- */
/* API                                                                        */
/* ------------------------------------------------------------------------- */

void ia_drive_start(float dist_mm, float angle_deg)
{
    if (ia_policy_init() != 0) { printf("IA : reseau indisponible\r\n"); return; }
    motor_reset_odom();
    float a = angle_deg * PI_F / 180.0f;
    s_cible_x_mm = dist_mm * cosf(a);
    s_cible_y_mm = dist_mm * sinf(a);
    s_t_depart = s_t_derniere = HAL_GetTick();
    s_actif = true;
    printf("IA go : cible x=%d y=%d mm. 'ia stop' pour arreter.\r\n",
           (int)s_cible_x_mm, (int)s_cible_y_mm);
}

void ia_drive_stop(void)
{
    if (s_actif) motor_stop_all();
    s_actif = false;
}

bool ia_drive_is_active(void) { return s_actif; }

void ia_drive_process(void)
{
    if (!s_actif) return;
    uint32_t now = HAL_GetTick();
    if (now - s_t_derniere < PERIODE_MS) return;
    s_t_derniere = now;

    if (now - s_t_depart > TIMEOUT_MS) {
        ia_drive_stop();
        printf("IA : temps ecoule (60 s), arret\r\n");
        return;
    }

    float obs[IA_N_ENTREES], xl, yl;
    construire_obs(obs, &xl, &yl);

    /* Arrivee : cible devant le capteur couleur, centree entre les bras (cible_dans_la_pince) */
    if (xl > 0.0f && xl < DIST_LECTURE_M && fabsf(yl) < TOL_LATERALE_M) {
        ia_drive_stop();
        printf("IA : ARRIVE (x=%d y=%d mm)\r\n", (int)(xl * 1000.0f), (int)(yl * 1000.0f));
        return;
    }

    int a = ia_policy_decider(obs);
    if (a < 0) { ia_drive_stop(); printf("IA : erreur reseau, arret\r\n"); return; }
    appliquer_action(a);

    if (s_verbose) {
        printf("d=%4d mm  ang=%4d deg  av=%3d  -> %s\r\n",
               (int)(obs[0] * 1000.0f), (int)(obs[1] * 180.0f / PI_F),
               (int)(obs[2] * 1000.0f), k_noms[a]);
    }
}

void ia_drive_set_lidar(int8_t sens, float offset_deg)
{
    s_lidar_sens = (sens < 0) ? -1 : 1;
    s_lidar_offset = offset_deg;
}

void ia_drive_set_speeds(int16_t lent, int16_t rapide)
{
    s_p_lent = lent;
    s_p_rapide = rapide;
}

void ia_drive_set_verbose(bool on) { s_verbose = on; }

void ia_drive_print_obs(void)
{
    float obs[IA_N_ENTREES], xl, yl;
    construire_obs(obs, &xl, &yl);
    printf("cible: d=%d mm ang=%d deg | avant=%d mm | bras=%d\r\n",
           (int)(obs[0] * 1000.0f), (int)(obs[1] * 180.0f / PI_F),
           (int)(obs[2] * 1000.0f), (int)obs[3]);
    printf("lidar (secteur: centre deg = distance mm), +deg = gauche :\r\n");
    for (int i = 0; i < N_SECTEURS; i++) {
        int centre = (int)(-180.0f + (i + 0.5f) * 22.5f);
        printf("  %2d: %4d = %4d%s", i, centre, (int)(obs[4 + i] * 1000.0f), (i % 4 == 3) ? "\r\n" : "");
    }
    int a = ia_policy_init() == 0 ? ia_policy_decider(obs) : -1;
    printf("lidar: sens=%d offset=%d deg | vitesses %d/%d permille | action IA = %s\r\n",
           s_lidar_sens, (int)s_lidar_offset, s_p_lent, s_p_rapide,
           (a >= 0) ? k_noms[a] : "erreur");
}
