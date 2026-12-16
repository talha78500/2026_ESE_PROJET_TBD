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
#include "servo.h"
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
static float    s_cible_x_mm, s_cible_y_mm;      /* repere odometrie (reset au depart, sauf ia_drive_goto) */
static float    s_standoff_m;                     /* 0 = critere de la simulation (canette dans la pince) */
static int      s_resultat;                       /* 0 en cours, 1 arrive, -1 echec (lu par la navigation) */
static uint32_t s_t_derniere, s_t_depart;
static int      s_log = 1;          /* 0 = rien, 1 = texte, 2 = dataset (@D / @E) */
static uint32_t s_t0_log;            /* origine des temps du log dataset */

/* Evenement dataset : @E,<ms>,<NOM>,<a>,<b> */
static void evt(const char *nom, int a, int b)
{
    if (s_log == 2) printf("@E,%lu,%s,%d,%d\r\n", (unsigned long)(HAL_GetTick() - s_t0_log), nom, a, b);
}

/* LiDAR : tour en cours (accumulation) et dernier tour complet */
static float    s_sect_cours[N_SECTEURS];
static float    s_avant_cours;
static float    s_sect[N_SECTEURS];
static float    s_avant;
static int8_t   s_lidar_sens   = 1;      /* reglage 'ia lidar 1 180' : le 0 du X2 est a l'arriere. A CONFIRMER */
static float    s_lidar_offset = 180.0f; /* deg : orientation du 0 du LiDAR vs l'avant du robot */

/* ---- Mode autonome (PROVISOIRE, en attendant la carte d'Amr) ---- */
#define DIST_IA_MAX_M     2.5f      /* l'IA n'a vu que 3 m x 2 m : au-dela elle deraille */
#define CAN_RAYON_M       0.033f
#define CAN_LARG_MIN_M    0.025f    /* largeur visible d'une canette (diametre 6,6 cm) */
#define CAN_LARG_MAX_M    0.11f
#define CAN_DIST_MIN_M    0.15f
#define CAN_DIST_MAX_M    1.5f
#define SAUT_DIST_M       0.06f     /* ecart radial qui separe deux objets */
#define SAUT_ANGLE_DEG    4.0f
#define N_CAND            8
#define SUIVI_MAX_M       0.25f     /* une detection a moins de 25 cm de la cible = la meme canette */

typedef enum { AUTO_OFF = 0, AUTO_CHERCHE, AUTO_APPROCHE, AUTO_SAISIE } auto_etat_t;
static auto_etat_t s_auto;
static uint32_t s_t_etat;
static int      s_pas_recherche;
static float    s_theta_cumul, s_theta_prec;
static bool     s_pince_ouverte;
static bool     s_bras_relaches;   /* auto : servos relaches pendant la recherche (anti pic de courant) */
static bool     s_tient_canette;   /* auto : canette serree -> ne pas relacher a l'arret */

/* objet en cours de segmentation (repere robot, deg / m) */
static bool  c_on;
static int   c_n;
static float c_a0, c_aprev, c_dprev, c_dmin, c_dsum;
/* candidats du tour en cours (polaire robot) puis publies (repere odometrie, mm) */
static int   cc_n;
static float cc_a[N_CAND], cc_d[N_CAND];
static int   cand_n;
static float cand_x[N_CAND], cand_y[N_CAND];

static int16_t  s_p_lent   = 620;       /* pour-mille pour 0.10 m/s  (A CALIBRER) */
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

/* Les tableaux statiques valent 0 au demarrage = "obstacle collÃ© partout" : on les met a LIDAR_MAX. */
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

/* Ferme l'objet en cours : si sa largeur et sa distance ressemblent a une canette,
 * on le garde comme candidat (centre de la canette = face vue + rayon). */
static void fin_objet(void)
{
    if (!c_on) return;
    c_on = false;
    if (c_n < 2 || cc_n >= N_CAND) return;
    float ouverture = fabsf(ramener_deg(c_aprev - c_a0));          /* deg */
    float largeur = (c_dsum / (float)c_n) * ouverture * PI_F / 180.0f;
    if (largeur < CAN_LARG_MIN_M || largeur > CAN_LARG_MAX_M) return;
    if (c_dmin < CAN_DIST_MIN_M || c_dmin > CAN_DIST_MAX_M) return;
    cc_a[cc_n] = ramener_deg(c_a0 + 0.5f * ramener_deg(c_aprev - c_a0));
    cc_d[cc_n] = c_dmin + CAN_RAYON_M;
    cc_n++;
}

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

    /* Segmentation : les points arrivent dans l'ordre de rotation. Un saut de distance
     * ou d'angle termine l'objet en cours. */
    if (c_on && (fabsf(d - c_dprev) > SAUT_DIST_M || fabsf(ramener_deg(a - c_aprev)) > SAUT_ANGLE_DEG)) {
        fin_objet();
    }
    if (!c_on) { c_on = true; c_n = 0; c_a0 = a; c_dmin = d; c_dsum = 0.0f; }
    c_n++;
    c_dsum += d;
    if (d < c_dmin) c_dmin = d;
    c_aprev = a;
    c_dprev = d;
}

void ia_drive_lidar_scan_end(void)
{
    init_si_besoin();
    for (int i = 0; i < N_SECTEURS; i++) s_sect[i] = s_sect_cours[i];
    s_avant = s_avant_cours;
    raz_tour();

    /* Publie les canettes vues pendant ce tour, dans le repere odometrie */
    fin_objet();
    const motor_odom_t *o = motor_get_odom();
    for (int k = 0; k < cc_n; k++) {
        float ang = o->theta_rad + cc_a[k] * PI_F / 180.0f;
        cand_x[k] = o->x_mm + cc_d[k] * 1000.0f * cosf(ang);
        cand_y[k] = o->y_mm + cc_d[k] * 1000.0f * sinf(ang);
    }
    cand_n = cc_n;
    cc_n = 0;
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

    obs[0] = (dist > DIST_IA_MAX_M) ? DIST_IA_MAX_M : dist;   /* hors entrainement au-dela */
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
    s_standoff_m = 0.0f;
    s_resultat = 0;
    float a = angle_deg * PI_F / 180.0f;
    s_cible_x_mm = dist_mm * cosf(a);
    s_cible_y_mm = dist_mm * sinf(a);
    s_t_depart = s_t_derniere = HAL_GetTick();
    s_auto = AUTO_OFF;
    s_actif = true;
    s_t0_log = s_t_depart;
    evt("START_GO", (int)s_cible_x_mm, (int)s_cible_y_mm);
    printf("IA go : cible x=%d y=%d mm. 'ia stop' pour arreter.\r\n",
           (int)s_cible_x_mm, (int)s_cible_y_mm);
}

/* Pour la navigation (mission d'Amr) : l'IA conduit jusqu'a un point du repere odometrie,
 * SANS remettre l'odometrie a zero (la localisation des canettes en depend).
 * standoff_mm : s'arreter a cette distance du point (centre des roues -> point), comme approach. */
bool ia_drive_goto(float x_mm, float y_mm, float standoff_mm)
{
    if (ia_policy_init() != 0) { printf("IA : reseau indisponible\r\n"); return false; }
    s_cible_x_mm = x_mm;
    s_cible_y_mm = y_mm;
    s_standoff_m = (standoff_mm > 0.0f) ? standoff_mm * 0.001f : 0.0f;
    s_resultat = 0;
    s_t_depart = s_t_derniere = HAL_GetTick();
    s_auto = AUTO_OFF;
    s_actif = true;
    s_t0_log = s_t_depart;
    evt("START_NAV", (int)x_mm, (int)y_mm);
    printf("[IA] navigation vers x=%d y=%d mm (arret a %d mm)\r\n", (int)x_mm, (int)y_mm, (int)standoff_mm);
    return true;
}

int ia_drive_resultat(void) { return s_actif ? 0 : s_resultat; }

void ia_drive_auto(void)
{
    if (ia_policy_init() != 0) { printf("IA : reseau indisponible\r\n"); return; }
    motor_reset_odom();
    s_standoff_m = 0.0f;
    s_resultat = 0;
    servo_gripper_close();                 /* bras rentres, puis relaches pendant la recherche */
    s_pince_ouverte = false;
    s_bras_relaches = false;
    s_tient_canette = false;
    s_auto = AUTO_CHERCHE;
    s_pas_recherche = 0;
    s_theta_cumul = 0.0f;
    s_theta_prec = motor_get_odom()->theta_rad;
    s_t_depart = s_t_derniere = s_t_etat = HAL_GetTick();
    s_actif = true;
    s_t0_log = s_t_depart;
    evt("START_AUTO", 0, 0);
    printf("IA auto : recherche d'une canette. 'stop' pour arreter.\r\n");
}

void ia_drive_stop(void)
{
    if (s_actif) {
        if (s_resultat == 0) s_resultat = -1;   /* arret avant l'arrivee = echec */
        motor_stop_all();
        evt("END", 0, 0);
        if (s_auto != AUTO_OFF && !s_tient_canette) servo_release_all();   /* economise le 5 V */
    }
    s_actif = false;
    s_auto = AUTO_OFF;
}

bool ia_drive_is_active(void) { return s_actif; }

/* Un pas de conduite IA vers la cible. Renvoie 1 = arrive, -1 = erreur, 0 = en route. */
static int pas_ia(void)
{
    float obs[IA_N_ENTREES], xl, yl;
    construire_obs(obs, &xl, &yl);

    /* Arrivee pour la navigation : a la distance demandee du point, a peu pres face a lui */
    if (s_standoff_m > 0.0f) {
        float d = sqrtf(xl * xl + yl * yl);
        if (d <= s_standoff_m && (xl > 0.0f && fabsf(yl) < 0.35f * xl)) {   /* < ~20 deg */
            motor_stop_all();
            s_resultat = 1;
            printf("[IA] arrive a %d mm du point\r\n", (int)(d * 1000.0f));
            evt("ARRIVE", (int)(xl * 1000.0f), (int)(yl * 1000.0f));
            return 1;
        }
    }
    /* Arrivee : cible devant le capteur couleur, centree entre les bras (cible_dans_la_pince) */
    else if (xl > 0.0f && xl < DIST_LECTURE_M && fabsf(yl) < TOL_LATERALE_M) {
        s_resultat = 1;
        motor_stop_all();
        printf("IA : ARRIVE (x=%d y=%d mm)\r\n", (int)(xl * 1000.0f), (int)(yl * 1000.0f));
        evt("ARRIVE", (int)(xl * 1000.0f), (int)(yl * 1000.0f));
        return 1;
    }

    /* Pince : ouverte quand la cible est a moins de 35 cm (comme bras_ouverts en simulation) */
    if (s_auto != AUTO_OFF && obs[3] > 0.5f && !s_pince_ouverte) {
        servo_gripper_open();
        s_pince_ouverte = true;
    }

    int a = ia_policy_decider(obs);
    if (a < 0) { motor_stop_all(); evt("ERR", 0, 0); printf("IA : erreur reseau, arret\r\n"); return -1; }
    appliquer_action(a);

    if (s_log == 2) {
        /* @D,<ms>,<etat>,<20 entrees x1000>,<action>,<x_mm>,<y_mm>,<theta_mrad> */
        const motor_odom_t *o = motor_get_odom();
        printf("@D,%lu,%d", (unsigned long)(HAL_GetTick() - s_t0_log), (int)s_auto);
        for (int i = 0; i < IA_N_ENTREES; i++) printf(",%d", (int)(obs[i] * 1000.0f));
        printf(",%d,%d,%d,%d\r\n", a, (int)o->x_mm, (int)o->y_mm, (int)(o->theta_rad * 1000.0f));
    } else if (s_log == 1) {
        printf("d=%4d mm  ang=%4d deg  av=%3d  -> %s\r\n",
               (int)(obs[0] * 1000.0f), (int)(obs[1] * 180.0f / PI_F),
               (int)(obs[2] * 1000.0f), k_noms[a]);
    }
    return 0;
}

/* Candidat le plus proche d'un point (repere odometrie, mm). Renvoie l'indice ou -1. */
static int candidat_proche(float x, float y, float *d2_out)
{
    int best = -1;
    float best_d2 = 1e12f;
    for (int k = 0; k < cand_n; k++) {
        float dx = cand_x[k] - x, dy = cand_y[k] - y;
        float d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best_d2 = d2; best = k; }
    }
    *d2_out = best_d2;
    return best;
}

/* Recherche : petits pivots a gauche (300 ms) puis pause (500 ms) pour avoir un tour LiDAR net. */
static void pas_recherche(uint32_t now)
{
    const motor_odom_t *o = motor_get_odom();
    s_theta_cumul += fabsf(ramener_rad(o->theta_rad - s_theta_prec));
    s_theta_prec = o->theta_rad;

    int phase = s_pas_recherche % 8;
    s_pas_recherche++;

    if (phase >= 6) {                      /* robot arrete depuis >= 300 ms : on regarde */
        float d2;
        int k = candidat_proche(o->x_mm, o->y_mm, &d2);
        if (k >= 0) {
            s_cible_x_mm = cand_x[k];
            s_cible_y_mm = cand_y[k];
            s_auto = AUTO_APPROCHE;
            s_t_etat = now;
            printf("IA auto : canette vue a %d mm -> approche\r\n", (int)sqrtf(d2));
            evt("CAN", (int)s_cible_x_mm, (int)s_cible_y_mm);
            return;
        }
    }
    if (s_theta_cumul > 2.2f * PI_F) {
        ia_drive_stop();
        evt("NOCAN", 0, 0);
        printf("IA auto : aucune canette trouvee (un tour complet), arret\r\n");
        return;
    }
    if (phase < 3) appliquer_action(3);    /* pivot gauche */
    else           motor_stop_all();
}

void ia_drive_process(void)
{
    if (!s_actif) return;
    uint32_t now = HAL_GetTick();
    if (now - s_t_derniere < PERIODE_MS) return;
    s_t_derniere = now;

    if (now - s_t_depart > TIMEOUT_MS) {
        evt("TIMEOUT", 0, 0);
        ia_drive_stop();
        printf("IA : temps ecoule (60 s), arret\r\n");
        return;
    }

    switch (s_auto) {
    case AUTO_OFF: {                       /* ia go : cible fixe */
        if (pas_ia() != 0) ia_drive_stop();
        break;
    }
    case AUTO_CHERCHE:
        if (!s_bras_relaches && now - s_t_depart > 800U) {   /* bras rentres : on coupe les servos */
            servo_release_all();
            s_bras_relaches = true;
        }
        pas_recherche(now);
        break;
    case AUTO_APPROCHE: {
        /* Suivi : tant qu'elle est loin, on recale la cible sur la detection la plus proche */
        const motor_odom_t *o = motor_get_odom();
        float dxr = s_cible_x_mm - o->x_mm, dyr = s_cible_y_mm - o->y_mm;
        if (dxr * dxr + dyr * dyr > 300.0f * 300.0f) {
            float d2;
            int k = candidat_proche(s_cible_x_mm, s_cible_y_mm, &d2);
            if (k >= 0 && d2 < (SUIVI_MAX_M * 1000.0f) * (SUIVI_MAX_M * 1000.0f)) {
                s_cible_x_mm = 0.5f * (s_cible_x_mm + cand_x[k]);
                s_cible_y_mm = 0.5f * (s_cible_y_mm + cand_y[k]);
            }
        }
        int r = pas_ia();
        if (r < 0) { ia_drive_stop(); break; }
        if (r > 0) {
            servo_gripper_close();
            s_pince_ouverte = false;
            s_auto = AUTO_SAISIE;
            s_tient_canette = true;            /* on garde la pince serree */
            s_t_etat = now;
        }
        break;
    }
    case AUTO_SAISIE:
        if (now - s_t_etat > 800U) {       /* laisse le temps aux servos de fermer */
            s_resultat = 1;
            ia_drive_stop();
            printf("IA auto : CANETTE ATTRAPEE\r\n");
            evt("CATCH", 0, 0);
        }
        break;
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

void ia_drive_set_log(int niveau) { s_log = (niveau < 0) ? 0 : (niveau > 2 ? 2 : niveau); }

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
    printf("canettes vues au dernier tour : %d\r\n", cand_n);
    for (int k = 0; k < cand_n; k++) {
        printf("  #%d : x=%d y=%d mm (odometrie)\r\n", k, (int)cand_x[k], (int)cand_y[k]);
    }
    int a = ia_policy_init() == 0 ? ia_policy_decider(obs) : -1;
    printf("lidar: sens=%d offset=%d deg | vitesses %d/%d permille | action IA = %s\r\n",
           s_lidar_sens, (int)s_lidar_offset, s_p_lent, s_p_rapide,
           (a >= 0) ? k_noms[a] : "erreur");
}
