/* ia_stub.c : remplace ia_drive.c + ia_policy.c dans le firmware SANS IA (option CMake TBD_AVEC_IA=OFF).
 * Memes fonctions, vides : le reste du firmware (shell, lidar_app, RobotTask) compile sans changement.
 * Sert a comparer le robot avec et sans IA (memoire Flash/RAM, comportement). */
#include "ia_drive.h"
#include "ia_policy.h"
#include <stdio.h>

static void absente(void) { printf("IA absente : firmware compile sans IA (TBD_AVEC_IA=OFF)\r\n"); }

void ia_drive_start(float dist_mm, float angle_deg) { (void)dist_mm; (void)angle_deg; absente(); }
void ia_drive_auto(void)                            { absente(); }
void ia_drive_stop(void)                            { }
bool ia_drive_goto(float x, float y, float s)       { (void)x; (void)y; (void)s; absente(); return false; }
int  ia_drive_resultat(void)                        { return -1; }
bool ia_drive_is_active(void)                       { return false; }
void ia_drive_process(void)                         { }
void ia_drive_lidar_point(float a, float d)         { (void)a; (void)d; }
void ia_drive_lidar_scan_end(void)                  { }
void ia_drive_set_lidar(int8_t s, float o)          { (void)s; (void)o; absente(); }
void ia_drive_set_speeds(int16_t l, int16_t r)      { (void)l; (void)r; absente(); }
void ia_drive_set_log(int niveau)                   { (void)niveau; }
void ia_drive_print_obs(void)                       { absente(); }
int  ia_policy_init(void)                           { return -1; }
int  ia_policy_decider(const float obs[IA_N_ENTREES]) { (void)obs; return -1; }
int  ia_policy_autotest(void)                       { absente(); return -1; }
