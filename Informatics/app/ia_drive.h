/*
 * ia_drive.h - Conduite par l'IA vers une cible (test terrain)
 *
 * Toutes les 100 ms : capteurs -> 20 entrees -> ia_policy -> action -> moteurs.
 * Cible donnee en relatif au depart (distance, angle), suivie par l'odometrie.
 * PROVISOIRE : en attendant la carte d'Amr, la cible n'est pas detectee, on la donne a la main.
 */
#ifndef IA_DRIVE_H
#define IA_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

/* Lance la conduite vers une cible a dist_mm, angle_deg (+ = a gauche) du robot. */
void ia_drive_start(float dist_mm, float angle_deg);
void ia_drive_stop(void);
bool ia_drive_is_active(void);

/* A appeler dans RobotTask (toutes les ~5 ms). Ne fait rien si inactif. */
void ia_drive_process(void);

/* Crochets appeles par lidar_app.c pour chaque point valide et a chaque fin de tour. */
void ia_drive_lidar_point(float angle_deg, float distance_mm);
void ia_drive_lidar_scan_end(void);

/* Reglages terrain */
void ia_drive_set_lidar(int8_t sens, float offset_deg);  /* angle_robot = sens*angle_lidar + offset */
void ia_drive_set_speeds(int16_t lent_permille, int16_t rapide_permille);
void ia_drive_set_verbose(bool on);

/* Affiche les 20 entrees courantes et l'action que l'IA choisirait (sans bouger). */
void ia_drive_print_obs(void);

#endif /* IA_DRIVE_H */
