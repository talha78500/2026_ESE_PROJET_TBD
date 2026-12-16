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
/* Mode autonome : cherche une canette au LiDAR, y va, l'attrape avec la pince.
 * PROVISOIRE : detection simple (petit objet isole de 2,5 a 11 cm), en attendant la carte d'Amr. */
void ia_drive_auto(void);
void ia_drive_stop(void);
/* Navigation : conduit jusqu'a (x,y) du repere odometrie sans le remettre a zero, arret a standoff_mm. */
bool ia_drive_goto(float x_mm, float y_mm, float standoff_mm);
/* Resultat du dernier trajet : 0 en cours, 1 arrive, -1 echec (stop, timeout, erreur). */
int ia_drive_resultat(void);
bool ia_drive_is_active(void);

/* A appeler dans RobotTask (toutes les ~5 ms). Ne fait rien si inactif. */
void ia_drive_process(void);

/* Crochets appeles par lidar_app.c pour chaque point valide et a chaque fin de tour. */
void ia_drive_lidar_point(float angle_deg, float distance_mm);
void ia_drive_lidar_scan_end(void);

/* Reglages terrain */
void ia_drive_set_lidar(int8_t sens, float offset_deg);  /* angle_robot = sens*angle_lidar + offset */
void ia_drive_set_speeds(int16_t lent_permille, int16_t rapide_permille);
/* 0 = silencieux, 1 = une ligne lisible par decision,
 * 2 = dataset : "@D,..." (20 entrees, action, pose) par decision et "@E,..." pour les evenements */
void ia_drive_set_log(int niveau);

/* Affiche les 20 entrees courantes et l'action que l'IA choisirait (sans bouger). */
void ia_drive_print_obs(void);

#endif /* IA_DRIVE_H */
