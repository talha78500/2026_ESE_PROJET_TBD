#ifndef LOCALIZATION_H
#define LOCALIZATION_H

/* Localisation des canettes dans le repère de la table.
 * Logique pure : aucun appel HAL ni FreeRTOS, aucune allocation dynamique.
 * Compile et se teste sur PC (voir tests/test_localization.c).
 *
 * Repère table : X, Y en mm. Repère robot : X avant, Y gauche, theta en radians,
 * sens antihoraire positif (convention de motor.c). */

#include <stdbool.h>
#include <stddef.h>

#define LOC_MAX_CANS  3
#define LOC_MAX_ZONES 2

typedef struct {
    float x_mm;       /* position du milieu de l'axe des roues (odométrie) */
    float y_mm;
    float theta_rad;
} loc_pose_t;

/* Une détection du LiDAR, telle que produite par lidar_cans (repère capteur) */
typedef struct {
    float bearing_deg;    /* sens horaire depuis le zéro du capteur, [0, 360[ */
    float distance_mm;    /* distance à la surface de la canette */
} loc_detection_t;

typedef enum { LOC_COLOR_UNKNOWN = 0, LOC_COLOR_RED, LOC_COLOR_GREEN, LOC_COLOR_BLUE } loc_color_t;
typedef enum { LOC_CAN_PENDING = 0, LOC_CAN_DELIVERED, LOC_CAN_IGNORED } loc_can_status_t;

typedef struct {
    bool             used;
    float            x_mm, y_mm;
    loc_color_t      color;
    loc_can_status_t status;
} loc_can_t;

typedef struct {
    float       x_mm, y_mm;
    float       radius_mm;     /* rayon de la zone : une détection dedans est rejetée */
    loc_color_t color;
    bool        occupied;
} loc_zone_t;

typedef struct {
    /* Plateau de la table, repère table */
    float min_x_mm, max_x_mm, min_y_mm, max_y_mm;
    float wall_margin_mm;       /* une détection à moins de cette marge d'un mur est rejetée */
    float lidar_offset_mm;      /* d_L : centre LiDAR - milieu des roues, positif vers l'avant */
    float can_radius_mm;        /* rayon ajouté à la distance mesurée (~22 mm) */
    float assoc_threshold_mm;   /* seuil d'association à une canette déjà mémorisée (~100 mm) */
    bool  lidar_mirrored;       /* false : phi = 180 - bearing ; true : phi = bearing - 180 */
} loc_config_t;

typedef struct {
    loc_config_t cfg;
    loc_can_t    cans[LOC_MAX_CANS];
    loc_zone_t   zones[LOC_MAX_ZONES];
} loc_t;

void loc_init(loc_t *loc, const loc_config_t *cfg);

/* LOC-05 : détection LiDAR -> coordonnées table. */
void loc_lidar_to_table(const loc_config_t *cfg, const loc_pose_t *pose,
                        const loc_detection_t *det, float *x_mm, float *y_mm);

/* LOC-04, 06, 07, 08 : intègre un scan complet (robot arrêté, LOC-03).
 * Retourne le nombre de détections prises en compte (nouvelles ou associées). */
size_t loc_update_from_scan(loc_t *loc, const loc_pose_t *pose,
                            const loc_detection_t *dets, size_t n);

/* LOC-09 : indice de la canette en attente la plus proche du robot, -1 s'il n'y en a pas. */
int loc_select_nearest(const loc_t *loc, const loc_pose_t *pose);

/* Distance (mm) et angle à tourner (deg, positif = gauche) pour viser un point table.
 * Sert à orienter le robot avant l'approche. */
void loc_aim(const loc_pose_t *pose, float x_mm, float y_mm, float *dist_mm, float *turn_deg);

void loc_set_status(loc_t *loc, int index, loc_can_status_t status);
void loc_set_color(loc_t *loc, int index, loc_color_t color);

#endif /* LOCALIZATION_H */
