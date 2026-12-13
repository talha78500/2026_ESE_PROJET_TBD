#include "localization.h"

#include <math.h>
#include <stdio.h>

static int failures;

#define CHECK(cond, msg) do { if (!(cond)) { printf("ECHEC : %s\n", msg); ++failures; } \
                              else { printf("ok     : %s\n", msg); } } while (0)

static int near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

static loc_config_t config(void)
{
    return (loc_config_t){
        .min_x_mm = 0, .max_x_mm = 1000, .min_y_mm = -500, .max_y_mm = 500,
        .wall_margin_mm = 30, .lidar_offset_mm = 58.359f, .can_radius_mm = 22.0f,
        .assoc_threshold_mm = 100.0f, .lidar_mirrored = false
    };
}

int main(void)
{
    loc_config_t cfg = config();
    loc_pose_t origin = { 100.0f, 0.0f, 0.0f };
    float x, y;

    /* Canette à 300 mm devant le centre du LiDAR : bearing 180, D = 278 (test de la spec) */
    loc_lidar_to_table(&cfg, &origin, &(loc_detection_t){180.0f, 278.0f}, &x, &y);
    CHECK(near(x, 100.0f + 58.359f + 300.0f, 0.1f) && near(y, 0.0f, 0.1f), "canette devant");

    /* Canette à gauche : bearing 90 */
    loc_lidar_to_table(&cfg, &origin, &(loc_detection_t){90.0f, 278.0f}, &x, &y);
    CHECK(near(x, 100.0f + 58.359f, 0.1f) && near(y, 300.0f, 0.1f), "canette a gauche");

    /* Canette à droite : bearing 270 */
    loc_lidar_to_table(&cfg, &origin, &(loc_detection_t){270.0f, 278.0f}, &x, &y);
    CHECK(near(y, -300.0f, 0.1f), "canette a droite");

    /* Sens inversé du LiDAR : bearing 270 devient la gauche */
    cfg.lidar_mirrored = true;
    loc_lidar_to_table(&cfg, &origin, &(loc_detection_t){270.0f, 278.0f}, &x, &y);
    CHECK(near(y, 300.0f, 0.1f), "mode inverse : bearing 270 = gauche");
    cfg.lidar_mirrored = false;

    /* Robot tourné de 90 deg (face à +Y) : la canette devant est à +Y */
    loc_pose_t facing_y = { 100.0f, 0.0f, 1.57079633f };
    loc_lidar_to_table(&cfg, &facing_y, &(loc_detection_t){180.0f, 278.0f}, &x, &y);
    CHECK(near(x, 100.0f, 0.5f) && near(y, 358.359f, 0.5f), "robot tourne de 90 deg");

    /* Association et mémoire */
    loc_t loc;
    loc_init(&loc, &cfg);
    loc.zones[0] = (loc_zone_t){ 900.0f, 400.0f, 100.0f, LOC_COLOR_RED, false };

    loc_detection_t scan[] = { {180.0f, 278.0f}, {90.0f, 200.0f} };
    CHECK(loc_update_from_scan(&loc, &origin, scan, 2) == 2, "2 canettes mémorisées");
    loc_detection_t again[] = { {180.0f, 290.0f} };      /* même canette, 12 mm plus loin */
    loc_update_from_scan(&loc, &origin, again, 1);
    int count = 0;
    for (int i = 0; i < LOC_MAX_CANS; ++i) count += loc.cans[i].used;
    CHECK(count == 2, "meme canette associee, pas de doublon");

    /* Rejets : hors du plateau et dans une zone */
    loc_detection_t outside[] = { {180.0f, 900.0f} };    /* x ~ 1058 : au-delà du mur */
    CHECK(loc_update_from_scan(&loc, &origin, outside, 1) == 0, "hors table rejetee");
    loc_pose_t near_zone = { 800.0f, 400.0f, 0.0f };
    loc_detection_t in_zone[] = { {180.0f, 40.0f} };     /* x ~ 920, y = 400 : dans la zone */
    CHECK(loc_update_from_scan(&loc, &near_zone, in_zone, 1) == 0, "dans une zone rejetee");

    /* Sélection de la plus proche, puis exclusion des canettes traitées */
    int first = loc_select_nearest(&loc, &origin);
    /* Canette a gauche : ~230 mm du robot. Canette devant : ~370 mm. */
    CHECK(first >= 0 && near(loc.cans[first].y_mm, 222.0f, 20.0f), "selection : la canette a gauche (la plus proche)");
    loc_set_status(&loc, first, LOC_CAN_IGNORED);
    int second = loc_select_nearest(&loc, &origin);
    CHECK(second >= 0 && second != first, "selection : l'ignoree n'est plus choisie");
    loc_set_status(&loc, second, LOC_CAN_DELIVERED);
    CHECK(loc_select_nearest(&loc, &origin) == -1, "selection : plus rien en attente");

    /* Une canette ignorée n'est pas mise à jour par une nouvelle détection proche d'elle */
    float before = loc.cans[first].y_mm;
    loc_detection_t moved[] = { {90.0f, 210.0f} };       /* 10 mm plus loin que la canette ignorée */
    loc_update_from_scan(&loc, &origin, moved, 1);
    CHECK(near(loc.cans[first].y_mm, before, 0.01f), "canette ignoree non mise a jour");

    /* Viser un point */
    float d, turn;
    loc_aim(&origin, 100.0f, 300.0f, &d, &turn);
    CHECK(near(d, 300.0f, 0.1f) && near(turn, 90.0f, 0.1f), "viser un point a gauche : +90 deg");

    printf("\n%s (%d echec(s))\n", failures ? "ECHEC" : "TOUT EST OK", failures);
    return failures ? 1 : 0;
}
