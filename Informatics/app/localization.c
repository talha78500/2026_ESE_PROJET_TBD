#include "localization.h"

#include <math.h>
#include <string.h>

#define DEG2RAD 0.01745329252f
#define RAD2DEG 57.2957795131f
#define PI_F    3.14159265359f

static float wrap_pi(float a)
{
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

static float dist2d(float x0, float y0, float x1, float y1)
{
    return hypotf(x1 - x0, y1 - y0);
}

void loc_init(loc_t *loc, const loc_config_t *cfg)
{
    memset(loc, 0, sizeof(*loc));
    loc->cfg = *cfg;
}

void loc_lidar_to_table(const loc_config_t *cfg, const loc_pose_t *pose,
                        const loc_detection_t *det, float *x_mm, float *y_mm)
{
    /* Angle de la canette dans le repère robot (0 = avant, + = gauche) */
    float phi_deg = cfg->lidar_mirrored ? (det->bearing_deg - 180.0f)
                                        : (180.0f - det->bearing_deg);
    float phi = phi_deg * DEG2RAD;
    float r   = det->distance_mm + cfg->can_radius_mm;

    *x_mm = pose->x_mm + cfg->lidar_offset_mm * cosf(pose->theta_rad)
                       + r * cosf(pose->theta_rad + phi);
    *y_mm = pose->y_mm + cfg->lidar_offset_mm * sinf(pose->theta_rad)
                       + r * sinf(pose->theta_rad + phi);
}

/* LOC-04 : hors du plateau, ou trop près d'un mur */
static bool on_table(const loc_config_t *c, float x, float y)
{
    return x > c->min_x_mm + c->wall_margin_mm && x < c->max_x_mm - c->wall_margin_mm &&
           y > c->min_y_mm + c->wall_margin_mm && y < c->max_y_mm - c->wall_margin_mm;
}

/* LOC-08 : à l'intérieur d'une zone de dépôt */
static bool in_zone(const loc_t *loc, float x, float y)
{
    for (int i = 0; i < LOC_MAX_ZONES; ++i) {
        const loc_zone_t *z = &loc->zones[i];
        if (z->radius_mm > 0.0f && dist2d(x, y, z->x_mm, z->y_mm) < z->radius_mm) {
            return true;
        }
    }
    return false;
}

size_t loc_update_from_scan(loc_t *loc, const loc_pose_t *pose,
                            const loc_detection_t *dets, size_t n)
{
    size_t accepted = 0;
    for (size_t i = 0; i < n; ++i) {
        float x, y;
        loc_lidar_to_table(&loc->cfg, pose, &dets[i], &x, &y);

        if (!on_table(&loc->cfg, x, y) || in_zone(loc, x, y)) {
            continue;
        }

        /* LOC-07 : canette mémorisée la plus proche, sous le seuil */
        int   best = -1;
        float best_d = loc->cfg.assoc_threshold_mm;
        for (int k = 0; k < LOC_MAX_CANS; ++k) {
            if (!loc->cans[k].used) continue;
            float d = dist2d(x, y, loc->cans[k].x_mm, loc->cans[k].y_mm);
            if (d < best_d) { best_d = d; best = k; }
        }

        if (best >= 0) {
            /* Canette ignorée ou livrée : on ne la met pas à jour et on ne la sélectionne pas */
            if (loc->cans[best].status == LOC_CAN_PENDING) {
                loc->cans[best].x_mm = x;
                loc->cans[best].y_mm = y;
                ++accepted;
            }
            continue;
        }

        /* Nouvelle canette, s'il reste de la place (LOC-06) */
        for (int k = 0; k < LOC_MAX_CANS; ++k) {
            if (!loc->cans[k].used) {
                loc->cans[k] = (loc_can_t){ true, x, y, LOC_COLOR_UNKNOWN, LOC_CAN_PENDING };
                ++accepted;
                break;
            }
        }
    }
    return accepted;
}

int loc_select_nearest(const loc_t *loc, const loc_pose_t *pose)
{
    int   best = -1;
    float best_d = 0.0f;
    for (int k = 0; k < LOC_MAX_CANS; ++k) {
        const loc_can_t *c = &loc->cans[k];
        if (!c->used || c->status != LOC_CAN_PENDING) continue;
        float d = dist2d(pose->x_mm, pose->y_mm, c->x_mm, c->y_mm);
        if (best < 0 || d < best_d) { best = k; best_d = d; }
    }
    return best;
}

void loc_aim(const loc_pose_t *pose, float x_mm, float y_mm, float *dist_mm, float *turn_deg)
{
    float dx = x_mm - pose->x_mm;
    float dy = y_mm - pose->y_mm;
    *dist_mm  = hypotf(dx, dy);
    *turn_deg = wrap_pi(atan2f(dy, dx) - pose->theta_rad) * RAD2DEG;
}

void loc_set_status(loc_t *loc, int index, loc_can_status_t status)
{
    if (index >= 0 && index < LOC_MAX_CANS) loc->cans[index].status = status;
}

void loc_set_color(loc_t *loc, int index, loc_color_t color)
{
    if (index >= 0 && index < LOC_MAX_CANS) loc->cans[index].color = color;
}
