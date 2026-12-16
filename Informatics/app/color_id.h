#ifndef APP_COLOR_ID_H
#define APP_COLOR_ID_H

/* Couleur d'une canette a partir des mesures brutes. Logique pure.
 * Rouge / vert : reprend color.c (components/TOFF_couleur). Ajoute le bleu.
 * TODO : seuils a calibrer sur les vraies canettes. */

#include <stdbool.h>
#include <stdint.h>

#include "localization.h"

#define COLOR_ID_SAMPLES    5U    /* mesures exploitables voulues */
#define COLOR_ID_MAX_TRIES  15U
#define COLOR_ID_MIN_VOTES  3U    /* en dessous : couleur incertaine */

typedef struct {
    uint8_t votes[4];             /* indices : loc_color_t */
    uint8_t total;
} color_id_t;

loc_color_t color_id_classify(uint16_t clear, uint16_t red, uint16_t green, uint16_t blue);
void color_id_reset(color_id_t *me);
/* Ajoute une mesure ; true quand on peut conclure */
bool color_id_add(color_id_t *me, loc_color_t color);
loc_color_t color_id_result(const color_id_t *me);

#endif /* APP_COLOR_ID_H */
