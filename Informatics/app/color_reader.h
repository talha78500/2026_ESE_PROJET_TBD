#ifndef APP_COLOR_READER_H
#define APP_COLOR_READER_H

/* Lecture de la couleur avec l'APDS-9960 (I2C1), sans attente bloquante. */

#include <stdbool.h>
#include <stdint.h>

#include "localization.h"

/* Lance une identification. false si le capteur ne repond pas. */
bool color_reader_start(uint32_t now_ms);

/* true quand le resultat est disponible (ecrit dans *color) */
bool color_reader_poll(uint32_t now_ms, loc_color_t *color);

/* Derniere mesure brute, pour la calibration. false si pas encore prete. */
bool color_reader_raw(uint16_t *clear, uint16_t *red, uint16_t *green, uint16_t *blue);

#endif /* APP_COLOR_READER_H */
