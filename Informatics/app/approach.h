#ifndef APP_APPROACH_H
#define APP_APPROACH_H

#include <stdbool.h>

/**
 * @file approach.h
 * @brief Approche d'un point de la table : tourner vers lui, puis avancer en ligne droite.
 *        Non bloquant. Aucune detection d'obstacle pendant le trajet.
 */

/**
 * @brief Lance l'approche du point (x_mm, y_mm), exprime dans le repere de l'odometrie.
 * @param standoff_mm Distance a laquelle s'arreter, mesuree depuis le milieu de l'axe des roues.
 * @return false si un mouvement est deja en cours, si la cible est trop loin
 *         ou si les moteurs refusent la commande.
 */
bool approach_start(float x_mm, float y_mm, float standoff_mm);

/** @brief A appeler periodiquement, apres motor_update(). */
void approach_process(void);

/** @brief Indique si une approche est en cours */
bool approach_is_active(void);

/** @brief true si la derniere approche est arrivee au bout */
bool approach_succeeded(void);

#endif /* APP_APPROACH_H */
