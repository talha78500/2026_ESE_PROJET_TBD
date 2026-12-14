/*
 * ia_policy.h - Politique IA (reseau PPO genere par X-CUBE-AI)
 *
 * Seul module de l'app qui connait X-CUBE-AI. Le reste du firmware
 * donne 20 valeurs et recoit une action 0..5.
 *
 * Entrees (meme ordre que Simulation/robot_env.py, _get_obs) :
 *   [0] distance cible (m)      [1] angle cible (rad, -pi..pi)
 *   [2] capteur avant (m, 0..0.30)  [3] bras ouverts (0/1)
 *   [4..19] 16 secteurs LiDAR (m, 0..2), secteur i centre sur -pi + (i+0.5)*22.5 deg
 *
 * Sorties (actions, roues gauche/droite en m/s dans la simulation) :
 *   0 tout droit (0.15;0.15)   1 gauche (0.10;0.15)   2 droite (0.15;0.10)
 *   3 pivot gauche (-0.15;0.15) 4 pivot droite (0.15;-0.15) 5 recul (-0.10;-0.10)
 */
#ifndef IA_POLICY_H
#define IA_POLICY_H

#include <stdint.h>

#define IA_N_ENTREES 20
#define IA_N_ACTIONS 6

/* Cree le reseau. A appeler une fois au demarrage. 0 = OK, -1 = erreur. */
int ia_policy_init(void);

/* Calcule l'action pour une observation. Renvoie 0..5, ou -1 si erreur. */
int ia_policy_decider(const float obs[IA_N_ENTREES]);

/* Test embarque : joue les 20 vecteurs de reference (memes que la simulation),
 * affiche les actions et le temps de calcul. Renvoie le nombre d'actions identiques. */
int ia_policy_autotest(void);

#endif /* IA_POLICY_H */
