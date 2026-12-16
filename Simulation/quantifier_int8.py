"""Quantifie le cerveau PPO en int8 et écrit le fichier C pour la STM32.

    python quantifier_int8.py [modele.zip] [sortie.h]

Par défaut : ppo_robot_v8_bon.zip (le cerveau flashé sur le robot) -> ../Informatics/components/ai/robot_poids_int8.h

Principe (quantification symétrique, une échelle par neurone) :
    échelle[j] = max |w[j, i]| / 127
    w_int8[j, i] = round(w[j, i] / échelle[j])        (entre -127 et 127)
Sur la carte :  y[j] = échelle[j] * somme_i(w_int8[j, i] * x[i]) + biais[j]
Les entrées x et les biais restent en float : seuls les poids passent sur 1 octet.

Le script vérifie ensuite que la version int8 choisit les mêmes actions que le
modèle float sur les 20 vecteurs de test et sur des observations de simulation.
"""
import os
import sys

import numpy as np
from stable_baselines3 import PPO

ICI = os.path.dirname(os.path.abspath(__file__))
MODELE = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ICI, "ppo_robot_v8_bon.zip")
SORTIE = sys.argv[2] if len(sys.argv) > 2 else os.path.join(
    ICI, "..", "Informatics", "components", "ai", "robot_poids_int8.h")


def couches_float(model):
    """Les 3 couches linéaires de l'acteur : (poids [sorties, entrées], biais)."""
    pol = model.policy
    lin = [m for m in pol.mlp_extractor.policy_net if hasattr(m, "weight")]
    lin.append(pol.action_net)
    return [(l.weight.detach().numpy().astype(np.float64),
             l.bias.detach().numpy().astype(np.float64)) for l in lin]


def quantifier(W):
    echelle = np.abs(W).max(axis=1) / 127.0
    echelle[echelle == 0] = 1.0
    q = np.clip(np.round(W / echelle[:, None]), -127, 127).astype(np.int8)
    return q, echelle


def forward(couches, x):
    for k, (W, b) in enumerate(couches):
        x = W @ x + b
        if k < len(couches) - 1:
            x = np.tanh(x)
    return x


def tableau_c(type_c, nom, valeurs, par_ligne, fmt, fin="\n"):
    lignes = []
    for i in range(0, len(valeurs), par_ligne):
        lignes.append("    " + ", ".join(fmt(v) for v in valeurs[i:i + par_ligne]))
    return f"static const {type_c} {nom}[{len(valeurs)}] = {{\n" + ",\n".join(lignes) + "\n};\n" + fin


def main():
    model = PPO.load(MODELE, device="cpu")
    flt = couches_float(model)
    noms = ["C1", "C2", "SORTIE"]

    q_couches, txt = [], []
    txt.append("/* Fichier GÉNÉRÉ par Simulation/quantifier_int8.py : ne pas modifier à la main. */\n")
    txt.append("/* Poids de l'acteur PPO quantifiés en int8 (une échelle float par neurone).       */\n")
    txt.append("/* Neurone j de la couche K :  y[j] = K_ECHELLE[j] * somme_i(K_POIDS[j*N_ENTREES + i] * x[i]) + K_BIAIS[j] */\n")
    txt.append("#ifndef ROBOT_POIDS_INT8_H\n#define ROBOT_POIDS_INT8_H\n\n#include <stdint.h>\n\n")
    for nom, (W, _) in zip(noms, flt):
        txt.append(f"#define {nom}_N_ENTREES {W.shape[1]}\n#define {nom}_N_SORTIES {W.shape[0]}\n")
    for nom, (W, b) in zip(noms, flt):
        q, e = quantifier(W)
        q_couches.append((q.astype(np.float64) * e[:, None], b))
        txt.append(f"\n/* ---- {nom} : {W.shape[1]} -> {W.shape[0]} ---- */\n")
        txt.append(tableau_c("int8_t", f"{nom}_POIDS", q.ravel().tolist(), 16, str, "\n"))
        txt.append(tableau_c("float", f"{nom}_ECHELLE", e.astype(np.float32).tolist(), 4, lambda v: f"{v:.9e}f"))
        txt.append(tableau_c("float", f"{nom}_BIAIS", b.astype(np.float32).tolist(), 4, lambda v: f"{v:.9e}f", ""))
    txt.append("\n#endif /* ROBOT_POIDS_INT8_H */\n")

    with open(SORTIE, "w", encoding="utf-8", newline="\n") as f:
        f.write("".join(txt))
    n = sum(W.size for W, _ in flt)
    print(f"Écrit : {os.path.normpath(SORTIE)}  ({n} poids -> {n / 1024:.1f} Ko en int8)")

    # --- vérification 1 : les 20 vecteurs de test (ceux que rejoue la commande 'ia') ---
    obs = np.loadtxt(os.path.join(ICI, "test_vecteurs_obs.csv"), delimiter=",")
    att = np.loadtxt(os.path.join(ICI, "test_vecteurs_actions.csv"), dtype=int)
    a8 = np.array([np.argmax(forward(q_couches, o)) for o in obs])
    print(f"Vecteurs de test : {(a8 == att).sum()}/20 identiques")

    # --- vérification 2 : observations rencontrées en simulation ---
    sys.path.insert(0, ICI)
    from robot_env import RobotEnv
    env, egal, total = RobotEnv(), 0, 0
    o, _ = env.reset(seed=1)
    while total < 2000:
        af = int(np.argmax(forward(flt, o)))
        egal += af == int(np.argmax(forward(q_couches, o)))
        total += 1
        o, _, fin, coupe, _ = env.step(af)
        if fin or coupe:
            o, _ = env.reset()
    print(f"Simulation : {egal}/{total} décisions identiques ({100 * egal / total:.1f} %)")


if __name__ == "__main__":
    main()
