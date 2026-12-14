"""Mission complète : identifier toutes les canettes, attraper les rouges/vertes, ignorer les bleues.

Répartition du travail (comme sur le vrai robot) :
- ALGO CLASSIQUE (ce fichier) = la machine à états de la mission :
    1. choisir la canette NON IDENTIFIÉE la plus proche (au début elles sont toutes grises) ;
    2. donner sa position au cerveau ;
    3. une fois devant elle, lire la couleur (le capteur est devant, sous les pinces) ;
    4. bleue -> on la marque, elle devient un simple obstacle ; rouge/verte -> attrapée ;
    5. recommencer jusqu'à ce qu'il ne reste plus de grise.
- IA (ppo_robot.zip) = « aller jusqu'à la cible et s'aligner, sans rien toucher ».
  Elle ne connaît PAS les couleurs : pour elle, toute autre canette est un obstacle.

TODO : transporter les rouges/vertes jusqu'à leur zone (pour l'instant elles disparaissent
dans la pince).

Utilisation :
    python mission.py          -> regarder 8 missions en parallèle
    python mission.py eval     -> bilan sur 100 missions, sans affichage
"""
import sys
from collections import Counter
import numpy as np
from stable_baselines3 import PPO

from robot_env import RobotEnv, SPACE, ANGLE_BRAS_APPROCHE, DIST_APRES_RECUL

ACTION_RECULER = 5

N_CANETTES = 6
COULEURS = ["rouge", "vert", "bleu"]
MAX_PAS_MISSION = 5000      # 500 s de jeu


class Mission:
    def __init__(self, model, seed):
        self.model = model
        self.env = env = RobotEnv()
        env.reset(seed=int(seed))           # place le robot ; cible et obstacles remplacés juste après
        rng = env.np_random

        objets, pos = [env._pos()], []
        essais = 0
        while len(pos) < N_CANETTES and essais < 1000:
            p = env._tirer_point()
            if env._place_libre(p, objets):
                pos.append(p)
                objets.append(p)
            essais += 1
        self.n = len(pos)
        self.pos = np.array(pos)
        self.couleur = rng.choice(COULEURS, self.n)   # la vérité, CACHÉE au robot
        self.identifiee = np.zeros(self.n, dtype=bool)
        self.attrapee = np.zeros(self.n, dtype=bool)
        self.pas = 0
        self.etat = "en_cours"                        # en_cours / terminee / collision / bloque
        self.phase = "aller"                          # aller (IA) / recul (classique)
        self._choisir_cible()

    # ---------- la machine à états (algo classique) ----------
    def _choisir_cible(self):
        env = self.env
        restantes = np.flatnonzero(~self.identifiee)
        if len(restantes) == 0:
            self.cible, env.target, self.etat = None, None, "terminee"
            return
        distances = np.linalg.norm(self.pos[restantes] - env._pos(), axis=1)
        self.cible = restantes[np.argmin(distances)]            # la plus proche
        env.target = self.pos[self.cible].copy()
        autres = [i for i in range(self.n) if i != self.cible and not self.attrapee[i]]
        env.bleues = self.pos[autres].reshape(-1, 2)            # tout le reste = obstacles
        env.steps = 0
        env.prev_dist = env._distance()
        self.obs = env._get_obs()

    def step(self):
        if self.etat != "en_cours":
            return
        env = self.env
        if self.phase == "recul":
            # comportement CLASSIQUE (pas l'IA) : reculer bras ouverts pour sortir la bleue des pinces
            self.obs, _, _, _, info = env.step(ACTION_RECULER)
            self.pas += 1
            self.pas_recul += 1
            x_bleue, _ = env._vers_robot(self.pos[self.bleue_lue])
            if info["issue"] in ("canette", "mur"):
                self.etat = "collision"
            elif x_bleue >= DIST_APRES_RECUL or self.pas_recul > 30:
                env.bras_forces = None                 # on referme, la bleue est dehors
                env.steps = 0
                env.prev_dist = env._distance()
                self.obs = env._get_obs()
                self.phase = "aller"
            return

        action, _ = self.model.predict(self.obs, deterministic=True)
        self.obs, _, _, _, info = env.step(action)
        self.pas += 1

        issue = info["issue"]
        if issue == "gagne":                       # devant la canette, bien aligné : lecture couleur
            i = self.cible
            self.identifiee[i] = True
            if self.couleur[i] != "bleu":
                self.attrapee[i] = True            # TODO : l'emmener dans sa zone
            self._choisir_cible()
            if self.couleur[i] == "bleu" and self.etat == "en_cours":
                self.phase, self.bleue_lue, self.pas_recul = "recul", i, 0
                env.bras_forces = ANGLE_BRAS_APPROCHE   # garder les bras ouverts pendant le recul
        elif issue in ("canette", "mur"):
            self.etat = "collision"
        elif issue == "temps":
            self.etat = "bloque"                   # n'a pas atteint la cible en MAX_STEPS
        if self.etat == "en_cours" and self.pas >= MAX_PAS_MISSION:
            self.etat = "bloque"

    def maj_affichage(self):
        """Ce que le viewer dessine : grises tant que non identifiées."""
        self.env.affichage_canettes = [
            (self.pos[i], self.couleur[i] if self.identifiee[i] else "gris")
            for i in range(self.n) if not self.attrapee[i]
        ]

    def bilan(self):
        bleues = self.couleur == "bleu"
        return {
            "identifiees": int(self.identifiee.sum()),
            "attrapees": int(self.attrapee.sum()),
            "a_attraper": int((~bleues).sum()),
            "bleue_touchee": self.etat == "collision",
        }


# ---------- affichage ----------
def regarder(model):
    from viewer import Viewer
    N = 8
    viewer = Viewer(N, colonnes=4, space=SPACE)
    rng = np.random.default_rng()
    total = Counter()
    while True:
        missions = [Mission(model, s) for s in rng.integers(0, 1_000_000, N)]
        traces = [[(m.env.x, m.env.y)] for m in missions]
        while any(m.etat == "en_cours" for m in missions):
            if not viewer.evenements():
                viewer.fermer()
                return
            for k, m in enumerate(missions):
                m.step()
                if m.etat == "en_cours":
                    traces[k] = (traces[k] + [(m.env.x, m.env.y)])[-400:]
                m.maj_affichage()
            etats = [{"terminee": "gagne", "en_cours": "en_cours"}.get(m.etat, "perdu") for m in missions]
            ident = sum(m.identifiee.sum() for m in missions)
            attr = sum(m.attrapee.sum() for m in missions)
            viewer.dessiner([m.env for m in missions], traces, etats,
                            f"Missions - total : {total['terminee']} réussies, "
                            f"{total['collision']} collisions, {total['bloque']} bloquées",
                            f"identifiées {ident}/{N * N_CANETTES}   attrapées {attr}   (Échap = quitter)")
            viewer.horloge.tick(120)
        total.update(m.etat for m in missions)
        for _ in range(90):                        # pause pour voir le résultat
            if not viewer.evenements():
                viewer.fermer()
                return
            viewer.horloge.tick(60)


def evaluer(model, n=100):
    etats, ident, attr, a_attr, pas = Counter(), 0, 0, 0, []
    for s in range(n):
        m = Mission(model, 5000 + s)
        while m.etat == "en_cours":
            m.step()
        b = m.bilan()
        etats[m.etat] += 1
        ident += b["identifiees"]
        attr += b["attrapees"]
        a_attr += b["a_attraper"]
        if m.etat == "terminee":
            pas.append(m.pas)
    print(f"Sur {n} missions de {N_CANETTES} canettes :")
    print(f"  terminées {etats['terminee']} | collision {etats['collision']} | bloquées {etats['bloque']}")
    print(f"  canettes identifiées {ident}/{n * N_CANETTES} | rouges/vertes attrapées {attr}/{a_attr}")
    if pas:
        print(f"  durée moyenne d'une mission réussie : {np.mean(pas) * 0.1:.0f} s")


if __name__ == "__main__":
    model = PPO.load("ppo_robot")
    if len(sys.argv) > 1 and sys.argv[1] == "eval":
        evaluer(model)
    else:
        regarder(model)
