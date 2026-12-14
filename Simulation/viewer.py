"""Affichage pygame : plusieurs arènes côte à côte, un robot par arène.

Ne modifie pas l'environnement : on lit juste env.x, env.y, env.theta,
env.target et env.space après chaque step().
"""
import sys
import numpy as np
import pygame

from robot_env import RAYON_CANETTE, DIST_LECTURE, LIDAR_MIN, RAYON_CHASSIS, EPAISSEUR_BRAS

PX_PAR_M = 100          # échelle : 1 m = 100 pixels
BLEUE = (40, 70, 200)
COULEURS_CANETTE = {"gris": (150, 150, 150), "rouge": (220, 40, 40),
                    "vert": (40, 170, 60), "bleu": BLEUE}
RAYON_LIDAR = (255, 170, 60)
MARGE_PX = 10
HAUT_BANDEAU = 60

FOND = (24, 26, 32)
ARENE = (240, 240, 235)
MUR = (60, 60, 70)
ROBOT = (40, 110, 220)
CIBLE = (220, 50, 50)
TRACE = (150, 180, 230)
GAGNE = (40, 170, 80)
PERDU = (200, 60, 60)
TEXTE = (235, 235, 235)


class Viewer:
    def __init__(self, n, colonnes, space):
        pygame.init()
        self.n = n
        self.colonnes = colonnes
        self.lignes = int(np.ceil(n / colonnes))
        self.w_arene = int(space[0] * PX_PAR_M)
        self.h_arene = int(space[1] * PX_PAR_M)
        largeur = colonnes * (self.w_arene + MARGE_PX) + MARGE_PX
        hauteur = HAUT_BANDEAU + self.lignes * (self.h_arene + MARGE_PX) + MARGE_PX
        self.ecran = pygame.display.set_mode((largeur, hauteur))
        pygame.display.set_caption("Robot TBD - entraînement PPO")
        self.police = pygame.font.SysFont("consolas", 20)
        self.petite = pygame.font.SysFont("consolas", 14)
        self.horloge = pygame.time.Clock()

    # coin haut-gauche de l'arène i
    def _origine(self, i):
        col, lig = i % self.colonnes, i // self.colonnes
        return (MARGE_PX + col * (self.w_arene + MARGE_PX),
                HAUT_BANDEAU + MARGE_PX + lig * (self.h_arene + MARGE_PX))

    # mètres (y vers le haut) -> pixels (y vers le bas)
    def _px(self, i, x, y):
        ox, oy = self._origine(i)
        return int(ox + x * PX_PAR_M), int(oy + self.h_arene - y * PX_PAR_M)

    def evenements(self):
        """À appeler souvent : sinon Windows dit « ne répond pas ». Renvoie False si fermé."""
        for e in pygame.event.get():
            if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE):
                return False
        return True

    def bandeau(self, ligne1, ligne2=""):
        pygame.draw.rect(self.ecran, FOND, (0, 0, self.ecran.get_width(), HAUT_BANDEAU))
        self.ecran.blit(self.police.render(ligne1, True, TEXTE), (MARGE_PX, 8))
        self.ecran.blit(self.petite.render(ligne2, True, TEXTE), (MARGE_PX, 36))

    def dessiner(self, envs, traces, etats, ligne1, ligne2=""):
        self.ecran.fill(FOND)
        self.bandeau(ligne1, ligne2)
        for i, env in enumerate(envs):
            ox, oy = self._origine(i)
            pygame.draw.rect(self.ecran, ARENE, (ox, oy, self.w_arene, self.h_arene))
            couleur_mur = {"gagne": GAGNE, "perdu": PERDU}.get(etats[i], MUR)
            pygame.draw.rect(self.ecran, couleur_mur, (ox, oy, self.w_arene, self.h_arene), 3)

            # on ne dessine que dans cette arène (sinon les traits débordent chez la voisine)
            self.ecran.set_clip(pygame.Rect(ox, oy, self.w_arene, self.h_arene))
            # LiDAR : points bruts valides (petits points) + ce que voit l'IA (1 trait par secteur)
            lx, ly = env._position_lidar()
            angles, dist, valide = env.lidar_points
            for ang, d in zip(env.theta + angles[valide], dist[valide]):
                if d < 2.0:
                    self.ecran.set_at(self._px(i, lx + d * np.cos(ang), ly + d * np.sin(ang)), (90, 90, 90))
            for ang, d in zip(env.theta + env.angles_rayons, env.lidar_obs):
                fin = self._px(i, lx + d * np.cos(ang), ly + d * np.sin(ang))
                pygame.draw.line(self.ecran, RAYON_LIDAR, self._px(i, lx, ly), fin, 1)
            # zone aveugle du LiDAR
            pygame.draw.circle(self.ecran, (170, 170, 170), self._px(i, lx, ly),
                               int(LIDAR_MIN * PX_PAR_M), 1)

            rc = max(3, int(RAYON_CANETTE * PX_PAR_M))
            canettes = getattr(env, "affichage_canettes", None)
            if canettes is None:
                # mode entraînement : obstacles en bleu, cible en rouge
                for b in env.bleues:
                    pygame.draw.circle(self.ecran, BLEUE, self._px(i, *b), rc)
                pygame.draw.circle(self.ecran, CIBLE, self._px(i, *env.target), rc)
            else:
                # mode mission : grises tant qu'elles ne sont pas identifiées, puis leur vraie couleur
                for pos, couleur in canettes:
                    pygame.draw.circle(self.ecran, COULEURS_CANETTE[couleur], self._px(i, *pos), rc)
                    pygame.draw.circle(self.ecran, MUR, self._px(i, *pos), rc, 1)

            # zone de lecture couleur autour de la cible actuelle
            if env.target is not None:
                pygame.draw.circle(self.ecran, CIBLE, self._px(i, *env.target),
                                   int(DIST_LECTURE * PX_PAR_M), 1)

            # trajet parcouru
            if len(traces[i]) > 1:
                pts = [self._px(i, x, y) for x, y in traces[i]]
                pygame.draw.lines(self.ecran, TRACE, False, pts, 2)

            # robot : châssis rond + 2 bras + trait blanc vers l'avant
            centre = self._px(i, env.x, env.y)
            pygame.draw.circle(self.ecran, ROBOT, centre, int(RAYON_CHASSIS * PX_PAR_M))
            for pivot, bout in env.bras():
                pygame.draw.line(self.ecran, (30, 30, 30), self._px(i, *pivot), self._px(i, *bout),
                                 max(2, int(EPAISSEUR_BRAS * PX_PAR_M)))
            nez = self._px(i, env.x + RAYON_CHASSIS * np.cos(env.theta),
                           env.y + RAYON_CHASSIS * np.sin(env.theta))
            pygame.draw.line(self.ecran, (255, 255, 255), centre, nez, 2)

            self.ecran.set_clip(None)
            self.ecran.blit(self.petite.render(f"#{i}  {env.steps} pas", True, MUR), (ox + 6, oy + 4))
        pygame.display.flip()

    def fermer(self):
        pygame.quit()


def jouer_manche(viewer, envs, model, graines, ligne1, fps=60):
    """Joue une partie dans chaque arène en même temps. Renvoie le nb de réussites,
    ou None si la fenêtre a été fermée. model=None -> actions au hasard."""
    obs = [env.reset(seed=int(g))[0] for env, g in zip(envs, graines)]
    traces = [[(env.x, env.y)] for env in envs]
    etats = ["en_cours"] * len(envs)

    while "en_cours" in etats:
        if not viewer.evenements():
            return None
        for i, env in enumerate(envs):
            if etats[i] != "en_cours":
                continue
            if model is None:
                action = env.action_space.sample()
            else:
                action, _ = model.predict(obs[i], deterministic=True)
            obs[i], _, terminated, truncated, info = env.step(action)
            traces[i].append((env.x, env.y))
            if terminated or truncated:
                etats[i] = "gagne" if info.get("issue") == "gagne" else "perdu"
        reussites = etats.count("gagne")
        viewer.dessiner(envs, traces, etats, ligne1,
                        f"réussites : {reussites}/{len(envs)}   (Échap = quitter)")
        viewer.horloge.tick(fps)

    # petite pause pour voir le résultat
    for _ in range(fps):
        if not viewer.evenements():
            return None
        viewer.horloge.tick(fps)
    return etats.count("gagne")
