"""Entraînement PPO qu'on regarde en direct.

Boucle : on entraîne PAS_PAR_MANCHE pas (fenêtre figée sur « entraînement… »),
puis on montre les 8 robots jouer les MÊMES 8 scénarios -> on voit le progrès.
Échap ou fermer la fenêtre = arrêt propre (le modèle est sauvegardé).
"""
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.env_util import make_vec_env

from robot_env import RobotEnv, SPACE
from viewer import Viewer, jouer_manche

N_ENVS_ENTRAINEMENT = 8     # simulations en parallèle pour apprendre
N_ROBOTS_AFFICHES = 8       # arènes affichées
PAS_PAR_MANCHE = 16_384     # entraînement entre deux démos (= 1 collecte PPO : 2048 pas x 8 envs)
N_MANCHES = 30              # 30 x 16 384 ≈ 500 000 pas au total
GRAINES_DEMO = range(100, 100 + N_ROBOTS_AFFICHES)  # toujours les mêmes scénarios
FPS = 90                    # vitesse de l'animation


class GarderFenetreVivante(BaseCallback):
    """Pendant model.learn(), traite les événements pygame de temps en temps."""
    def __init__(self, viewer, titre):
        super().__init__()
        self.viewer, self.titre = viewer, titre

    def _on_step(self):
        if self.n_calls % 100 == 0:
            if not self.viewer.evenements():
                return False              # fenêtre fermée -> on arrête learn()
            self.viewer.bandeau(self.titre, f"{self.num_timesteps} pas d'entraînement au total…")
            import pygame
            pygame.display.flip()
        return True


def main():
    env_train = make_vec_env(RobotEnv, n_envs=N_ENVS_ENTRAINEMENT, seed=0)
    model = PPO("MlpPolicy", env_train, verbose=0)

    envs_demo = [RobotEnv() for _ in range(N_ROBOTS_AFFICHES)]
    viewer = Viewer(N_ROBOTS_AFFICHES, colonnes=4, space=SPACE)

    for manche in range(N_MANCHES + 1):
        # 1. démonstration (manche 0 = cerveau pas encore entraîné)
        titre = f"Manche {manche}/{N_MANCHES} - après {model.num_timesteps} pas d'entraînement"
        res = jouer_manche(viewer, envs_demo, model, GRAINES_DEMO, titre, fps=FPS)
        if res is None:
            break
        print(f"manche {manche:2d} | {model.num_timesteps:7d} pas | réussites {res}/{N_ROBOTS_AFFICHES}", flush=True)

        # 2. entraînement
        if manche < N_MANCHES:
            cb = GarderFenetreVivante(viewer, f"Entraînement de la manche {manche + 1}…")
            model.learn(PAS_PAR_MANCHE, reset_num_timesteps=False, callback=cb)
            if not cb.viewer.evenements():
                break

    model.save("ppo_robot")
    print("Modèle sauvegardé dans ppo_robot.zip")
    viewer.fermer()


if __name__ == "__main__":
    main()
