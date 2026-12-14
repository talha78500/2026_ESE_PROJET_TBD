"""Regarder le cerveau déjà entraîné (ppo_robot.zip) sur des scénarios au hasard."""
import numpy as np
from stable_baselines3 import PPO

from robot_env import RobotEnv, SPACE
from viewer import Viewer, jouer_manche

N = 8
model = PPO.load("ppo_robot")
envs = [RobotEnv() for _ in range(N)]
viewer = Viewer(N, colonnes=4, space=SPACE)
rng = np.random.default_rng()

total, manches = 0, 0
while True:
    graines = rng.integers(0, 1_000_000, N)
    res = jouer_manche(viewer, envs, model, graines,
                       f"Cerveau entraîné - moyenne : {total}/{manches * N}")
    if res is None:
        break
    total += res
    manches += 1
viewer.fermer()
