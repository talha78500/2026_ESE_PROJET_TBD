"""Exporte le cerveau entraîné (ppo_robot.zip) en ONNX pour STM32Cube.AI (X-CUBE-AI).

On n'exporte QUE l'acteur (la politique) : observation (20 valeurs) -> 6 scores (logits).
Sur le STM32, l'action choisie = l'indice du plus grand score (argmax), exactement
comme model.predict(obs, deterministic=True). Le critique reste sur le PC.

Puis on VÉRIFIE que le fichier ONNX donne les mêmes actions que le modèle Python
sur des milliers d'observations réelles tirées de la simulation.
"""
import numpy as np
import torch
import onnxruntime as ort
from stable_baselines3 import PPO

from robot_env import RobotEnv

FICHIER = "robot_policy.onnx"


class Acteur(torch.nn.Module):
    """Juste la partie « décision » du réseau PPO."""
    def __init__(self, policy):
        super().__init__()
        self.extracteur = policy.mlp_extractor.policy_net   # couches cachées (64 -> 64, tanh)
        self.sortie = policy.action_net                     # 64 -> 6 scores

    def forward(self, obs):
        return self.sortie(self.extracteur(obs))


model = PPO.load("ppo_robot", device="cpu")
acteur = Acteur(model.policy).eval()
n_obs = model.observation_space.shape[0]

# --- taille du réseau ---
n_poids = sum(p.numel() for p in acteur.parameters())
print("Architecture :", acteur)
print(f"Poids : {n_poids}  ->  {n_poids * 4 / 1024:.1f} Ko en float32, ~{n_poids / 1024:.1f} Ko en int8")

# --- export ---
exemple = torch.zeros(1, n_obs)
torch.onnx.export(acteur, exemple, FICHIER, input_names=["observation"],
                  output_names=["scores"], opset_version=13, dynamo=False)
print("Exporté :", FICHIER)

# --- vérification sur de vraies observations de la simulation ---
env = RobotEnv()
observations = []
obs, _ = env.reset(seed=0)
while len(observations) < 5000:
    observations.append(obs)
    action, _ = model.predict(obs, deterministic=True)
    obs, _, te, tr, _ = env.step(action)
    if te or tr:
        obs, _ = env.reset()
observations = np.array(observations, dtype=np.float32)

session = ort.InferenceSession(FICHIER)
# le modèle attend 1 observation à la fois (comme sur le STM32) -> on boucle
scores_onnx = np.vstack([session.run(None, {"observation": o[None, :]})[0] for o in observations])
actions_onnx = scores_onnx.argmax(axis=1)
actions_sb3, _ = model.predict(observations, deterministic=True)
with torch.no_grad():
    ecart = np.abs(acteur(torch.from_numpy(observations)).numpy() - scores_onnx).max()

print(f"Actions identiques ONNX / Python : {(actions_onnx == actions_sb3).mean() * 100:.2f} % "
      f"sur {len(observations)} observations | écart max des scores : {ecart:.2e}")

# un jeu de test pour comparer plus tard avec le STM32 (mêmes entrées -> mêmes sorties ?)
np.savetxt("test_vecteurs_obs.csv", observations[:20], delimiter=",", fmt="%.6f")
np.savetxt("test_vecteurs_actions.csv", actions_sb3[:20], delimiter=",", fmt="%d")
print("Vecteurs de test : test_vecteurs_obs.csv / test_vecteurs_actions.csv (20 cas)")
