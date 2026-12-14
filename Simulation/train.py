"""Entraînement sans affichage (plus rapide que train_live.py) + bilan sur 100 parties."""
import sys
from collections import Counter
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from robot_env import RobotEnv

PAS_TOTAL = int(sys.argv[1]) if len(sys.argv) > 1 else 1_000_000

# 8 copies de l'environnement en parallèle (8 scénarios différents en même temps)
env = make_vec_env(RobotEnv, n_envs=8, seed=0)

model = PPO("MlpPolicy", env, verbose=1)
model.learn(total_timesteps=PAS_TOTAL)
model.save("ppo_robot")

    
def evaluer(model, n=100):
    """Joue n parties jamais vues et compte comment elles se terminent."""
    test_env = RobotEnv()
    bilan = Counter()
    for partie in range(n):
        obs, _ = test_env.reset(seed=1000 + partie)
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = test_env.step(action)
            if terminated or truncated:
                bilan[info["issue"]] += 1
                break
    return bilan


bilan = evaluer(model)
print(f"Sur 100 parties : gagné {bilan['gagne']} | canette touchée {bilan['canette']} "
      f"| mur {bilan['mur']} | temps écoulé {bilan['temps']}")
