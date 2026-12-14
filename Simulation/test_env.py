from gymnasium.utils.env_checker import check_env
from robot_env import RobotEnv

env = RobotEnv()
check_env(env)
print("check_env OK")

obs, info = env.reset(seed=0)
for i in range(200):
    action = env.action_space.sample()
    obs, reward, terminated, truncated, info = env.step(action)
    print(f"{i:3d} a={action} x={env.x:.2f} y={env.y:.2f} "
          f"dist={obs[0]:.2f} angle={obs[1]:+.2f} r={reward:+.3f}")
    if terminated or truncated:
        print("--- fin de partie ---")
        obs, info = env.reset()