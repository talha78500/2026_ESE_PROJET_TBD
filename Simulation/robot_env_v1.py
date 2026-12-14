import numpy as np
import gymnasium as gym
from gymnasium import spaces

# --- Paramètres du robot (modifiables) ---
L = 0.1042          # écartement des roues (m)
DT = 0.1            # pas de temps (s)
SPACE = [3.0, 2.0]  # taille de l'arène [largeur, hauteur] (m)
MAX_STEPS = 500     # durée max d'une partie (pas de DT)
V_RAPIDE = 0.15     # vitesse roue rapide (m/s)
V_LENTE = 0.10      # vitesse roue lente (m/s)
V_PIVOT = 0.15      # vitesse des roues (sens opposés) pour pivoter sur place (m/s)
MARGE = 0.15        # distance mini aux murs au départ (m)
RAYON_CIBLE = 0.05  # cible atteinte sous cette distance (m)
DIST_MIN_DEPART = 0.30  # distance mini robot-cible au départ (m)


def ramener_angle(a):
    """Ramène un angle dans [-pi, pi[."""
    return (a + np.pi) % (2 * np.pi) - np.pi


class RobotEnv(gym.Env):
    def __init__(self):
        self.L = L
        self.space = SPACE
        self.dt = DT
        self.max_steps = MAX_STEPS

        # bouton -> (vitesse roue gauche, vitesse roue droite)
        self.roues = {
            0: (V_RAPIDE, V_RAPIDE),  # tout droit
            1: (V_LENTE, V_RAPIDE),   # avance en tournant à gauche
            2: (V_RAPIDE, V_LENTE),   # avance en tournant à droite
            3: (-V_PIVOT, V_PIVOT),   # pivote sur place à gauche
            4: (V_PIVOT, -V_PIVOT),   # pivote sur place à droite
        }
        self.action_space = spaces.Discrete(len(self.roues))

        diag = np.sqrt(self.space[0] ** 2 + self.space[1] ** 2)
        self.observation_space = spaces.Box(
            low=np.array([0.0, -np.pi], dtype=np.float32),
            high=np.array([diag, np.pi], dtype=np.float32),
            dtype=np.float32,
        )

    # ---------- outils internes ----------
    def _tirer_point(self):
        """Point au hasard dans l'arène, à MARGE des murs."""
        x = self.np_random.uniform(MARGE, self.space[0] - MARGE)
        y = self.np_random.uniform(MARGE, self.space[1] - MARGE)
        return np.array([x, y])

    def _distance(self):
        return np.hypot(self.target[0] - self.x, self.target[1] - self.y)

    def _hors_arene(self):
        return not (0 <= self.x <= self.space[0] and 0 <= self.y <= self.space[1])

    def _get_obs(self):
        dx = self.target[0] - self.x
        dy = self.target[1] - self.y
        dist = np.hypot(dx, dy)
        angle = ramener_angle(np.arctan2(dy, dx) - self.theta)
        return np.array([dist, angle], dtype=np.float32)

    # ---------- API Gymnasium ----------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        self.x, self.y = self._tirer_point()
        self.theta = self.np_random.uniform(-np.pi, np.pi)

        # la cible ne doit pas tomber sur le robot
        self.target = self._tirer_point()
        while self._distance() < DIST_MIN_DEPART:
            self.target = self._tirer_point()

        self.steps = 0
        self.prev_dist = self._distance()
        return self._get_obs(), {}

    def step(self, action):
        # 1. bouton -> vitesses des roues -> (v, w)
        vg, vd = self.roues[int(action)]
        v = (vd + vg) / 2
        w = (vd - vg) / self.L

        # 2. modèle unicycle
        self.x += v * np.cos(self.theta) * self.dt
        self.y += v * np.sin(self.theta) * self.dt
        self.theta = ramener_angle(self.theta + w * self.dt)
        self.steps += 1

        # 3. récompense : se rapprocher rapporte, le temps coûte
        dist = self._distance()
        reward = 10 * (self.prev_dist - dist) - 0.01
        self.prev_dist = dist

        # 4. fin de partie
        terminated = False
        if dist < RAYON_CIBLE:
            reward += 10       # gagné
            terminated = True
        elif self._hors_arene():
            reward -= 10       # sorti / cogné le mur
            terminated = True
        truncated = self.steps >= self.max_steps

        return self._get_obs(), float(reward), terminated, truncated, {}