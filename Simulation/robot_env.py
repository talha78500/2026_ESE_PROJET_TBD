"""Environnement v2 : approcher une canette cible en évitant les canettes bleues.

Nouveautés par rapport à robot_env_v1.py :
- la cible est une vraie canette (un disque), il faut s'arrêter DEVANT et bien aligné ;
- 0 à N_BLEUES_MAX canettes bleues = obstacles (les toucher = perdu) ;
- un LiDAR simulé (N_RAYONS rayons autour du robot) est ajouté à l'observation.
"""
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
DIST_MIN_DEPART = 0.30  # distance mini robot-cible au départ (m)

# --- Géométrie du robot (repère robot : x vers l'avant, y vers la gauche, origine = axe des roues) ---
# ✅ = mesuré dans Onshape ; ❓ = estimé sur la photo, À MESURER
RAYON_CHASSIS = 0.0625  # ✅ châssis rond Ø12,5 cm, roues + LiDAR au centre
LONGUEUR_BRAS = 0.083   # ✅ pivot (axe du servo) -> bout du bras : 8,27 cm
PIVOT_X = 0.188 - RAYON_CHASSIS - LONGUEUR_BRAS  # ✅ déduit : 18,8 cm de long bras déployés -> ~4,3 cm
PIVOT_Y = 0.045         # ❓ écart latéral de chaque pivot par rapport à l'axe du robot
EPAISSEUR_BRAS = 0.010  # ❓
# Les bras : 0° = vers l'avant (parallèles, position de trajet) ; jusqu'à +90° = ouverts sur le côté
ANGLE_BRAS_APPROCHE = np.deg2rad(45)  # ❓ ouverture en V près de la cible (choix de stratégie)
DIST_OUVERTURE = 0.35   # la machine à états ouvre les bras quand la cible est à moins de 35 cm
RAYON_ROBOT = np.hypot(PIVOT_X + LONGUEUR_BRAS, PIVOT_Y)   # portée max (bras fermés)
RAYON_CANETTE = 0.029   # canette 33 cl « longue » (sleek) : diamètre ~5,8 cm ❓ à mesurer

# --- Réussite : la canette est entre les bras, devant le capteur couleur (sous les pinces) ---
# Simplification : la cible ne « cogne » que le châssis (pas les bras, pas de poussée) -> Gazebo plus tard
PORTEE_CAPTEUR = 0.025  # ❓ distance max canette <-> avant du châssis pour lire la couleur
TOL_LATERALE = 0.02     # ❓ décalage latéral max pour que les pinces l'attrapent
DIST_LECTURE = RAYON_CHASSIS + RAYON_CANETTE + PORTEE_CAPTEUR  # centre à centre (m)
PORTEE_AVANT = 0.30     # ❓ portée du capteur de proximité avant (APDS-9960 ou ToF) prise en compte
# Après avoir lu une bleue, la machine à états recule (bras ouverts) jusqu'à ce que la canette
# soit sortie des bras, puis referme : la canette est alors à cette distance du centre.
DIST_APRES_RECUL = PIVOT_X + LONGUEUR_BRAS + RAYON_CANETTE + 0.02   # ≈ 17,5 cm
RAYON_CIBLE = DIST_LECTURE  # gardé pour compatibilité avec l'ancien code

# --- Autres canettes = obstacles (bleues identifiées OU grises pas encore visitées) ---
# Le cerveau ne connaît pas les couleurs : il va vers la cible et évite tout le reste.
N_BLEUES_MAX = 6
ESPACEMENT = 0.25       # distance mini entre deux objets au départ (m)
P_BLEUE_SUR_CHEMIN = 0.5  # proba de mettre une canette pile entre robot et cible
P_DEPART_COLLE = 0.3    # proba de démarrer collé devant une canette (= juste après avoir lu une bleue)

# --- LiDAR simulé : modèle YDLIDAR X2 ---
# ✅ = vu dans le code de l'équipe (Informatics/app/lidar_app.c)
# ❓ = de mémoire, À VÉRIFIER dans la datasheet X2
LIDAR_HZ = 5            # ✅ tours par seconde (réglable 4..10 Hz)
LIDAR_POINTS = 600      # ✅ points max par tour (≈ 3000 pts/s ÷ 5 Hz ❓)
LIDAR_MIN = 0.12        # ❓ portée mini : en dessous, la mesure est invalide (zone aveugle)
LIDAR_BRUIT = 0.02      # ❓ bruit : écart-type = 2 % de la distance
LIDAR_P_INVALIDE = 0.05 # ✅ il existe des points à 0 ; proportion ❓
LIDAR_POSITION = (0.0, 0.0)  # ✅ au centre du cercle du châssis ; il voit bien les canettes (m, repère robot)
N_RAYONS = 16           # secteurs donnés à l'IA (min de chaque secteur), un tous les 22,5°
LIDAR_MAX = 2.0         # portée max prise en compte par l'IA (m) ; le X2 va plus loin
PAS_PAR_TOUR = max(1, round(1 / (LIDAR_HZ * DT)))  # le LiDAR n'est à jour que tous les N pas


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
            5: (-V_LENTE, -V_LENTE),  # recule (pour se dégager d'une bleue qu'on vient de lire)
        }
        self.action_space = spaces.Discrete(len(self.roues))

        # angle du MILIEU de chaque secteur, relatif à l'avant du robot (0 = devant)
        self.angles_rayons = -np.pi + (np.arange(N_RAYONS) + 0.5) * (2 * np.pi / N_RAYONS)

        # observation = [distance cible, angle cible, capteur avant, bras ouverts (0/1), rayon 0..15]
        diag = np.sqrt(self.space[0] ** 2 + self.space[1] ** 2)
        low = np.concatenate([[0.0, -np.pi, 0.0, 0.0], np.zeros(N_RAYONS)])
        high = np.concatenate([[diag, np.pi, PORTEE_AVANT, 1.0], np.full(N_RAYONS, LIDAR_MAX)])
        self.observation_space = spaces.Box(low=low.astype(np.float32),
                                            high=high.astype(np.float32),
                                            dtype=np.float32)

    # ---------- outils internes ----------
    def _tirer_point(self):
        """Point au hasard dans l'arène, à MARGE des murs."""
        x = self.np_random.uniform(MARGE, self.space[0] - MARGE)
        y = self.np_random.uniform(MARGE, self.space[1] - MARGE)
        return np.array([x, y])

    def _pos(self):
        return np.array([self.x, self.y])

    def _distance(self):
        return np.hypot(self.target[0] - self.x, self.target[1] - self.y)

    def _angle_cible(self):
        dx, dy = self.target[0] - self.x, self.target[1] - self.y
        return ramener_angle(np.arctan2(dy, dx) - self.theta)

    def _place_libre(self, p, objets):
        return all(np.linalg.norm(p - o) >= ESPACEMENT for o in objets)

    # ---------- géométrie : châssis rond + 2 bras ----------
    def angle_bras(self):
        """Décidé par la machine à états (pas par l'IA) : bras ouverts près de la cible."""
        forces = getattr(self, "bras_forces", None)     # la mission peut imposer l'angle (ex. pendant un recul)
        if forces is not None:
            return forces
        if getattr(self, "target", None) is None:
            return 0.0
        return ANGLE_BRAS_APPROCHE if self._distance() < DIST_OUVERTURE else 0.0

    def _vers_monde(self, local):
        c, s = np.cos(self.theta), np.sin(self.theta)
        return np.asarray(local) @ np.array([[c, s], [-s, c]]) + self._pos()

    def _vers_robot(self, points):
        c, s = np.cos(self.theta), np.sin(self.theta)
        rel = np.asarray(points) - self._pos()
        return np.stack([c * rel[..., 0] + s * rel[..., 1],
                         -s * rel[..., 0] + c * rel[..., 1]], axis=-1)

    def bras(self):
        """Les 2 bras (pivot, bout), dans le repère de l'arène."""
        a = self.angle_bras()
        segs = []
        for cote in (+1, -1):                        # +1 = gauche, -1 = droite
            pivot = np.array([PIVOT_X, cote * PIVOT_Y])
            bout = pivot + LONGUEUR_BRAS * np.array([np.cos(a), cote * np.sin(a)])
            segs.append((self._vers_monde(pivot), self._vers_monde(bout)))
        return segs

    @staticmethod
    def _dist_segment(points, a, b):
        """Distance de chaque point au segment [a, b]."""
        ab = b - a
        t = np.clip(((points - a) @ ab) / (ab @ ab), 0.0, 1.0)
        return np.linalg.norm(points - (a + t[:, None] * ab), axis=1)

    def _touche_mur(self):
        p = self._pos()
        if (p - RAYON_CHASSIS < 0).any() or p[0] + RAYON_CHASSIS > self.space[0] \
                or p[1] + RAYON_CHASSIS > self.space[1]:
            return True
        for _, bout in self.bras():
            if (bout < 0).any() or bout[0] > self.space[0] or bout[1] > self.space[1]:
                return True
        return False

    def _touche_canette(self):
        """Obstacles : contact avec le châssis OU un bras. Cible : seulement le châssis."""
        if len(self.bleues):
            if np.any(np.linalg.norm(self.bleues - self._pos(), axis=1) < RAYON_CHASSIS + RAYON_CANETTE):
                return True
            for a, b in self.bras():
                if np.any(self._dist_segment(self.bleues, a, b) < EPAISSEUR_BRAS / 2 + RAYON_CANETTE):
                    return True
        return self._distance() < RAYON_CHASSIS + RAYON_CANETTE

    def cible_dans_la_pince(self):
        """Canette devant le capteur couleur, bien centrée entre les bras."""
        x, y = self._vers_robot(self.target)
        return 0 < x < DIST_LECTURE and abs(y) < TOL_LATERALE

    def _position_lidar(self):
        ox, oy = LIDAR_POSITION
        c, s = np.cos(self.theta), np.sin(self.theta)
        return np.array([self.x + c * ox - s * oy, self.y + s * ox + c * oy])

    def _lancer_rayons(self, angles_relatifs):
        """Lancer de rayons idéal : distance au 1er obstacle (mur ou canette) pour chaque angle."""
        p = self._position_lidar()
        a = self.theta + angles_relatifs
        d = np.stack([np.cos(a), np.sin(a)], axis=1)             # (N, 2) directions

        # murs : quand le rayon atteint x=0, x=W, y=0 ou y=H
        with np.errstate(divide="ignore", invalid="ignore"):
            tx = np.where(d[:, 0] > 0, (self.space[0] - p[0]) / d[:, 0],
                          np.where(d[:, 0] < 0, -p[0] / d[:, 0], np.inf))
            ty = np.where(d[:, 1] > 0, (self.space[1] - p[1]) / d[:, 1],
                          np.where(d[:, 1] < 0, -p[1] / d[:, 1], np.inf))
        t = np.minimum(tx, ty)

        # canettes : intersection rayon / cercle (équation du 2nd degré)
        centres = np.vstack([self.bleues, self.target[None, :]])  # (M, 2)
        oc = p - centres                                          # (M, 2)
        b = d @ oc.T                                              # (N, M)
        c = np.sum(oc ** 2, axis=1) - RAYON_CANETTE ** 2          # (M,)
        disc = b ** 2 - c
        with np.errstate(invalid="ignore"):
            tc = -b - np.sqrt(disc)
        tc = np.where((disc >= 0) & (tc > 0), tc, np.inf)
        return np.minimum(t, tc.min(axis=1))

    def _tour_lidar(self):
        """Un tour du X2, traité comme le fera le STM32 :
        600 points -> défauts (bruit, invalides, zone aveugle) -> min par secteur."""
        # 1. les 600 angles du tour (le X2 ne commence pas toujours au même angle)
        decalage = self.np_random.uniform(0, 2 * np.pi / LIDAR_POINTS)
        angles = -np.pi + decalage + np.arange(LIDAR_POINTS) * (2 * np.pi / LIDAR_POINTS)
        d = self._lancer_rayons(angles)

        # 2. défauts du capteur réel
        d = d * (1 + self.np_random.normal(0, LIDAR_BRUIT, LIDAR_POINTS))
        valide = (d >= LIDAR_MIN) & (self.np_random.random(LIDAR_POINTS) > LIDAR_P_INVALIDE)

        # 3. regroupement en N_RAYONS secteurs : distance mini des points valides
        secteur = ((angles + np.pi) // (2 * np.pi / N_RAYONS)).astype(int) % N_RAYONS
        resultat = np.full(N_RAYONS, LIDAR_MAX)
        np.minimum.at(resultat, secteur[valide], d[valide])   # secteur sans point valide -> LIDAR_MAX
        self.lidar_points = (angles, d, valide)                # gardé pour l'affichage
        return np.clip(resultat, 0.0, LIDAR_MAX)

    def _get_obs(self):
        # le LiDAR ne tourne qu'à LIDAR_HZ : entre deux tours, l'IA revoit la même image
        if self.steps % PAS_PAR_TOUR == 0:
            self.lidar_obs = self._tour_lidar()
        bras_ouverts = 1.0 if self.angle_bras() > 0 else 0.0
        return np.concatenate([[self._distance(), self._angle_cible(), self._capteur_avant(), bras_ouverts],
                               self.lidar_obs]).astype(np.float32)

    def _capteur_avant(self):
        """Capteur de proximité à l'avant du châssis (APDS-9960 / ToF) : voit ce qui est
        entre les bras, là où le LiDAR est aveugle. 3 rayons (-10°, 0°, +10°), distance mini."""
        d = self._lancer_rayons(np.deg2rad([-10.0, 0.0, 10.0])) - RAYON_CHASSIS
        return float(np.clip(d.min(), 0.0, PORTEE_AVANT))

    # ---------- API Gymnasium ----------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        self.x, self.y = self._tirer_point()
        self.theta = self.np_random.uniform(-np.pi, np.pi)

        # la cible ne doit pas tomber sur le robot
        self.target = self._tirer_point()
        while self._distance() < DIST_MIN_DEPART:
            self.target = self._tirer_point()

        # canettes bleues
        objets = [self._pos(), self.target]
        bleues = []
        if self.np_random.random() < P_DEPART_COLLE:
            # canette juste devant les bras : comme en mission après avoir lu une bleue PUIS reculé
            d_devant = DIST_APRES_RECUL
            devant = self._pos() + d_devant * np.array([np.cos(self.theta), np.sin(self.theta)])
            dans_arene = (MARGE / 2 <= devant[0] <= self.space[0] - MARGE / 2
                          and MARGE / 2 <= devant[1] <= self.space[1] - MARGE / 2)
            if dans_arene and np.linalg.norm(devant - self.target) >= ESPACEMENT:
                bleues.append(devant)
                objets.append(devant)
        n = len(bleues) + self.np_random.integers(0, N_BLEUES_MAX + 1)
        if n > 0 and self._distance() > 0.5 and self.np_random.random() < P_BLEUE_SUR_CHEMIN:
            # une bleue au milieu du chemin, un peu décalée : il FAUT la contourner
            milieu = (self._pos() + self.target) / 2 + self.np_random.normal(0, 0.03, 2)
            if self._place_libre(milieu, objets):
                bleues.append(milieu)
                objets.append(milieu)
        essais = 0
        while len(bleues) < n and essais < 100:
            p = self._tirer_point()
            if self._place_libre(p, objets):
                bleues.append(p)
                objets.append(p)
            essais += 1
        self.bleues = np.array(bleues).reshape(-1, 2)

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
        terminated, issue = False, None
        if self.cible_dans_la_pince():
            reward += 10
            terminated, issue = True, "gagne"
        elif self._touche_canette():
            reward -= 10
            terminated, issue = True, "canette"
        elif self._touche_mur():
            reward -= 10
            terminated, issue = True, "mur"
        truncated = self.steps >= self.max_steps
        if truncated and issue is None:
            issue = "temps"

        return self._get_obs(), float(reward), terminated, truncated, {"issue": issue}
