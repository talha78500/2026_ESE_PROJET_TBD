# 5. TIMING DIAGRAM pour voir si on respecte les contraintes

Deux vues :
- **A** : chronogramme **WaveDrom** d'une mesure ToF anti-chute (du capteur jusqu'à l'arrêt des moteurs) → `05_TIMING_DIAGRAM.json`.
- **B** : les **périodes** de toutes les acquisitions sur 300 ms (Mermaid `gantt`, s'affiche sur GitHub).
- **C** : la **liste des contraintes** à vérifier, avec les chiffres tirés du code.

Code couleur : 🟩 EXISTANT (chiffre lu dans le code) · 🟦 PRÉVU / estimé · 🟥 À DÉCIDER (TODO).

---

## A. Une mesure ToF anti-chute (🟦 PRÉVU)

Comment l'afficher : ouvre <https://wavedrom.com/editor.html> et colle le contenu de `05_TIMING_DIAGRAM.json`,
ou installe l'extension VS Code « WaveDrom » (bloc `wavedrom` ci-dessous).

```wavedrom
{ "head": { "text": "TIMING DIAGRAM - une mesure ToF anti-chute (PREVU, pas a l'echelle)" },
  "signal": [
    { "name": "ToF 1 : mesure en cours", "wave": "3.......3.......", "data": ["mesure n (~33 ms ?)", "mesure n+1"] },
    { "name": "ToF 1 : GPIO1 / INT (PB10)", "wave": "1.......0..1....", "node": "........a......." },
    { "name": "ISR EXTI PB10", "wave": "0.......10......" },
    {},
    { "name": "I2C1 (bus partage)", "wave": "z........=.=z...", "data": ["lire 0x1E, 2 o (~0,5 ms ?)", "0x0B<-1"] },
    { "name": "ISR I2C1 (Rx complet)", "wave": "0.........10...." },
    { "name": "tof task (BSP)", "wave": "0........2..0...", "data": ["lit + efface + push"] },
    {},
    { "name": "app_queue (nb evenements)", "wave": "=...........==..", "data": ["0", "1", "0"] },
    { "name": "APP task (objet actif)", "wave": "0............40.", "data": ["traite"] },
    { "name": "Moteurs (si vide)", "wave": "3.............5.", "data": ["roulent", "stop"], "node": "..............b." }
  ],
  "edge": ["a~>b latence anti-chute = ? (TODO : a mesurer)"],
  "config": { "hscale": 2 } }
```

Ordre des événements (même chaîne que `04_Active_object_example.md`, partie B) :
1. le ToF finit sa mesure → GPIO1 passe à 0 ;
2. l'ISR EXTI notifie la tâche BSP (`vTaskNotifyGiveFromISR`) ;
3. la tâche BSP lance la lecture I2C en interruption et dort ; l'ISR I2C la réveille ;
4. elle efface l'interruption du capteur (GPIO1 remonte) et pousse `EV_TOF_DISTANCE` dans `app_queue` ;
5. l'APP task se réveille, décide, et coupe les moteurs si vide.

---

## B. Périodes des acquisitions (vue d'ensemble, 0 → 300 ms)

```mermaid
gantt
    title Périodes d'acquisition et de contrôle (ms)
    dateFormat x
    axisFormat %L ms

    section RobotTask (🟩 5 ms)
    cycle 1 :done, 0, 5
    cycle 2 :done, 5, 10
    cycle 3 :done, 10, 15
    ... toutes les 5 ms jusqu'à 300 :done, 15, 300

    section ToF 1 et 2 (🟦 ~33 ms ?)
    mesure 1 :active, 0, 33
    mesure 2 :active, 33, 66
    mesure 3 :active, 66, 99
    mesure 4 :active, 99, 132
    mesure 5 :active, 132, 165
    mesure 6 :active, 165, 198
    mesure 7 :active, 198, 231
    mesure 8 :active, 231, 264
    mesure 9 :active, 264, 297

    section Couleur APDS-9960 (🟩 103 ms)
    intégration 1 : 0, 103
    intégration 2 : 103, 206
    intégration 3 : 206, 309

    section LiDAR (🟦 6 Hz, voir D)
    tour 1 (167 ms) :crit, 0, 167
    tour 2 :crit, 167, 334

    section Lecture DMA LiDAR (🟩 limite 89 ms)
    lire avant écrasement :crit, 0, 89
    lire avant écrasement :crit, 89, 178
    lire avant écrasement :crit, 178, 267
```

Hors échelle (trop lents pour le graphe) : jauge BQ27220 toutes les 1 à 2 s (`battery.h`),
chargeur BQ25896 toutes les 1 à 3 s (`power.h`), appui long SW2 = 2 s (`power.c`).

---

## C. Contraintes à vérifier

| # | Contrainte | Chiffres (source) | Calcul | Verdict |
|---|---|---|---|---|
| 1 | **Latence anti-chute** : le robot doit s'arrêter avant de tomber | mesure ToF ~33 ms ? (budget par défaut du VL53L0X, à mesurer) · lecture I2C ~0,5 ms ? · `MOVE_BRAKE_SETTLE_MS` = 120 ms (🟩 `motor.c`) · vitesse max du robot = ? | distance parcourue ≈ v_max × (33 + 0,5 + traitement + freinage) ms | 🟥 **TODO** : mesurer v_max et la distance capteur → bord |
| 2 | **Débordement DMA LiDAR** | USART1 115200 bauds (🟩 `main.c`) → ~11 520 o/s · buffer DMA 1024 o (🟩 `bsp_lidar.c`) pire cas 1024 / 11 520 ≈ **89 ms** ; débit réel ≈ 6 à 7 ko/s (3000 points/s, voir D) → ≈ **150 ms** | 🟩 OK si `bsp_lidar_process()` est appelé dans `RobotTask` (5 ms). À garder en tête si la tâche est bloquée longtemps |
| 3 | **Débordement console UART** | USART2 115200 bauds · `s_buf` 128 o (🟩 `uart_console.h`) | 128 / 11 520 ≈ **11 ms** | 🟩 OK : `shell_process()` toutes les 5 ms |
| 4 | **Charge du bus I2C1** (2 ToF + couleur sur le même bus) | 2 ToF × ~30 mesures/s × (lecture 2 o + écriture effacement) · APDS toutes les 103 ms · vitesse I2C = ? (`Timing 0x40B285C2`, 100 kHz ?) | ≈ 2 × 30 × ~1 ms ≈ **6 %** du bus à 100 kHz (estimation) | 🟦 OK a priori, à **mesurer à l'oscillo** |
| 5 | **Mesure couleur** : robot arrêté pendant la mesure | 103 ms / mesure (🟩 `apds9960.c`) · 1 mesure jetée + 5 votes valides, max 15 essais (🟩 `target.h`) | min 6 × 103 ≈ **0,62 s**, max 16 × 103 ≈ **1,65 s** | 🟦 À valider par l'équipe (temps total d'un match ?) |
| 6 | **Boucle moteur** | `motor_update()` toutes les 5 ms (🟩 `app_freertos.c`) · renfort couple après 50 ms · rampe 150 ms | 50 ms = 10 cycles, 150 ms = 30 cycles | 🟩 OK |
| 7 | **Fraîcheur détection canettes LiDAR** | un résultat expire 500 ms après le tour (🟩 `lidar_cans.h`) | à 6 Hz : 500 / 167 ≈ **3 tours** | 🟦 OK à 6 Hz (voir D) |
| 8 | **Durée max d'un cycle de `RobotTask`** | `printf` bloquant sur UART (`HAL_UART_Transmit`, `HAL_MAX_DELAY`) | 1 ligne de 80 caractères ≈ 7 ms à 115200 | 🟥 **Risque** : un `printf` dépasse déjà la période de 5 ms |

**TODO pour compléter ce diagramme :**
- Fréquence LiDAR : **6 Hz choisi** (voir D) ; reste à trouver le rapport cyclique PWM qui la donne.
- Budget de temps (timing budget) des ToF : à fixer (`VL53L0X_SetMeasurementTimingBudget`) puis mesurer.
- Vitesse I2C réelle de I2C1 et I2C3 (vérifier dans CubeMX).
- Vitesse max du robot et distance capteur ToF → bord de table.
- Priorités et périodes des tâches FreeRTOS (cahier des charges : « à détailler »).

---

## D. Pourquoi le LiDAR tourne à 6 Hz (et pas 5 ou 8)

Le YDLIDAR X2 a **deux fréquences différentes** :
- **ranging frequency = 3000 Hz** : le laser fait 3000 mesures de distance par seconde. C'est **fixe**.
- **scan frequency = 5 à 8 Hz** : le nombre de **tours par seconde** de la tête. On la règle avec le PWM du moteur
  (broche M_CTRL, 10 kHz, rapport cyclique de 50 à 100 %).

Comme le nombre de mesures par seconde est fixe, **tourner plus vite = moins de points par tour** :

> points par tour = 3000 / f_scan  ·  résolution = 360° / points par tour

| f_scan | Points / tour | Résolution | Durée d'un tour | Points sur une canette à 1 m (≈ 3,8°) |
|---|---|---|---|---|
| 5 Hz | 600 | 0,60° | 200 ms | ≈ 6 |
| **6 Hz** ✅ | **500** | **0,72°** | **167 ms** | **≈ 5** |
| 8 Hz | 375 | 0,96° | 125 ms | ≈ 4 |

C'est un **compromis** entre deux besoins qui tirent en sens opposé :
1. **Voir les canettes** (il faut des points dessus) → on voudrait tourner lentement.
   À 6 Hz, une canette de 66 mm reçoit encore ≈ 10 points à 0,5 m et ≈ 5 points à 1 m,
   assez pour que `lidar_cans.c` forme un groupe. À 8 Hz on descend à ≈ 4 points à 1 m.
2. **Avoir une carte fraîche** (le robot bouge) → on voudrait tourner vite.
   À 6 Hz, un tour dure 167 ms ; le résultat de `lidar_cans` expire au bout de 500 ms, donc on a **3 tours** pour le confirmer
   (seulement 2,5 à 5 Hz).
3. **Marge de réglage** : 6 Hz est au milieu de la plage 5–8 Hz. Si la vitesse du moteur varie un peu
   (batterie qui baisse, frottement), on reste dans la plage autorisée par le LiDAR des deux côtés.

Conséquence sur l'UART : le débit vient des 3000 points/s (pas de la vitesse de rotation) :
3000 × 2 octets = 6000 o/s + en-têtes de paquets (10 octets par paquet) ≈ **6 à 7 ko/s**,
sous le maximum de 11,5 ko/s à 115200 bauds. Le buffer DMA de 1024 o se remplit donc en ≈ **150 ms** (89 ms dans le pire cas).

**À vérifier sur le banc** : quel rapport cyclique donne vraiment 6 Hz (le code `lidar_test.c` démarre à 35 %).
Le LiDAR envoie sa vitesse réelle dans le paquet de début de tour : F = CT[7:1] / 10 Hz (manuel `dev_man.txt`),
on peut donc la mesurer et la réguler.
