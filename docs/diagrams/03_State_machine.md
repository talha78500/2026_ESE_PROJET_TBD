# 3. State machine

Ce fichier montre **les machines à états du robot**.
- Partie A : la machine à états **globale** du robot (`app.c`). Elle n'existe pas encore dans le code :
  c'est une **proposition à valider**.
- Parties B à E : les machines à états qui **existent déjà** dans le code (recopiées depuis le code, pas inventées).

Affichage : GitHub et VS Code (extension « Markdown Preview Mermaid Support ») affichent les blocs `mermaid` directement.
Code couleur : 🟩 **EXISTANT** (code qui tourne) · 🟦 **PRÉVU** · 🟥 **À DÉCIDER (TODO)**.

---

## A. Robot complet — `app.c` (🟦 PRÉVU, à valider)

Fonctions reprises du schéma `ref/robot_tri_canettes_architecture_mcu_centre.drawio` :
navigation, odométrie, détection couleur (vote), anti-chute, tri par zone.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> INIT : reset / mise sous tension

    INIT --> EXPLORATION : EV_INIT_OK<br/>(BQ25896, BQ27220, moteurs, capteurs OK)
    INIT --> DEFAUT : EV_INIT_ERREUR

    state "Cycle de tri d'une canette" as CYCLE {
        EXPLORATION --> APPROCHE : EV_CANETTE_VUE<br/>(LiDAR ou ToF)
        APPROCHE --> EXPLORATION : EV_CANETTE_PERDUE
        APPROCHE --> IDENTIFICATION : EV_CANETTE_A_X_COLOR<br/>(x ≤ 50 mm, robot arrêté)
        IDENTIFICATION --> APPROCHE : canette éloignée<br/>(x > 60 mm)
        IDENTIFICATION --> SAISIE : EV_COULEUR(R ou G)
        IDENTIFICATION --> EXPLORATION : EV_COULEUR(?)<br/>(TODO que faire ?)
        SAISIE --> TRANSPORT_ROUGE : couleur = R
        SAISIE --> TRANSPORT_VERT : couleur = G
        TRANSPORT_ROUGE --> DEPOT : EV_ZONE_ATTEINTE
        TRANSPORT_VERT --> DEPOT : EV_ZONE_ATTEINTE
        DEPOT --> EXPLORATION : EV_PINCE_OUVERTE
    }

    CYCLE --> ARRET_URGENCE : EV_VIDE_DETECTE<br/>(ToF anti-chute, seuil ?)
    ARRET_URGENCE --> CYCLE : EV_RECUL_OK
    CYCLE --> BATTERIE_FAIBLE : EV_BATTERIE_FAIBLE<br/>(< 3300 mV ou < 15 %)
    BATTERIE_FAIBLE --> EXTINCTION : TODO retour base ?
    CYCLE --> EXTINCTION : EV_BOUTON_LONG (SW2 > 2 s)
    DEFAUT --> EXTINCTION : EV_BOUTON_LONG
    EXTINCTION --> [*] : ship mode BQ25896

    classDef prevu fill:#DAE8FC,stroke:#6C8EBF
    classDef todo fill:#F8CECC,stroke:#B85450,stroke-dasharray:4 4
    class INIT,EXPLORATION,APPROCHE,IDENTIFICATION,SAISIE,TRANSPORT_ROUGE,TRANSPORT_VERT,DEPOT,EXTINCTION prevu
    class ARRET_URGENCE,BATTERIE_FAIBLE,DEFAUT todo
```

Ce qui vient déjà du code : seuil batterie faible (`battery.h` : < 3300 mV ou < 15 %),
appui long 2 s → ship mode (`power_button_process()`), x_color = 50 mm et hystérésis 10 mm (`target.h`).

**TODO à décider avec l'équipe :**
1. Seuil anti-chute : CLAUDE.md dit « < 5 cm », mais un vide se voit par une distance **plus grande** que le sol. Quel seuil et dans quel sens ?
2. Que fait le robot si la couleur est `?` (égalité ou mesure ratée) ?
3. Comportement en batterie faible (s'arrêter sur place ? finir la canette en cours ?).
4. Comment trouver les zones rouge / verte (odométrie seule ? LiDAR ?).
5. Noms des événements `EV_…` : proposés ici, pas encore dans le code.

---

## B. Ciblage d'une canette — `target.c` (🟩 EXISTANT, testé sur Nucleo-L476)

Fichier : `Informatics/components/TOFF_couleur/app/target.c`. Logique pure (pas de HAL).

```mermaid
stateDiagram-v2
    direction LR
    [*] --> TARGET_SEARCH : target_init()
    TARGET_SEARCH --> TARGET_APPROACH : target_on_profile()<br/>obstacle_find() = true
    TARGET_APPROACH --> TARGET_SEARCH : plus d'obstacle
    TARGET_APPROACH --> TARGET_MEASURE_COLOR : x ≤ 50 mm<br/>/ vote_reset, skip = 1
    TARGET_MEASURE_COLOR --> TARGET_APPROACH : x > 60 mm (hystérésis)
    TARGET_MEASURE_COLOR --> TARGET_SEARCH : plus d'obstacle
    TARGET_MEASURE_COLOR --> TARGET_DONE : target_on_color()<br/>5 votes R/G valides ou 15 essais<br/>/ obstacle_color = R, G ou ?
    TARGET_DONE --> TARGET_SEARCH : target_reset()
```

---

## C. Déplacement en distance / angle — `motor.c` (🟩 EXISTANT, carte G431)

Fichier : `Informatics/app/motor.c`, appelé par `motor_update()` toutes les 5 ms dans `RobotTask`.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> MOVE_IDLE
    MOVE_IDLE --> MOVE_RUN : motor_move_distance_mm()<br/>ou motor_turn_angle_deg()
    MOVE_RUN --> MOVE_RUN : rampe 150 ms, sync PI gauche/droite,<br/>renfort couple si calage > 50 ms
    MOVE_RUN --> MOVE_BRAKE_SETTLE : 2 roues arrivées<br/>ou 1 roue arrivée + 800 ms
    MOVE_RUN --> MOVE_IDLE : sécurité, aucun mouvement 1500 ms<br/>/ stop
    MOVE_BRAKE_SETTLE --> MOVE_IDLE : 120 ms de frein écoulées<br/>/ roue libre
```

---

## D. Alimentation — `power.c` (🟩 EXISTANT, carte G431)

Fichier : `Informatics/app/power.c` (chargeur BQ25896 sur I2C3).

```mermaid
stateDiagram-v2
    direction LR
    [*] --> POWER_STATE_UNINIT
    POWER_STATE_UNINIT --> POWER_STATE_STANDBY : power_init() OK
    POWER_STATE_UNINIT --> POWER_STATE_FAULT : BQ25896 absent
    POWER_STATE_STANDBY --> POWER_STATE_BOOST_5V_ACTIVE : power_enable_5v_boost()
    POWER_STATE_STANDBY --> POWER_STATE_CHARGING : power_enable_charge()
    POWER_STATE_BOOST_5V_ACTIVE --> POWER_STATE_FAULT : power_update()<br/>faute REG0C
    POWER_STATE_CHARGING --> POWER_STATE_FAULT : power_update()<br/>faute REG0C
    POWER_STATE_BOOST_5V_ACTIVE --> [*] : appui SW2 > 2 s<br/>/ power_shutdown() (ship mode)
```

---

## E. Réception LiDAR — `bsp_lidar.c` (🟩 EXISTANT, testé sur Nucleo-L476)

Fichier : `Informatics/components/lidar/STM32_implementation/BSP/bsp_lidar.c` (USART1 + DMA circulaire).

```mermaid
stateDiagram-v2
    direction LR
    [*] --> BSP_LIDAR_STOPPED
    BSP_LIDAR_STOPPED --> BSP_LIDAR_RUNNING : bsp_lidar_init()<br/>ReceiveToIdle_DMA OK
    BSP_LIDAR_STOPPED --> BSP_LIDAR_RECOVERING : démarrage raté
    BSP_LIDAR_STOPPED --> BSP_LIDAR_FAULTED : DMA absent / pas circulaire
    BSP_LIDAR_RUNNING --> BSP_LIDAR_RECOVERING : erreur UART ou DMA
    BSP_LIDAR_RUNNING --> BSP_LIDAR_STOPPING : bsp_lidar_deinit()
    BSP_LIDAR_RECOVERING --> BSP_LIDAR_RUNNING : bsp_lidar_process()<br/>nouvel essai après 100 ms
    BSP_LIDAR_RECOVERING --> BSP_LIDAR_FAULTED : abort impossible
    BSP_LIDAR_STOPPING --> BSP_LIDAR_STOPPED : AbortReceiveCplt
    BSP_LIDAR_STOPPING --> BSP_LIDAR_FAULTED : abort > 100 ms
```
