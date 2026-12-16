# 3. State machine

Ce fichier montre **les machines à états du robot**.
- Partie A : la machine à états **globale** du robot (`app.c`). Elle n'existe pas encore dans le code :
  c'est une **proposition à valider**.
- Parties B à E : les machines à états qui **existent déjà** dans le code (recopiées depuis le code, pas inventées).

Affichage : GitHub et VS Code (extension « Markdown Preview Mermaid Support ») affichent les blocs `mermaid` directement.
Code couleur : 🟩 **EXISTANT** (code qui tourne) · 🟦 **PRÉVU** · 🟥 **À DÉCIDER (TODO)**.

---

## A. Robot complet — `app.c` (🟦 PRÉVU, à valider)

Le [diagramme draw.io](03_State_machine.drawio) est la référence pour les
états de la mission globale. La vue ci-dessous reprend les mêmes transitions.
Les libellés suivent le format `événement [garde] / action`. Une garde est
une condition qui doit être vraie pour emprunter la flèche.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> INIT
    INIT --> ATTENTE_DEPART : Initialisation réussie
    ATTENTE_DEPART --> DETECTION : Commande de départ
    DETECTION --> REPOSITIONNEMENT : Scan terminé [relevé à poursuivre]
    REPOSITIONNEMENT --> DETECTION : Nouveau point atteint
    DETECTION --> SELECTION : Scan terminé [relevé terminé]
    SELECTION --> FIN_MISSION : [aucune canette en attente]
    SELECTION --> APPROCHE : [canette en attente] / choisir la plus proche
    APPROCHE --> REACQUISITION : Suivi perdu à distance / arrêter le robot
    REACQUISITION --> APPROCHE : Même cible retrouvée
    APPROCHE --> IDENTIFICATION : Robot arrêté en position de lecture
    IDENTIFICATION --> IDENTIFICATION : Lecture terminée [couleur incertaine] / réessayer sur place
    IDENTIFICATION --> IGNORER_BLEU : Lecture terminée [bleue]
    IGNORER_BLEU --> SELECTION : Traitement de la bleue terminé
    IDENTIFICATION --> SAISIE : Lecture terminée [rouge ou verte]
    SAISIE --> TRANSPORT : Fermeture terminée
    TRANSPORT --> DEPOT : Zone correspondante atteinte
    DEPOT --> RECUL : Ouverture terminée / enregistrer canette livrée et zone occupée
    RECUL --> SELECTION : Recul terminé
```

Le robot cumule les détections distinctes dans le repère XY, même entre deux
points de vue. Le nombre de canettes est indéterminé. La mission se termine
quand chaque canette recensée est livrée ou ignorée. Les coordonnées relevées et celles des zones restent fixes
après le relevé. La pose du robot et les statuts évoluent pendant la mission.
Dans **IGNORER BLEU**, le robot laisse la canette en place et la marque comme
ignorée pour l’exclure des sélections suivantes.

**Décision pour l’approche.** Le LiDAR reste actif pendant l’approche du prototype.
La navigation oriente le robot vers la canette sélectionnée, puis ajuste le cap et
la vitesse d’avance à partir des mesures successives de cette même canette.
Les encodeurs assurent le retour de mouvement des roues. La navigation conserve
la cible pendant une absence ponctuelle de détection. Si les observations cessent
alors que la cible est encore éloignée, le robot s’arrête pour la retrouver.

**Derniers centimètres — à valider sur le robot.** Placer une canette centrée
à la distance de lecture du capteur couleur et vérifier si le LiDAR la voit encore.
Si elle sort du champ plus tôt, mesurer la course finale depuis le dernier
alignement fiable pour évaluer une avance courte aux encodeurs. Le critère de
perte du suivi reste à régler.

**Points ouverts.**

- Critère de fin du relevé LiDAR et capacité de la mémoire des canettes.
- Manœuvre de dégagement dans **IGNORER BLEU** avant de revenir à **SÉLECTION**.
- Comment le statut du servo indique que la fermeture ou l’ouverture est terminée.
- Transitions en cas d’échec, de batterie faible ou de détection d’un vide.
  Le seuil et le sens du test anti-chute restent à valider.
- Réaction à un obstacle détecté par les ToF en déplacement.
- Guidage jusqu’aux coordonnées connues des zones.

Le code existant fournit déjà un seuil de batterie faible (`battery.h`,
< 3300 mV ou < 15 %), la mise en veille par appui long
(`power_button_process()`) et des seuils de distance dans `target.h`.
Leur intégration dans la mission globale reste à définir.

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
