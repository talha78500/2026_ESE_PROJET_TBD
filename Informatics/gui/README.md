# GUI de bring-up du robot

Page web unique (`robot_gui.html`), sans dépendance. Elle parle au **shell texte qui existe déjà**
dans `Informatics/app/shell.c`. Aucune modification du firmware n'est nécessaire pour la partie moteurs.

## Lancer

- Windows : double-clic sur `start_robot_gui.bat` (serveur local `http://127.0.0.1:8091`).
- Sinon : `python -m http.server 8091` dans ce dossier, puis ouvrir `http://127.0.0.1:8091/robot_gui.html`.
- Navigateur : **Chrome ou Edge** (Web Serial et Web Bluetooth n'existent pas dans Firefox/Safari).

| Bouton | Liaison | Côté robot |
|---|---|---|
| USB série | câble ST-Link, 115200 8N1 | `USART2` → `uart_console` → shell |
| Bluetooth | service BLE `7b5a0001-…` du nRF52840 (le même que la page OTA), paquet `0x06` = ligne shell, notification `0x86` = log | `USART3` → `ota_process()` → shell |
| Simulation | robot simulé dans le navigateur, mêmes formats de réponse que le firmware | aucun |

Le firmware écrit chaque `printf` sur les deux UART : l'USB voit aussi les réponses aux commandes envoyées en BLE.

N'utiliser **qu'une interface à la fois** (cette page ou la page OTA d'Axel) : le shell lit l'USB et le BLE dans deux tampons
séparés, deux commandes envoyées en même temps par deux sources peuvent se mélanger.

En BLE, la pose arrive gratuitement dans les trames d'état du LiDAR (toutes les 150 ms en mouvement) : la GUI n'envoie
alors plus `odom` en boucle.

## Ce que fait chaque panneau

| Panneau | Commandes shell utilisées | État |
|---|---|---|
| Conduite manuelle (flèches / ZQSD, Espace = STOP) | `cruise v`, `motor all v`, `motor 1 x` + `motor 2 y`, `stop` | EXISTANT |
| Roues une par une | `motor 1 x`, `motor 2 x`, `status` | EXISTANT |
| Déplacements | `move mm v`, `turn deg v`, `odom`, `odom reset` | EXISTANT |
| Carte + « Aller à la cible » | enchaîne `odom` → `turn` → `odom` → `move` → `odom` (2 passes max) | EXISTANT (le firmware n'a pas de `goto`, c'est la GUI qui séquence) |
| Le robot ne va pas droit | `odom reset`, `move`, `bias` | EXISTANT |
| Correcteurs | `trim`, `bias`, `pid kp ki kd`, `pid reset` | EXISTANT |
| LiDAR | `lidar start/stop`, `boost` ; scan et pose reçus en binaire (BLE, événement `0x87`, format de `app/lidar_app.c`) | EXISTANT, **BLE seulement** (le scan ne passe pas par l'USB) |
| Pince | `servo open/close/off`, `servo <1|2> <deg>` | EXISTANT (`app/servo.c`) |
| ToF / couleur | — | **PRÉVU** : pas encore dans le firmware principal |

## Pourquoi l'essai « ligne droite » demande une mesure au mètre

`move` asservit l'**écart de ticks** entre les deux roues (PID différentiel). Si une roue a un diamètre
un peu plus grand, les ticks restent égaux mais le robot tourne : l'odométrie croit aller droit (Y ≈ 0).
Seule une mesure extérieure (mètre ruban, plus tard le LiDAR) voit cette erreur. Le paramètre `bias`
corrige ce rapport de diamètres. Formule (commentaire de `motor.h`) :
`Δbias(‰) = 2 × dérive × entraxe / L² × 1000`, dérive positive = vers la gauche.

## Limites connues

1. **Pas de timeout moteur** : `MOTOR_CMD_TIMEOUT_MS = 0`. Si la liaison coupe pendant qu'une touche est enfoncée,
   le robot continue. Garder une main sur l'interrupteur. Le timeout du firmware ne couvre pas non plus `cruise`.
2. **Télémétrie coûteuse en USB** : chaque `odom` imprime ~450 caractères avec un `HAL_UART_Transmit` bloquant sur 2 UART
   (≈ 2 × 40 ms à 115200). À 5 Hz, la tâche robot passe ~40 % du temps bloquée. Rester à 1 Hz pendant les essais.
3. **Sens de `turn`** : la GUI suppose que `turn +A` augmente le cap odométrique. Si c'est faux, elle le détecte
   au premier « Aller à » et inverse (message dans la console).
4. `MOTOR_MIN_DUTY = 550` : toute consigne non nulle est relevée à 550/1000. Les petits curseurs n'ont pas d'effet fin.

## Suite proposée (firmware)

- Commande `tlm <période_ms>` qui imprime une ligne courte périodique, par ex.
  `$ODO,<ms>,<x>,<y>,<cap_cdeg>,<ticks1>,<ticks2>,<tps1>,<tps2>` (~50 caractères au lieu de ~450).
  La GUI n'aurait qu'une regex à ajouter.
- Brancher les ToF et le capteur couleur dans le firmware principal.
- Les lignes texte `$LIDAR` / `$TOF` ne servent plus qu'à la simulation.
