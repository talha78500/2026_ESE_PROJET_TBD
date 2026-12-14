# Diagrammes — Robot trieur de canettes

Rangés **dans l'ordre et avec les noms de la liste « Diagrammes » du document du prof**
(`docs/Architecture du code.pdf`, page 2).

| # | Diagramme (nom du PDF) | Fichier | Format | Comment l'ouvrir |
|---|---|---|---|---|
| 1 | System diagram | `01_System_diagram.drawio` | draw.io | app draw.io ou extension VS Code « Draw.io Integration » |
| 2 | Electrical diagram | `02_Electrical_diagram.drawio` | draw.io | idem (régénéré depuis le KiCad `Garbage_collector_pcb/`) |
| 3 | State machine | `03_State_machine.drawio` + `03_State_machine.md` | draw.io + Mermaid | draw.io ou extension VS Code ; le Markdown contient aussi les états des composants |
| 4 | Active object example | `04_Active_object_example.md` | Mermaid | idem |
| 5 | TIMING DIAGRAM pour voir si on respecte les contraintes | `05_TIMING_DIAGRAM.md` + `05_TIMING_DIAGRAM.json` | Mermaid + WaveDrom | `.md` sur GitHub ; `.json` à coller dans <https://wavedrom.com/editor.html> |
| 6 | Software layers and dependencies | `06_Software_layers_and_dependencies.drawio` | draw.io | app draw.io ou VS Code |
| 7 | OOP diagram | `07_OOP_diagram.md` | Mermaid (UML de classes) | GitHub ou VS Code |
| 8 | Architecture FreeRTOS proposée | [Étude](08_FreeRTOS.md) · [5 vues](08_FreeRTOS.drawio) | Markdown et draw.io | Tâches, flux, séquences et chronogramme |

Dans chaque diagramme : 🟩 **EXISTANT** (code qui tourne) · 🟦 **PRÉVU** · 🟥 **À DÉCIDER (TODO)**.

## Écarts relevés entre le code et `CLAUDE.md` (le code fait foi)
- MCU : **STM32G431RBT6** dans le projet principal `Informatics/` (CLAUDE.md dit « pas décidé », prototype L476).
  Les composants LiDAR et ToF/couleur tournent encore sur Nucleo-L476 (`Informatics/components/`).
- Fuel gauge : **BQ27220** (I2C3, 0x55) dans le code et le KiCad, pas MAX17048.
- LiDAR : **UART** (USART1, 115200, DMA), pas SPI.
- ToF : 2 × VL53L0CX sur le PCB (VL53L1CX dans la BOM).
- FreeRTOS est présent. `RobotTask` attend 5 ms après chaque passage. Sa période dépend aussi de la durée des traitements.

## TODO restants (à décider avec l'équipe)
1. Seuil et sens du test anti-chute ToF, vitesse max du robot → latence acceptable (05).
2. Timing budget des ToF (05). LiDAR : **6 Hz** choisi (500 points/tour, 0,72°), pourquoi : `05_TIMING_DIAGRAM.md` partie D ; reste à trouver le rapport cyclique PWM.
3. Conflit **EXTI12** : TOF2_INT (PB12) et MOTOR_FAULT (PC12) (02, 04).
4. Machine à états globale (03, partie A) : comportement si couleur `?`, batterie faible, recherche des zones.
5. Forme exacte de `bsp_t`, noms des événements, tailles de files, priorités des tâches (04, 06, 07).
6. Encodeur séparé de `motor.c` ou non ; renommage des BSP en `bsp_<composant>.c` (06).
7. Rôle du NRF52840 au-delà de l'OTA ; type de batterie (01, 02).
