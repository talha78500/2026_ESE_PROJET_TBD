# Diagrammes à produire

Source : « Architecture du code » du prof (`docs/ref/Architecture_du_code.pdf`, pages 2 à 4).
Le PDF montre le style attendu : un **System diagram** et un **Electrical diagram** (exemple CANSAT),
un diagramme **UML de classes** (menu_entry_t) et un schéma **d'architecture objet actif**
(APP task → `bsp_oled_show()` + `xSemaphoreGive` → display task → DMA + `NotifyTake` ← IRQ I2C1 `NotifyGiveFromISR`).
Imite ce style pour le robot.

## Format et emplacement (tout dans `docs/diagrams/`)
| # | Diagramme | Fichier | Format |
|---|---|---|---|
| 1 | System diagram | `01_System_diagram.drawio` | draw.io (XML) |
| 2 | Electrical diagram | `02_Electrical_diagram.drawio` | draw.io (XML) |
| 3 | State machine | `03_State_machine.md` | Mermaid `stateDiagram-v2` |
| 4 | Active object example | `04_Active_object_example.md` | Mermaid `sequenceDiagram` + `flowchart` |
| 5 | TIMING DIAGRAM | `05_TIMING_DIAGRAM.json` + `05_TIMING_DIAGRAM.md` | WaveDrom |
| 6 | Software layers and dependencies | `06_Software_layers_and_dependencies.drawio` | draw.io (XML) |
| 7 | OOP diagram | `07_OOP_diagram.md` | Mermaid `classDiagram` |

Pourquoi ces formats : draw.io s'ouvre dans l'application ou VS Code et Talha peut retoucher à la main ;
Mermaid s'affiche directement sur GitHub et dans VS Code ; WaveDrom est fait pour les chronogrammes.
Chaque `.md` explique en 3 à 5 lignes ce que montre le diagramme et comment l'afficher.

## Style du System diagram (imite le PDF)
- Cadre « Robot — carte principale » avec le MCU au centre (vert).
- Capteurs en rose, alimentation en jaune, éléments externes (LiDAR, servos) en blanc.
- Chaque flèche porte son protocole : I2C, SPI, UART, PWM, GPIO.
- Résultat physique à droite : déplacement, pince, zone rouge, zone verte (comme dans `docs/ref/robot_tri_canettes_architecture_mcu_centre.drawio`).
- Légende en bas : EXISTANT / PRÉVU / À DÉCIDER.

## Contenu attendu
1. **System diagram** : MCU ↔ LiDAR, ToF ×2 (anti-chute), APDS-9960 (couleur), DRV8833 → moteurs, encodeurs, 3 servos, Neopixel, MAX17048, BQ25896. Bus I2C partagé représenté une seule fois, avec les adresses (voir `CLAUDE.md`, à vérifier).
2. **Electrical diagram** : chaîne d'alimentation (batterie → BQ25896 → régulateurs → rails). **Tensions et régulateurs non décidés : mettre « ? »**, ne rien inventer. Montrer au moins qui est alimenté par quoi et les signaux de contrôle (XSHUT, INT, nSLEEP, nFAULT).
3. **State machine** : cycle du robot (init, exploration, détection canette, saisie, identification couleur, dépôt rouge/vert, anti-chute = arrêt d'urgence, batterie faible). Les modules logiciels du schéma `…mcu_centre.drawio` donnent les fonctions (navigation, odométrie, détection couleur par vote sur 3 mesures, anti-chute, tri par zone). États et transitions proposés, marqués « à valider ».
4. **Active object** : par exemple l'app ToF : ISR GPIO1 → I2C IT → file d'événements → tâche APP (objet actif) ; et le modèle du PDF (tâche APP / tâche BSP / sémaphore / notification depuis ISR). Une file d'événements par objet actif, un seul consommateur.
5. **Timing diagram** : « pour voir si on respecte les contraintes ». Chronogramme pour une mesure ToF : GPIO1 → lecture I2C → événement → traitement, avec les durées. Utilise les chiffres du code ; ceux qui manquent (fréquence LiDAR = 5 Hz dans le schéma ; budget de temps ToF) sont à noter en TODO. Liste en bas les contraintes à vérifier (débit I2C partagé, latence anti-chute).
6. **Software layers and dependencies** : app top → app composants → `bsp_t` (interface) → BSP composants → HAL/FreeRTOS → matériel. Flèches de dépendance dans un seul sens ; `app` n'inclut jamais le HAL.
7. **OOP diagram** : classes C de la forme du PDF (UML) : `bsp_t` + `bsp_ctx_t`, `event_queue_t`, `app_t`, objets composants. Montrer héritage / composition au sens « struct + vtable » du cours session 4.

## Méthode
1. Lis `CLAUDE.md`, puis le code du dépôt (arborescence, `bsp/`, `app/`, `Core/Src/main.c`).
2. Liste les écarts entre le code et `CLAUDE.md`, et les points ouverts. **Pose les questions avant de dessiner** ce qui bloque (voir `CLAUDE.md`, « Points ouverts »).
3. Produis les diagrammes dans l'ordre 1 → 7. Vérifie chaque fichier : XML bien formé pour `.drawio` (par ex. `python3 -c "import xml.dom.minidom,sys; xml.dom.minidom.parse(sys.argv[1])" fichier`), JSON valide pour WaveDrom, syntaxe Mermaid correcte.
4. Fais un `docs/diagrams/README.md` : liste des fichiers, comment les ouvrir, et les TODO restants.
5. Ne touche pas au code source.
