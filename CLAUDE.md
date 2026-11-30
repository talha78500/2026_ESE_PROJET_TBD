# Robot trieur de canettes (ENSEA / ESEE) — contexte projet

Fichier lu automatiquement par Claude Code. Il résume tout ce qui a été décidé
dans les échanges précédents (Claude web). Si ce fichier contredit le code
du dépôt, **le code fait foi** : signale l'écart, ne l'efface pas en silence.

## Le projet
- Étudiant : Talha (ENSEA). Écrit en français informel, avec des fautes de frappe. Réponds en français, simplement.
- Robot qui attrape des canettes et les trie par couleur : zone ROUGE / zone VERTE.
- Projet scolaire « systèmes embarqués ». Cours de référence : L. Fiack (ENSEA), sessions 1 à 5
  (C, superloop, séparation BSP/app, POO en C, programmation événementielle).
- Talha veut COMPRENDRE son code : explique, guide, ne livre pas tout le code toute faite sauf demande explicite.

## Matériel
| Élément | État |
|---|---|
| Prototype actuel | Nucleo-L476RG, HAL STM32 pur, CubeIDE/CMake |
| Capteur testé sur la Nucleo | VL53L0CXV0DH/1 (Talha dit « VL53L0CX »), I2C1, adresse 8 bits 0x52 (7 bits 0x29) |
| Debug | UART2 vers Tera Term, 115200 |
| MCU final | **pas décidé** (« STM32 ? » dans le schéma) |

BOM cible (`docs/ref/BOM_Robot_Tri_Cannettes.xlsx`, réf. JLCPCB vérifiées le 18/09/2026) :
- Capteur ToF couleur : APDS-9960, I2C (SDA, SCL, INT + 1 GPIO).
- ToF 2 m : **2 × VL53L1CXV0FY/1**, I2C, XSHUT + GPIO1/INT chacun (anti-chute : seuil < 5 cm).
- LiDAR : module externe, connecteur JST-PH 4 broches (TX, RX).
- Driver moteur : DRV8833 (AIN1, AIN2, BIN1, BIN2, nSLEEP, nFAULT) → 6 GPIO.
- Fuel gauge : MAX17048, I2C.
- Chargeur : BQ25896, I2C + 1 GPIO (INT/CE).
- Servos : 3 connecteurs 1x3, signal PWM.
- Encodeurs moteurs et Neopixel : dans le cahier des charges, **pas dans la BOM** (interface à confirmer).
- Total BOM : 28 GPIO.

### Points ouverts (NE PAS deviner : demande à Talha ou marque TODO dans les diagrammes)
1. **LiDAR : SPI ou UART ?** Le schéma `…mcu_centre.drawio` dit « SPI, 5 Hz », la BOM dit TX/RX (UART). Conflit.
2. Capteur ToF final : VL53L0CX (prototype) ou VL53L1CX (BOM) ?
3. Références MCU, tensions et chaîne d'alimentation (batterie, régulateurs) : non définies.
4. Interface des encodeurs (mode encodeur d'un timer ?) et broche de données du Neopixel.
5. Deux VL53L1X ont la même adresse I2C par défaut (0x29) : prévoir XSHUT + changement d'adresse au démarrage.
   Autres adresses 7 bits probables (À VÉRIFIER dans les datasheets) : APDS-9960 0x39, MAX17048 0x36, BQ25896 0x6B.
6. Tâches FreeRTOS, priorités, périodes : « à détailler » dans le cahier des charges.

## Cahier des charges d'architecture (document du prof : `docs/ref/Architecture_du_code.pdf`)
- Séparation App / BSP.
- FreeRTOS (à détailler). Objet actif (à détailler).
- **Diagrammer tout.**
- Un BSP par composant : `bsp_<composant>.c/.h`. Un BSP top level : `bsp.c/.h`.
- Un fichier App par composant : `<composant>.c/.h`. Un App top level : `app.c/.h`.
- Composants : Lidar, Moteur, Encodeur, TOF, Capteur couleur, Moteur servo, Neopixel,
  (feedback du fuel gauge), Chargeur.
- Diagrammes demandés : voir `docs/DIAGRAMMES.md`.

## Conventions de code (issues du cours)
- `bsp_t` = interface (struct de pointeurs de fonctions + `void *ctx` opaque). `app.c` n'inclut jamais le HAL.
- État privé du BSP dans `bsp_ctx_t` (plus de `static` globaux).
- Noms de fonctions d'après ce qu'elles font, pas d'après le registre (`bsp_led_set`, pas `write_gpio`).
- Événementiel : pas de polling. Le BSP pousse des événements dans une file (buffer circulaire,
  `head` + `count`, modulo) qui appartient à l'app. Section critique (PRIMASK) autour de push/pull si appel depuis une ISR.
- Objet actif (cf. cours session 5 / PDF du prof, p.4) : tâche APP = objet actif ; le BSP écran/capteur a sa propre tâche,
  réveillée par sémaphore ; transferts DMA/IT terminés par `NotifyGiveFromISR`.
- Seul le code dans les blocs `USER CODE` de CubeMX survit à la régénération.
- Les handles `hi2c1` / `huart2` sont définis dans `main.c` ; `extern` ailleurs.

## État du code (au 18/11/2026)
- Le ToF VL53L0X marche en mode continu avec un driver type Pololu (`vl53l0x.c/.h`, header corrigé pour `stm32l4xx_hal.h`).
  Registres : ID 0xC0 = 0xEE ; 0x00 démarrage (0x02 = continu) ; 0x13 drapeau d'interruption `(v & 0x07) != 0` ;
  distance en 0x1E (= 0x14 + 10), 2 octets, poids fort d'abord ; 0x0B ← 0x01 efface l'interruption ; 65535 = timeout.
- Récupération automatique après 3 timeouts : `HAL_I2C_DeInit` + `MX_I2C1_Init` + redémarrage. Cause des arrêts non confirmée.
- Un exemple BSP + app tout-interruptions écrit par Claude web est dans `docs/ref/exemple_bsp_app_claude_web.zip`
  (non compilé sur carte). **Talha refait sa propre version** : l'exemple sert seulement de comparaison.
- Prochaines étapes de Talha : BSP (suivre session 3 puis 5), puis POO (session 4).

## Règles pour toi (Claude Code)
- Lis le code réel du dépôt avant de dessiner quoi que ce soit.
- Dans tout diagramme, distingue visuellement : **EXISTANT (code qui tourne)**, **PRÉVU**, **À DÉCIDER (TODO)**.
- N'invente ni valeur électrique, ni référence de composant, ni nom de tâche non décidés : mets « ? » ou TODO.
- Ne modifie pas `Core/` ni les fichiers générés par CubeMX sans demande.
