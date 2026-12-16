# 2026_ESE_PROJET_TBD

<img src="https://img.shields.io/badge/Type-Group_Project-green.svg" alt="Type"> <img src="https://img.shields.io/badge/Year-ESE-orange.svg" alt="Year"> <img src="https://img.shields.io/badge/Language-C,FreeRTOS-blue.svg" alt="Language"> <img src="https://img.shields.io/badge/License-Educational-yellow" alt="License">

---

## Membres du groupe :

|Taouis Amr       |
|:--|
|Taillepierre Axel|
|Zeaiter Yehia    |
|Bouateli Salim   |
|Fayyaz Talha     |

---

## 📋 Table des matières

- [Objectifs & Niveaux du challenge](#-objectifs--niveaux-du-challenge)
- [Contraintes mécaniques & matérielles](#-contraintes-mécaniques--matérielles)
- [Architecture générale](#-architecture-générale)
- [Description_Composants utilisés](#-Description-Composants-utilisés)
- [Conception électronique](#-Conception-électronique)
- [Conception mécanique](#-Conception-mécanique)
- [Procédure de test de la carte](#procédure-de-test-de-la-carte)
- [Mise à jour OTA (PC → BLE → nRF52840 & STM32G431)](#mise-à-jour-ota-pc--ble--nrf52840--stm32g431)
- [Contrôle moteurs : odométrie 2D, PID différentiel et calibration `trim` via BLE](#contrôle-moteurs--odométrie-2d-pid-différentiel-et-calibration-trim-via-ble)
- [IA embarquée : conduite par apprentissage par renforcement (PPO)](#ia-embarquée--conduite-par-apprentissage-par-renforcement-ppo)

---

## 🎯 Objectifs & Niveaux du challenge

L'objectif global est de concevoir de A à Z un système embarqué mobile capable de **repérer, attraper, différencier et déposer des canettes selon leur couleur**, tout en évoluant sur une table non bordée (potentiellement avec d'autres robots et des obstacles extérieurs).

* **Niveau 0 — Déplacement & survie :** le robot se déplace et ne chute pas de la table.
* **Niveau 1 — Détection & approche :** le robot détecte une canette, se dirige vers elle et identifie sa couleur.
* **Niveau 2 — Tri, dépose & multi-robots :** le robot ramène la canette dans la zone associée à sa couleur et cohabite avec d'autres robots sur la table.
* **Niveau 3 — Localisation robuste :** le robot n'est pas perturbé par les obstacles hors de la table et sait se localiser.
* **Objectifs secondaires / challenges :** gestion fine de l'énergie (`BQ25896`, sobriété), fusion de données (IMU, odométrie, LiDAR), rapidité ou optimisation du coût.

---

## ⚙️ Contraintes mécaniques & matérielles

* **Encombrement :** diamètre cible d'environ **170 mm** *(base Onshape de référence : `7eabf90e47e8c8553dc09658`)*.
* **Hauteur du LiDAR :** base du télémètre **YDLIDAR X2** impérativement positionnée à **90 mm du sol**.
* **Cerveau & connectivité :**
  * **STM32G431RBT6** (FreeRTOS) : asservissement moteurs (`TIM2`/`TIM3`, PID différentiel, odométrie RK2), pince canette (`TIM4` `PA11`/`PA12`), acquisition LiDAR (`USART1` `PC5` + PWM `TIM8_CH1` `PC6`), gestion énergie (`BQ25896`).
  * **nRF52840 (`nice!nano`)** (Zephyr + MCUboot) : passerelle **BLE** (`Robot_STM32_OTA`), relais des logs/commandes shell et pilotage des mises à jour **OTA** sans fil.
  * **Interface Web Bluetooth (`stm32_ble_ota.html`) :** télémétrie, carte terrain, réglages (`trim`, `bias`, `pid`, pince) et flashage OTA STM32 / nRF52840.

---

### 🔌 Conception électronique
#### PCB


<div align="center">
  <img src="./docs/Schematic_racine.png" alt="Schematic racine"><br><br>
  <img src="./docs/Schematic_STM32.png" alt="Schematic STM32"><br><br>
  <img src="./docs/Schematic_Moteurs.png" alt="Schematic Moteurs"><br><br>
  <img src="./docs/Schematic_Alim.png" alt="Schematic Alim"><br><br>
  <img src="./docs/Schematic_capteurs.png" alt="Schematic capteurs"><br><br>
  <img src="./docs/Routage_complet.png" alt="Routage complet"><br><br>
  <img src="./docs/Config_couches.png" alt="Configuration des couches"><br><br>
  <img src="./docs/Routage_couche1.png" alt="Routage couche 1"><br><br>
  <img src="./docs/Routage_couche3.png" alt="Routage couche 3"><br><br>
  <img src="./docs/Routage_couche4.png" alt="Routage couche 4">
</div>

## Procédure de test de la carte

### Tests d'alimentation

La 1ère étape pour tester le pcb est de souder les solder bridges. Une fois les soudures faites, une alimentation de laboratoire est utilisée pour alimenter la carte. Pour ne pas endommager la carte en cas de court circuit, le courant de l'alimentation est limité à 100mA. On peut ensuite venir tester un à un les différents points de test de la carte. Les différents points de test sont relié au 5v, 3v3, sys et GND. Lors des des tests d'alimentation, des led temoigneront du fonctionnement : 

<div align="center">
<img width="753" height="331" alt="image" src="https://github.com/user-attachments/assets/f3d6cfae-2d5c-4d91-8483-8c7ba309c1f6" />
</div>

| Test point alimenté | LED Temoin | LED allumée(s) en conséquence |Explication |
| :--- | :--- | :--- | :--- |
| 3v3 | Led rouge D1| X |X |
| 5v  | Led verte D2 | Led verte D2 orange D3 et rouge D4 | Le 5v alimente le régulateur 3v3 donc la led D2 s'allume. |
| SYS | Led rouge D4| X |X |

### Test du chargeur

Avant d'utiliser la batterie, les premiers essais du chargeur sont réalisés avec une alimentation 3v8 1A. Il faut programmer le chargeur via I2C: 
- Désactiver le timer interne (REG07, bits 5:4 = 00)
- Configurer la tension de sortie  boostée (REG0A)
- Couper la charge (REG03) (CHG_CONFIG = 0->Bit 4)
- Activer la sortie boostée (REG03) (OTG_CONFIG = 1 ->Bit 5)

Une fois tout cette partie validée, la batterie peut être branchée.

### Test du fuel gauge 

---

## Mise à jour OTA (PC → BLE → nRF52840 & STM32G431)

### 1. Contexte et architecture

Le PCB ne donnant pas accès aux broches `NRST` et `BOOT0` de la STM32G431RBT6 depuis le nRF52840 (`nice!nano`), la reprogrammation de la STM32 passe exclusivement par la liaison UART reliant les deux microcontrôleurs :

| Signal | STM32G431RBT6 (`USART3`) | nRF52840 `nice!nano` (`uart0`) | Paramètres |
| :--- | :--- | :--- | :--- |
| TX → RX | `PC10` (`USART3_TX`) | `P0.06` (`UART_RX`, pull-up) | `115200` bauds (`8N1`) → `1 Mbps` en OTA |
| RX ← TX | `PC11` (`USART3_RX`) | `P0.08` (`UART_TX`) | Sans contrôle de flux |

Le nRF52840 ne disposant pas de contrôleur Wi-Fi intégré, la réception sans fil des firmwares depuis le PC s'effectue en **Bluetooth Low Energy (BLE)** via une interface Web Bluetooth locale unique permettant de sélectionner la cible (**STM32G431** ou **nRF52840**) :

```text
PC (Chrome/Edge : stm32_ble_ota.html)
        │  BLE GATT ("Robot_STM32_OTA", 2M PHY, MTU 498 o, rafales writeWithoutResponse)
        ▼
nRF52840 (Zephyr / NCS v2.9.3 + MCUboot Swap-without-Scratch)
   ├── Cible STM32  ──► Tampon RAM 112 Ko + CRC32 ──► UART 1 Mbps EasyDMA ──► Bootloader STM32 (0x08000000) → App (0x08004000)
   └── Cible Nordic ──► Ecriture directe Slot 1 Flash (0x07D000) + CRC32 + Reboot MCUboot (swap ECDSA-P256 → 0x00E000)
```

---

### 2. Cartographie mémoire STM32G431RBT6 & nRF52840 (`nice!nano`)

#### STM32G431RBT6 (`128 Ko` Flash, `32 Ko` SRAM)

| Zone | Plage d'adresses | Taille | Rôle |
| :--- | :--- | :--- | :--- |
| **Bootloader permanent** | `0x08000000` – `0x08003FFF` | `16 Ko` (pages 0..7) | Reçoit le firmware sur `USART3`, écrit la Flash App et saute vers l'application |
| **Application Robot** | `0x08004000` – `0x0801FFFF` | `112 Ko` (pages 8..63) | Firmware robot FreeRTOS (`SCB->VTOR = 0x08004000`) avec écoute OTA active |
| **SRAM applicative** | `0x20000000` – `0x20007FEF` | `32 Ko - 16 o` | Pile, heap et variables (`_estack = 0x20007FF0`) |
| **Mailbox OTA SRAM** | `0x20007FF0` – `0x20007FFF` | `16 octets` | Drapeau `0xB00710AD` posé avant `NVIC_SystemReset()` pour forcer l'entrée en bootloader |

#### nRF52840 `nice!nano` (`1 Mo` Flash, MCUboot + secours UF2 conservé)

Le partitionnement statique (`Informatics/nrf52840/pm_static.yml`) chaîne **MCUboot** après le MBR Nordic sans toucher au bootloader USB UF2 d'usine (`adafruit_boot`) :

| Partition | Plage d'adresses | Taille | Rôle |
| :--- | :--- | :--- | :--- |
| **`nrf5_mbr`** | `0x000000` – `0x000FFF` | `4 Ko` | Master Boot Record Nordic d'origine (conservé) |
| **`mcuboot`** | `0x001000` – `0x00DFFF` | `52 Ko` | Bootloader MCUboot (`swap-using-move`, ECDSA-P256, ~`30,6 Ko` utilisés) |
| **`mcuboot_primary`** (`slot0`) | `0x00E000` – `0x07CFFF` | `444 Ko` | En-tête MCUboot (`512` o) + application Zephyr active (`0x00E200..`) |
| **`mcuboot_secondary`** (`slot1`) | `0x07D000` – `0x0EBFFF` | `444 Ko` | Réception BLE directe de la nouvelle image signée `zephyr.signed.bin` |
| **`settings_storage`** | `0x0EC000` – `0x0F3FFF` | `32 Ko` | Paramètres / NVS |
| **`adafruit_boot`** | `0x0F4000` – `0x0FFFFF` | `48 Ko` | Bootloader USB UF2 d'origine (`NICENANO` sur double-reset) conservé |

- **Mécanisme anti-brique (rollback automatique) :** le BLE écrit la nouvelle image dans `mcuboot_secondary` (`flash_img`), vérifie la signature CRC32 + `MCUBOOT_IMAGE_MAGIC` (`0x96f3b83d`), demande un test au prochain boot (`boot_request_upgrade(BOOT_UPGRADE_TEST)`), puis redémarre (`sys_reboot(SYS_REBOOT_COLD)`). Au démarrage suivant dans `slot0`, l'application confirme son bon fonctionnement via `boot_write_img_confirmed()` ; en cas de crash avant confirmation, MCUboot restaure l'image précédente. Le double-reset USB sur `adafruit_boot` reste disponible à tout moment en secours.

---

### 3. Protocole série OTA et mécanisme de mise à jour

- **Format de trame (`Informatics/ota/ota_protocol.h`) :**
  `[0xAA, 0x55, CMD, LEN_LE (2 o), PAYLOAD (0..516 o), CRC32_LE (4 o)]` (CRC-32 IEEE 802.3).
  Réponses STM32 fixes sur `4` octets : `[0xAA, 0x55, RSP, ERR]` (`ACK=0x79`, `NACK=0x1F`, `READY=0x5A`, `REBOOTING=0x55`).
- **Auto-hébergement des mises à jour futures :**
  Chaque firmware applicatif initialise `ota_init(&huart3)` et appelle `ota_process()` dans la boucle FreeRTOS (`Core/Src/app_freertos.c`). Lorsqu'une trame `OTA_CMD_SYNC` (ou `"$$OTA$$"`, ou la commande shell `ota`) arrive à `115200` bauds :
  1. L'application coupe les moteurs (`motor_stop_all()`), répond `OTA_RSP_REBOOTING`, écrit `0xB00710AD` dans la mailbox SRAM et déclenche `NVIC_SystemReset()`.
  2. Le bootloader démarre à `170 MHz`, détecte la mailbox, l'efface et répond `OTA_RSP_READY` à `115200` bauds. *(Au boot normal sans mailbox, il attend `350 ms` un `SYNC` éventuel avant de sauter vers l'app valide.)*
  3. **`OTA_CMD_SET_BAUD`** : le nRF52840 négocie le passage à **`1 000 000` bauds (`1 Mbps`)** dès que le bootloader est prêt *(retour automatique à `115200` en fin d'OTA, sur `ABORT`, ou après `3 s` sans trame).*
  4. **`OTA_CMD_BEGIN`** : transmet la taille totale et le CRC32 ; le bootloader efface uniquement les pages applicatives nécessaires (`>= page 8`).
  5. **`OTA_CMD_DATA`** : transfère le `.bin` par blocs de **`512` octets max** (écriture double-word `64 bits`, retry idempotent jusqu'à `3` tentatives).
  6. **`OTA_CMD_END`** : recalcule le CRC32 sur toute la zone écrite, vérifie le vecteur `MSP`/`Reset_Handler` à `0x08004000`, puis exécute `jump_to_app()`.
- **Cohabitation avec les `printf`, remontée BLE & shell distant :** `_write()` envoie aussi les sorties texte sur `USART3` à `115200` bauds. Le décodeur côté nRF52840 ignore les octets hors trame `[0xAA, 0x55, ...]` pendant l'OTA et relaie au repos chaque ligne `[STM32] ...` à la fois sur la console USB de la `nice!nano` et en BLE (`BLE_EVT_STM32_LOG = 0x86`, avec rejeu d'un historique circulaire de `2 Ko` à la connexion) vers la console en direct de `stm32_ble_ota.html`. En sens inverse, les commandes saisies dans `stm32_ble_ota.html` (`BLE_CMD_STM32_SHELL = 0x06`, avec écho `[PC -> BLE] > ...` dans la console) sont envoyées par UART3 à la STM32 et injectées dans `uart_console` / `shell_process()` (en parallèle du port série ST-Link `USART2`). Côté STM32, `ota_init()` purge les drapeaux d'erreur `ORE`/`FE`/`NE`/`PE` avant d'armer `HAL_UART_Receive_IT()`, et `ota_process()` réarme automatiquement la réception `USART3` si `RxState == HAL_UART_STATE_READY`.

---

### 4. Optimisations de débit (réduction du temps total)

Lors des premiers essais (`~40 s` pour `72,6 Ko` : `28,25 s` en BLE + `~11–12 s` en UART/Flash), le goulot venait principalement des acquittements BLE paquet par paquet et du débit série `115200` bauds. Les optimisations suivantes ont été ajoutées :

- **Envoi BLE en pipeline sans ACK par paquet (`stm32_ble_ota.html`) :** remplacement de `writeValueWithResponse()` sur chaque bloc par des rafales en `writeValueWithoutResponse()` (`14` paquets pour la STM32, `16` paquets pour le nRF52840) suivis d'1 barrière `writeValueWithResponse()` (l'offset et le CRC32 final garantissent toujours l'intégrité).
- **Augmentation de la MTU et bande passante BLE (`prj.conf`, `stm32_ble_ota.c`) :**
  - MTU L2CAP portée de `247` à **`498` octets** (blocs firmware de `491` o utiles au lieu de `240` o), buffers ACL RX à `502` o (`16` buffers) et `BT_CTLR_SDC_RX_PACKET_COUNT=6`.
  - Passage au **PHY 2 Mbps** (`bt_conn_le_phy_update` vers `BT_CONN_LE_PHY_PARAM_2M`) + Data Length Extension **`251` octets** + intervalle préférentiel **`7,5–10 ms`** (`PREF_MIN_INT=6`, `PREF_MAX_INT=8`, négociation déclenchée au bout de **`500 ms`** au lieu de `5000 ms`).
- **Pipeline asynchrone RAM ↔ Flash pour l'OTA du nRF52840 (`stm32_ble_ota.c`, `prj.conf`) :**
  - Réutilisation des `112 Ko` de `s_fw_buf` en **ring-buffer** (`ring_buf`) : le thread BLE `BT RX` copie uniquement en RAM sans jamais bloquer sur la NVMC, tandis que le thread worker (`s_ble_flash_tid`) écrit `slot1` en parallèle par pages de **`4096` octets** (`CONFIG_IMG_BLOCK_BUF_SIZE=4096`).
  - Activation de l'effacement fractionné matériel NVMC (`CONFIG_SOC_FLASH_NRF_PARTIAL_ERASE=y`, tranches de `3 ms`) pour que les effacements Flash s'intercalent entre les paquets BLE sans geler la radio pendant `90 ms` par page.
- **UART négocié à `1 Mbps` sans casser la console `115200` (`ota_protocol.h`, `nrf52840_stm32_ota.c`, `boot_main.c`) :**
  - Ajout de `OTA_CMD_SET_BAUD` (`1000000` bauds, `0,00 %` d'erreur de diviseur à la fois sur STM32 à `170 MHz` et sur nRF52840 `UARTE0`), multipliant par ~8,7 la vitesse filaire uniquement pendant le transfert Flash.
  - Doublement de la taille des blocs UART de **`256` → `512` octets** (2× moins d'allers-retours `ACK`).
- **Émission EasyDMA côté nRF52840 (`stm32_ota_zephyr.c`, `prj.conf`) :** remplacement de l'envoi bloquant octet par octet (`uart_poll_out`) par `uart_fifo_fill()` sous interruption avec buffer TX de **`528` octets** (une trame complète part en un seul transfert EasyDMA).
- **Bootloader STM32 à `170 MHz` + FIFO + `-O2` (`boot_main.c`, `CMakeLists.txt`) :**
  - Montée en fréquence PLL à **`170 MHz`** (HSE 16 MHz avec repli HSI 16 MHz) au lieu de `16 MHz` HSI, + activation de la **FIFO RX matérielle 8 octets** (`HAL_UARTEx_EnableFifoMode`) et broches `GPIO_SPEED_FREQ_VERY_HIGH` pour tenir `1 Mbps` sans overrun.
  - Compilation du bootloader en **`-O2`** et timeout `OTA_CMD_END` porté à `5000 ms` *(auparavant `500 ms`, ce qui faisait expirer le calcul CRC32 à 16 MHz `-O0`)*.

---

### 5. Inventaire des fichiers ajoutés et modifiés

#### Côté STM32 & CMake (`Informatics/`)
- `ota/ota_protocol.h` : constantes, cartographie, CRC32, `OTA_FAST_UART_BAUDRATE` (`1 Mbps`), `OTA_DATA_CHUNK_MAX` (`512` o) et `OTA_CMD_SET_BAUD`.
- `bootloader/boot_main.c` & `bootloader/STM32G431xx_BOOT.ld` : bootloader UART3 autonome (`16 Ko`, PLL `170 MHz`, FIFO RX, changement de débit dynamique, compilé en `-O2`).
- `app/ota.h` & `app/ota.c` : écoute `USART3` sous interruption avec purge initiale (`ORE`/`FE`/`NE`/`PE`) et réarmement auto dans `ota_process()`, détection `SYNC`/`$$OTA$$`, arrêt moteurs, bascule vers le bootloader et routage des caractères shell (`USART3`) vers `uart_console_push_byte()`.
- `STM32G431xx_FLASH.ld` & `Core/Inc/FreeRTOSConfig.h` : décalage Flash de l'application à `0x08004000` (`112 Ko`), réservation des `16` derniers octets de SRAM, et heap FreeRTOS ajusté à `10 Ko` (`configTOTAL_HEAP_SIZE = 10240`) pour les tampons LiDAR.
- `CMakeLists.txt` : ajout des sources OTA, servos et LiDAR (`lidar.c`, `bsp_lidar_g4.c`, `bsp_lidar_motor_g4.c`, `lidar_app.c`), génération automatique de `Informatics.bin` et de la cible `Informatics_Bootloader` (`-O2`, `.elf` / `.bin`).
- `Core/Src/main.c`, `Core/Src/app_freertos.c`, `Core/Src/stm32g4xx_it.c`, `Core/Src/stm32g4xx_hal_msp.c` : redirection `SCB->VTOR = OTA_APP_ADDR`, diffusion `printf` sur `USART2` + `USART3`, init/polling OTA, `lidar_app_init()`/`lidar_app_process()`, `USART1_IRQHandler` (RXNE ring buffer LiDAR), `power_process()` (notification fin de charge BQ25896) et callback `USART3`.
- `app/motor.h` & `app/motor.c` : auto-détection de polarité encodeurs (`s_enc_cmd_sign[]`), odométrie différentielle 2D RK2 (`motor_odom_t` : `x_mm`, `y_mm`, `theta_deg`, `wheel_ticks[]`, `tick_diff`), PID différentiel (`Kp`/`Ki`/`Kd`, terme dérivé filtré + anti-windup), mode continu `motor_cruise()`, compensation `trim` (`-500..+500` ‰), biais roues G/D (`bias`, `-200..+200` ‰, défaut `+5,1` ‰) et calcul de suggestion de `trim` dans `motor_print_diagnostics()`.
- `bsp/servo_drv.h`, `bsp/servo_drv.c`, `app/servo.h`, `app/servo.c` : pilote PWM `TIM4` 50 Hz (`1 us/tick`, `PA11` / `PA12`) et couche applicative pince canette (positions mémorisées Ouverte / Fermée configurables en direct, groupe `1`/`2`/`all`, relâchement `servo off`).
- `bsp/bsp_lidar_g4.h`, `bsp/bsp_lidar_g4.c`, `bsp/bsp_lidar_motor_g4.c`, `app/lidar_app.h`, `app/lidar_app.c` : adaptation matérielle YDLIDAR X2 sur STM32G431 sans modifier `components/lidar/` (`USART1_RX` `PC5` par interruption prioritaire dans un ring-buffer `1024` o avec récupération d'erreurs UART, PWM `TIM8_CH1` `PC6` à `10 kHz`, régulation de vitesse proportionnelle en boucle fermée par défaut à `5 Hz` avec déblocage anti-calage, et streaming binaire `[0xA5, 0xD5]` des points détectés `distance > 0` par tour complet plus télémétrie d'état `32` o incluant l'odométrie `(x_mm, y_mm, theta_cdeg)` à `150 ms` en mouvement).
- `bsp/uart_console.h`, `bsp/uart_console.c`, `app/shell.c` : routage des callbacks HAL secondaires vers `ota.c`, buffer secondaire `USART3` (`uart_console_push_byte()`) et commandes shell `ota`, `motor`, `cruise`, `trim`, `bias`, `odom`, `pid`, `servo`, `lidar`, `charge` et `boost`.

#### Côté nRF52840 Zephyr (`Informatics/nrf52840/`)
- `app.overlay` : configuration Devicetree de `&uart0` (`stm32-uart`) avec `UART_TX = P0.08` / `UART_RX = P0.06` et partitions Flash `slot0_partition` / `slot1_partition`.
- `prj.conf` & `CMakeLists.txt` : UART TX EasyDMA `528` o, `ring_buf` RX, logs USB CDC ACM, pile `3072` o, BLE SoftDevice haut débit (MTU `498`, PHY 2M, DLE `251`, `ACL_RX=16`, `SDC_RX=6`, intervalle `7,5–10 ms` à `500 ms`), `CONFIG_BOOTLOADER_MCUBOOT`, `CONFIG_IMG_BLOCK_BUF_SIZE=4096` et `CONFIG_SOC_FLASH_NRF_PARTIAL_ERASE=y` (`3 ms`).
- `sysbuild.conf`, `pm_static.yml`, `sysbuild/mcuboot.conf`, `sysbuild/mcuboot.overlay`, `sysbuild/CMakeLists.txt` : activation Sysbuild de MCUboot (`swap-using-move` ECDSA-P256), cartographie Flash statique 1 Mo préservant MBR et `adafruit_boot`, allègement MCUboot sans USB CDC (`30,6 Ko`), et génération automatique de l'image combinée `merged.uf2`.
- `boards/others/nice_nano/board.yml` & `board.cmake` : extension locale déclarant le runner `uf2` pour `Partition Manager` / `west flash`.
- `../ota/nrf52840_stm32_ota.h` & `../ota/nrf52840_stm32_ota.c` : pilote portable maître OTA UART (`nrf_stm32_ota_flash()`, négociation `1 Mbps` + fallback `115200`, timeout `END` `5000 ms`).
- `src/stm32_ota_zephyr.h` & `src/stm32_ota_zephyr.c` : backend Zephyr (ISR RX `ring_buf` 1024 o, TX `uart_fifo_fill` EasyDMA, envoi de commandes shell `stm32_ota_zephyr_send_bytes()`, changement de débit runtime, mutex OTA).
- `src/stm32_ble_ota.h` & `src/stm32_ble_ota.c` : service GATT BLE multi-cibles (`7b5a0001..0003-3c91-4d2e-9a4b-8f12c0e5d100`, `Robot_STM32_OTA`, PHY 2M + DLE) gérant la STM32 (tampon RAM 112 Ko → UART), le nRF52840 (ring-buffer RAM `112 Ko` → worker asynchrone `flash_img` sur `mcuboot_secondary` + contrôle CRC32 + `boot_request_upgrade` + reboot), la remontée des logs STM32 (`BLE_EVT_STM32_LOG`, historique `2 Ko`), le flux LiDAR binaire (`BLE_EVT_LIDAR_DATA = 0x87`) et l'envoi de commandes shell (`BLE_CMD_STM32_SHELL = 0x06` avec trace `LOG_INF`).
- `src/stm32_fw_image.h` & `src/main.c` : point d'entrée Zephyr, confirmation automatique d'image MCUboot (`boot_write_img_confirmed()`), clignotement de la LED bleue (`P0.15`) à la réception des logs STM32, démultiplexage des trames binaires LiDAR `[0xA5, 0xD5]` vers `stm32_ble_ota_send_lidar()` et relais texte vers USB + BLE (`stm32_ble_ota_send_log`).

#### Côté PC (`Informatics/ota/`)
- `stm32_ble_ota.html` : cockpit Web unifié (**Bluetooth BLE** + mode **Simulation `3 × 2 m`** sans matériel, onglets `Tout` / `Pilotage & Carte` / `Reglages & Pince` / `OTA BLE`, bouton d'arrêt d'urgence **`STOP` (`Espace`)** et indicateur batterie) regroupant : **1. Conduite & Déplacements** (pavé + clavier `ZQSD`/flèches `cruise` PID / `motor all`, `move`/`turn`, curseurs individuels `M1/M2` + lecture vitesses), **2. Pince Canette (PA11 / PA12)** (ouvrir/fermer/relâcher, `S1+S2`, calibration angles), **3. Correcteurs & Calibrage** (`Trim`, `Suggestion trim`, `Biais roues`, PID `Kp/Ki/Kd`, assistant ligne droite `Δbiais`), **4. Carte Terrain `3 m × 2 m`** (sélecteur de départ, odométrie + LiDAR YDLIDAR X2 `180°`, **navigation par clic `Aller a la cible`**), **5. Courbe temps réel** (`Cap`, `M1 − M2`, `Y`), **6. Console Robot** colorisée (horodatage, filtre poll auto, puces rapides, historique `↑/↓`) et **7. OTA sans fil BLE** (**STM32G431** `Informatics.bin` ou **nRF52840** `zephyr.signed.bin`, validation vecteur/MCUboot, rafales `writeValueWithoutResponse` + MTU, barres BLE & UART/Slot1).
- `start_ble_ota_ui.bat` : lance un serveur HTTP local sur `http://127.0.0.1:8090/stm32_ble_ota.html` (requis par Chrome/Edge pour autoriser Web Bluetooth).

---

### 6. Procédure de déploiement et d'utilisation

1. **Programmation du bootloader STM32 (via ST-Link — à refaire si `Informatics_Bootloader` est modifié) :**
   ```powershell
   & "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe" -c port=SWD -w Informatics\build\Debug\Informatics_Bootloader.bin 0x08000000 -v -rst
   ```
   *(En cas de flashage ultérieur d'une appli via ST-Link/CubeIDE, ne pas activer « Full chip erase » afin de conserver les 16 premiers Ko du bootloader.)*

2. **Premier flashage du nRF52840 (`nice!nano`) avec MCUboot (via USB UF2 — à faire une seule fois) :**
   Double-appuyer sur Reset et copier `Informatics/nrf52840/build/merged.uf2` *(contient MCUboot @ `0x1000` + application @ `0xE000` et laisse MBR + `adafruit_boot` intacts)* sur le lecteur USB `NICENANO`.

3. **Mise à jour sans fil BLE de la STM32G431 ou du nRF52840 :**
   - Compiler le projet ciblé :
     - **STM32 :** `Informatics/build/Debug/Informatics.bin`
     - **nRF52840 (`west build` avec sysbuild) :** `Informatics/nrf52840/build/nrf52840/zephyr/zephyr.signed.bin`
   - Lancer `Informatics/ota/start_ble_ota_ui.bat` et ouvrir la page dans Chrome ou Edge *(faire `Ctrl+F5` après modification de l'UI)*.
   - Cliquer sur **Connecter au nRF52840** (`Robot_STM32_OTA`), sélectionner la cible (**STM32G431** ou **nRF52840**), glisser-déposer le `.bin` correspondant, puis cliquer sur **Flasher**. *(Les deux firmwares — `Informatics.bin` côté STM32 et `zephyr.signed.bin` côté nRF52840 — doivent être à jour pour les commandes shell et le contrôle `trim` via BLE.)*

> **Important pour tout futur firmware :**
> - **STM32 :** conserver le décalage Flash `0x08004000`, `SCB->VTOR = 0x08004000UL`, et `ota_init(&huart3)` + `ota_process()`.
> - **nRF52840 :** continuer à compiler avec `sysbuild` (sans `--no-sysbuild`) et envoyer uniquement `zephyr.signed.bin` (signé MCUboot) pour l'OTA BLE.

---

## Contrôle moteurs : odométrie 2D, PID différentiel et calibration `trim` via BLE

Le module `Informatics/app/motor.c` intègre une boucle d'asservissement et de suivi encodeurs (`TIM2` 32 bits pour `M1`, `TIM3` 16 bits pour `M2`) exploitant la liaison shell BLE ↔ `USART3` :

- **Comparaison des encodeurs & auto-polarité :** chaque mise à jour (`motor_update()`, `5 ms`) convertit les deltas bruts en ticks d'avance signés `fwd_ticks` (avec verrouillage automatique du sens `s_enc_cmd_sign[]` dès `8` ticks cohérents). Les commandes `odom`, `status` et `motor diag` affichent le bilan des ticks `M1` vs `M2`, l'écart relatif et une **suggestion de `trim`**.
- **Odométrie différentielle 2D (`odom`) :** intégration point-milieu (RK2) des déplacements de `M1` et `M2` fournissant la pose `(X, Y, Cap θ)` en `mm` et degrés, la distance cumulée et l'écart `M1 - M2`.
- **PID différentiel (`pid`, `move`, `turn`, `cruise`) :** correction différentielle `(M1 - M2)` avec terme intégral borné (anti-windup) et dérivée filtrée (`Kp = 8.0`, `Ki = 25.0`, `Kd = 0.30`, `τ = 0,04 s`). `cruise <-1000..1000>` maintient une vitesse continue asservie au PID, tandis que `motor all <-1000..1000>` applique le `trim` en boucle ouverte pour observer la symétrie réelle des moteurs.
- **Paramètre `trim` (`-500..+500` ‰) :** un `trim > 0` signifie que `M1` tourne plus vite que `M2` (`M1` est ralenti de `trim/2` ‰ et `M2` accéléré de `trim - trim/2` ‰ ; valeur par défaut calibrée à **`-160` ‰** dans `motor.h`). Réglable en direct depuis l'interface Web BLE (**Trim M1/M2** dans `stm32_ble_ota.html`) ou via la commande `trim <val>`.
- **Paramètre `bias` (`-200..+200` ‰) :** corrige une légère différence de diamètre effectif / glissement entre roue droite (`M1`) et roue gauche (`M2`) lors de l'asservissement PID et dans l'odométrie. Un `bias > 0` corrige une dérive vers la gauche et un `bias < 0` corrige une dérive vers la droite (calibré par défaut à **`-4,4` ‰** dans `motor.h`).

| Commande shell / BLE | Rôle |
| :--- | :--- |
| `motor all <-1000..1000>` / `stop` | Pilote les deux moteurs en boucle ouverte avec le `trim` actif, ou coupe les moteurs |
| `cruise <-1000..1000>` | Avance en vitesse continue sous PID différentiel + `trim` + `bias` |
| `move <mm> [vitesse]` / `turn <deg> [vitesse]` | Trajectoire asservie par PID différentiel |
| `trim [<-500..500>]` | Affiche ou applique le `trim` (ajustable aussi via `-10` / `+10` / `Appliquer trim` dans l'UI BLE) |
| `bias [<-200..200>]` | Affiche ou applique le biais roues G/D (ajustable aussi via `-1` / `+1` / `Appliquer biais` dans l'UI BLE) |
| `odom [reset]` / `status` / `motor diag` | Affiche la pose `(X, Y, Cap)`, les ticks `M1`/`M2` et la suggestion de `trim` |
| `pid [<kp> <ki> <kd> \| reset]` | Affiche, modifie en direct ou réinitialise les gains PID |
| `servo [open\|close\|off [1\|2\|all]]` | Ouvre, ferme ou relâche la pince canette (`TIM4` `PA11`/`PA12`) |
| `servo <1\|2> <deg>` / `servo cfg <1\|2> <o> <f>` | Positionne un servo (`0..180°`) ou règle ses angles Ouverte / Fermée |
| `charge [off \| ichg [iinlim]]` | Active (`1024 mA` / `1500 mA` par défaut) ou coupe (`charge off`) la charge BQ25896 |
| `boost` | Réactive la sortie Boost 5V (OTG) après débranchement de l'USB-C |

> [!NOTE]
> **Branchement USB-C à chaud sur batterie :** le PCB intègre une diode idéale anti-retour (`Q1` `MMDT2907A` + `Q2` `DMP1045U-7`) isolant le Boost 5V de `J3` ainsi qu'un MOSFET `Q3` (`DMN313DLT-7`) qui tire automatiquement la broche `OTG` du BQ25896 à `0 V` dès qu'une tension `VBUS` USB-C est présente, tandis que le `+3.3V` (`PS1`) est alimenté depuis `SYS`. Il reste recommandé de lancer `charge` juste après le branchement USB-C et `boost` après débranchement.

---

## IA embarquée : conduite par apprentissage par renforcement (PPO)

### 1. Principe

Le robot est conduit vers une canette par un **petit réseau de neurones** entraîné en simulation, puis exécuté directement sur la STM32G431 :

* **Entraînement (PC, Python)** : un robot simulé joue des millions de pas dans une arène de 3 m × 2 m. L'algorithme **PPO** (*Proximal Policy Optimization*, bibliothèque `stable-baselines3`) ajuste le réseau pour maximiser des points : se rapprocher de la cible rapporte, attraper la canette donne +10, toucher un mur ou une autre canette donne −10, et chaque pas coûte un peu.
* **Inférence (STM32, C)** : le réseau entraîné n'est qu'environ 5 800 poids. Ils sont quantifiés en `int8` dans un fichier C, compilés dans la Flash, et le calcul (multiplications, additions, `tanh`) est écrit à la main, sans bibliothèque externe.

```
Simulation/robot_env.py ─► train.py (PPO) ─► ppo_robot_v8_bon.zip ─► quantifier_int8.py ─► robot_poids_int8.h
        le monde              l'apprentissage       le cerveau             float → int8          compilé dans le firmware
```

### 2. Le réseau

| | |
|---|---|
| Architecture | **20 → 64 → 64 → 6**, activation `tanh` (acteur PPO `MlpPolicy`) |
| Entrées (20) | distance cible (m), angle cible (rad, + = gauche), capteur avant (0..0,30 m), bras ouverts (1 si cible < 35 cm), 16 secteurs LiDAR de 22,5° (distance mini par secteur, ≤ 2 m) |
| Sorties (6) | un score par action : `0` droit, `1` gauche, `2` droite, `3` pivot G, `4` pivot D, `5` recul. On applique l'action au plus grand score |
| Quantification | `int8` symétrique, une échelle par neurone : `y[j] = échelle[j] · Σ w_int8[j,i]·x[i] + biais[j]` |
| Taille | ~6 Ko de poids (contre 24 Ko en `float32` + 6 Ko de bibliothèque X-CUBE-AI) |
| Temps de calcul | ~600 µs par décision à 170 MHz (0,6 % de la période de 100 ms) |
| Validation | 20/20 vecteurs de test identiques au modèle PC ; 98,6 % de décisions identiques en simulation ; 91/100 parties gagnées en int8 contre 92/100 en float |

### 3. Intégration dans le firmware

L'IA est un module App découpé en deux fichiers :

| Fichier | Rôle |
|---|---|
| `Informatics/app/ia_policy.c/.h` | **Le cerveau** : `20 nombres → action`. Que des maths, aucun accès au matériel |
| `Informatics/app/ia_drive.c/.h` | **Le corps** : prépare les 20 entrées (odométrie de `motor.c`, secteurs LiDAR de `lidar_app.c`), appelle `ia_policy`, traduit l'action en vitesses de roues (avec le `trim` de l'équipe) et commande la pince (`servo.c`) |
| `Informatics/components/ai/robot_poids_int8.h` | Les poids, **générés** par `Simulation/quantifier_int8.py` |

`ia_drive_process()` est appelée par `RobotTask` (`Core/Src/app_freertos.c`, bloc `USER CODE`) toutes les 5 ms. Elle n'agit que toutes les **100 ms**, la même période que la simulation. `lidar_app.c` lui transmet chaque point par un crochet (`ia_drive_lidar_point`, `ia_drive_lidar_scan_end`).

**Mode autonome (`ia auto`)** : une machine à états entoure le réseau.

```
CHERCHE ──(canette vue au LiDAR)──► APPROCHE ──(arrivé)──► SAISIE ──► "CANETTE ATTRAPEE"
pivots par petits pas              l'IA conduit ; pince      pince fermée
                                    ouverte à < 35 cm
```

La détection des canettes est du code classique, pas de l'IA : on cherche dans le LiDAR un objet isolé de 2,5 à 11 cm de large, entre 15 cm et 1,5 m. Le réseau, lui, ne fait que conduire vers le point visé.

### 4. Commandes shell

| Commande | Effet |
|---|---|
| `ia` | Autotest : rejoue les 20 vecteurs de test et affiche le temps de calcul |
| `ia obs` | Affiche les 20 entrées, les canettes détectées et l'action choisie, **sans bouger** |
| `ia go <mm> <deg>` | Va vers un point (ex. `ia go 1000 30` : 1 m, 30° à gauche) |
| `ia auto` | Cherche une canette, l'approche et l'attrape avec la pince |
| `ia stop` (ou `stop`) | Arrêt immédiat |
| `ia lidar <+1\|-1> <deg>` | Sens et orientation du LiDAR (le 0° du X2 est à l'arrière : `ia lidar 1 180`, à confirmer) |
| `ia vit <lent> <rapide>` | Pour-mille de PWM correspondant à 0,10 et 0,15 m/s (défaut `620 750`) |
| `ia log <0\|1\|2>` | `0` silencieux, `1` une ligne lisible par décision, `2` mode dataset (lignes `@D` / `@E` pour le cockpit) |

Le robot s'arrête seul sur `ARRIVE`, `CANETTE ATTRAPEE`, après 60 s, ou si aucune canette n'est trouvée après un tour.

**Dataset réel** : l'onglet **« Dataset IA »** du cockpit (`Informatics/ota/stm32_ble_ota.html`) lance des épisodes en Bluetooth, enregistre chaque décision et permet de les étiqueter réussi / raté (+1 / −1) avec la raison de l'échec. Export JSONL / CSV.

### 5. Reproduire l'entraînement

Tout est dans `Simulation/` (Python 3.12) :

```powershell
cd Simulation
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python train.py 1000000        # entraîne -> ppo_robot.zip (+ bilan sur 100 parties)
.venv\Scripts\python watch.py                # regarder le cerveau jouer (pygame)
.venv\Scripts\python export_onnx.py          # export ONNX + vecteurs de test (test_vecteurs_*.csv)
.venv\Scripts\python quantifier_int8.py ppo_robot.zip   # écrit ../Informatics/components/ai/robot_poids_int8.h
```

Puis recompiler le firmware en **Release** et flasher (ou OTA). La commande `ia` doit afficher `20/20 identiques`.

| Script | Rôle |
|---|---|
| `robot_env.py` | Environnement Gymnasium : géométrie réelle du robot (mesures Onshape), LiDAR X2 simulé (bruit, zone aveugle < 12 cm, points invalides), obstacles, récompense |
| `train.py` / `train_live.py` | Entraînement PPO, sans affichage (8 simulations en parallèle) ou en le regardant |
| `watch.py`, `viewer.py` | Visualisation pygame d'un cerveau entraîné |
| `mission.py` | Mission complète simulée (plusieurs canettes, tri par couleur) |
| `export_onnx.py` | Export de l'acteur en ONNX, vérification, génération des vecteurs de test |
| `quantifier_int8.py` | Quantification int8 et génération du `.h`, avec vérification |
| `terminal_robot.ps1` | Terminal série pour parler au robot par le ST-Link |
| `ppo_robot_v8_bon.zip` | **Le cerveau actuellement flashé sur le robot** |

> [!NOTE]
> **Limites connues :** le réseau n'a vu que des distances < 3,6 m (arène 3 × 2 m) ; au-delà il se comporte mal, d'où le plafond à 2,5 m dans `ia_drive.c`. La conduite est en boucle ouverte (PWM, sans PID de vitesse) : une légère dérive reste, corrigée par le réseau à chaque pas. La détection de canettes au LiDAR confond les canettes avec d'autres petits objets (pieds de meubles) : tester sur un sol dégagé.
