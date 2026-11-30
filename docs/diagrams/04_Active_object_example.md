# 4. Active object example

Un **objet actif** = une tâche FreeRTOS + **sa propre file d'événements** (un seul consommateur : elle-même) + une machine à états.
Personne n'appelle ses fonctions directement : on lui **envoie un événement**, elle le traite quand elle se réveille.

Ce fichier contient :
- **A** : le modèle du prof (PDF `Architecture du code`, page 4), redessiné.
- **B** : le même modèle appliqué au robot, avec le **ToF anti-chute** (🟦 PRÉVU, noms de fonctions proposés).
- **C** : ce qui **existe déjà** dans le code et qui s'en rapproche (🟩 EXISTANT) : la console UART.

Affichage : blocs `mermaid` (GitHub / VS Code). Code couleur : 🟩 EXISTANT · 🟦 PRÉVU · 🟥 À DÉCIDER.

---

## A. Modèle du prof (écran OLED, PDF p.4)

```mermaid
flowchart LR
    APP["APP task<br/>(active object)"]:::app
    subgraph BSP["BSP"]
        direction LR
        SHOW["bsp_oled_show()<br/>xSemaphoreGive"]:::bspf
        DISP["display task<br/>xSemaphoreTake"]:::task
        UPD["UpdateScreen<br/>DMA + NotifyTake"]:::upd
        IRQ["I2C1 IRQ<br/>NotifyGiveFromISR"]:::irq
    end
    APP -- "draws, then" --> SHOW
    SHOW -- "semaphore" --> DISP
    DISP --> UPD
    UPD -- "DMA" --> IRQ
    IRQ -. "notification" .-> UPD

    classDef app fill:#B9F5B9,stroke:#333
    classDef bspf fill:#FFF9B0,stroke:#333
    classDef task fill:#C8C8FF,stroke:#333
    classDef upd fill:#E6E6FF,stroke:#333
    classDef irq fill:#FFD9B0,stroke:#333
```

---

## B. Robot : ToF anti-chute en objet actif (🟦 PRÉVU)

Matériel réel (schéma KiCad) : ToF 1 sur I2C1, INT → **PB10**, XSHUT ← PB11 ; ToF 2 INT → **PB12**, XSHUT ← PB13.
Registres repris du driver existant `Core/Src/vl53l0x.c` : distance en `0x1E` (2 octets), effacement interruption `0x0B ← 0x01`.

### B.1 Vue d'ensemble (même forme que le modèle du prof)

```mermaid
flowchart LR
    subgraph APPL["APP"]
        Q[("app_queue<br/>file d'événements<br/>(1 seul lecteur)")]:::queue
        APPT["APP task (objet actif)<br/>xQueueReceive()<br/>→ machine à états robot<br/>(03_State_machine.md, A)"]:::app
        Q --> APPT
    end
    subgraph BSPL["BSP"]
        direction LR
        EXTI["EXTI PB10 / PB12<br/>ToF GPIO1 = mesure prête<br/>vTaskNotifyGiveFromISR"]:::irq
        TOFT["tof task (BSP)<br/>ulTaskNotifyTake"]:::task
        RD["HAL_I2C_Mem_Read_IT<br/>reg 0x1E, 2 octets<br/>+ NotifyTake"]:::upd
        I2C["I2C1 IRQ<br/>MemRxCpltCallback<br/>NotifyGiveFromISR"]:::irq
        CLR["clear IT : 0x0B ← 0x01<br/>distance_mm = b0 × 256 + b1"]:::upd
    end
    EXTI -. "notification" .-> TOFT
    TOFT --> RD
    RD -- "I2C IT" --> I2C
    I2C -. "notification" .-> RD
    RD --> CLR
    CLR -- "xQueueSend<br/>EV_TOF_DISTANCE {id, mm}" --> Q
    APPT -- "si vide : bsp->motor_stop_all()" --> MOT["BSP moteur<br/>(motor_drv)"]:::exist

    classDef app fill:#B9F5B9,stroke:#333
    classDef task fill:#C8C8FF,stroke:#333
    classDef upd fill:#E6E6FF,stroke:#333
    classDef irq fill:#FFD9B0,stroke:#333
    classDef queue fill:#FFF9B0,stroke:#333
    classDef exist fill:#D5E8D4,stroke:#82B366,stroke-width:2px
```

### B.2 Séquence d'une mesure

```mermaid
sequenceDiagram
    autonumber
    participant TOF as VL53L0CX (ToF 1)
    participant EXTI as ISR EXTI PB10
    participant TT as tof task (BSP)
    participant I2C as ISR I2C1
    participant Q as app_queue
    participant APP as APP task (objet actif)
    participant MOT as BSP moteur

    Note over TT,APP: les 2 tâches dorment (bloquées), le CPU est libre
    TOF->>EXTI: GPIO1 passe à 0 (mesure prête)
    EXTI->>TT: vTaskNotifyGiveFromISR()
    TT->>I2C: HAL_I2C_Mem_Read_IT(0x52, 0x1E, 2 octets)
    Note over TT: ulTaskNotifyTake() : la tâche dort pendant le transfert
    I2C-->>TT: MemRxCpltCallback → vTaskNotifyGiveFromISR()
    TT->>TOF: écrire 0x0B ← 0x01 (efface l'interruption)
    TT->>Q: xQueueSend(EV_TOF_DISTANCE {tof=1, mm})
    Q-->>APP: xQueueReceive() réveille la tâche
    APP->>APP: machine à états : distance > seuil ? (TODO seuil)
    alt vide détecté
        APP->>MOT: motor_stop_all() puis recul
    else sol normal
        APP->>APP: rien à faire, retour en attente
    end
```

**Règles respectées** (cours session 5 + `specifications.md`) :
- l'ISR ne fait **que** notifier (pas d'I2C, pas de `printf`) ;
- la tâche BSP ne connaît pas la logique du robot, elle **pousse un événement** ;
- l'APP n'inclut pas le HAL, elle reçoit des événements et appelle le BSP par l'interface `bsp_t` ;
- une file = un seul lecteur (l'APP task).

**🟥 TODO / à décider**
1. **Conflit EXTI 12** : `TOF2_INT` (PB12) et `MOTOR_FAULT` (PC12) partagent la ligne EXTI12 → une seule des deux peut être en interruption. Déplacer une broche sur le PCB, ou lire nFAULT en polling.
2. Une seule tâche BSP pour les 2 ToF (même bus I2C1) ou une par capteur ? → proposition : **une seule**, car le bus est partagé (évite les accès I2C simultanés).
3. Priorités FreeRTOS des tâches (tof task > APP task ?) : non décidées.
4. Taille de `app_queue` : non décidée.

---

## C. Ce qui existe déjà : console UART (🟩 EXISTANT, carte G431)

Fichiers : `Informatics/bsp/uart_console.c`, `Informatics/app/shell.c`, `Informatics/Core/Src/app_freertos.c`.
C'est déjà le bon découpage **ISR → buffer circulaire → app**, mais l'app **lit en polling** toutes les 5 ms
(pas encore un vrai objet actif).

```mermaid
flowchart LR
    U["USART2 RX<br/>(VCP ST-Link, 115200)"]:::exist
    ISR["HAL_UART_RxCpltCallback<br/>(ISR)<br/>s_buf[s_head] = octet<br/>relance Receive_IT"]:::irq
    BUF[("s_buf[128]<br/>s_head écrit par l'ISR<br/>s_tail écrit par l'app")]:::queue
    RT["RobotTask (5 ms)<br/>shell_process()<br/>ota_process()<br/>motor_update()<br/>power_button_process()"]:::exist
    U --> ISR --> BUF
    RT -- "uart_console_read_byte()<br/>polling toutes les 5 ms" --> BUF

    classDef exist fill:#D5E8D4,stroke:#82B366,stroke-width:2px
    classDef irq fill:#FFD9B0,stroke:#333
    classDef queue fill:#FFF9B0,stroke:#333
```

Écarts avec le modèle objet actif (à corriger plus tard, pas urgent) :
- `RobotTask` est une **superloop dans une tâche** (`vTaskDelay(5 ms)`) : elle se réveille même sans événement.
- Pour en faire un objet actif : l'ISR ferait `vTaskNotifyGiveFromISR(shell_task)` et la tâche `ulTaskNotifyTake()` au lieu de `vTaskDelay`.
- Les variables d'état sont des `static` globaux (pas encore dans un `bsp_ctx_t`).
