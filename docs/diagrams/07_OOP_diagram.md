# 7. OOP diagram

Diagramme UML de classes, même forme que l'exemple du prof (`menu_entry_t`, PDF page 2).
En C, une « classe » = une `struct` + des fonctions qui prennent `me` (le pointeur sur l'objet) en premier argument.

Comment lire les flèches (cours session 4) :
| Flèche | Sens UML | En C |
|---|---|---|
| `<\|--` triangle plein | héritage | la struct de base est le **1er champ** de la struct fille (`active_object_t super;`) |
| `<\|..` triangle pointillé | réalise une interface | remplit les pointeurs de fonctions de `bsp_t` |
| `*--` losange plein | composition | la struct contient l'autre **par valeur** (elle naît et meurt avec) |
| `o--` losange vide | agrégation | la struct garde un **pointeur** vers l'autre (elle ne la possède pas) |

- **A** : architecture objet **prévue** (🟦 PRÉVU) : `bsp_t`, `bsp_ctx_t`, file d'événements, objet actif, `app_t`.
- **B** : les classes qui **existent déjà** dans le code (🟩 EXISTANT), recopiées depuis les `.h`.

Affichage : blocs `mermaid` (GitHub / VS Code).

---

## A. Architecture objet prévue (🟦 PRÉVU — noms proposés, à valider)

```mermaid
classDiagram
    direction TB

    class bsp_t {
        <<interface>>
        +ctx : void*
        +motor_set_duty(ctx, id, permille)
        +motor_brake(ctx, id)
        +encoder_read_delta(ctx, id) int32_t
        +tof_start(ctx, id)
        +color_read(ctx, rgbc) bool
        +servo_set_angle(ctx, id, deg)
        +neopixel_set(ctx, r, g, b)
        +lidar_read(ctx, buf, cap, received) int
        +charger_enable_boost(ctx) bool
        +gauge_read(ctx, info) bool
    }

    class bsp_ctx_t {
        -hi2c1 : I2C_HandleTypeDef*
        -hi2c3 : I2C_HandleTypeDef*
        -charger : bq25896_t
        -gauge : bq27220_t
        -motors : motor_drv_t[2]
        -tof : vl53l0x_t[2]
        -color : apds9960_t
        -app_queue : event_queue_t*
        +bsp_init(bsp_t*, event_queue_t*)
    }

    class event_t {
        +type : event_type_t
        +data : union
    }

    class event_queue_t {
        -buf : event_t[N]
        -head : uint8_t
        -count : uint8_t
        +push(e) bool
        +pull(e) bool
    }

    class active_object_t {
        <<abstract>>
        #queue : event_queue_t
        #task : TaskHandle_t
        +post(e) bool
        +dispatch(e)*
        +run()
    }

    class app_t {
        -state : robot_state_t
        -bsp : bsp_t*
        -target : target_t
        -cans : lidar_cans_result_t
        +app_init(bsp)
        +dispatch(e)
    }

    class tof_task_t {
        <<BSP task>>
        -sensors : vl53l0x_t[2]
        -app : active_object_t*
        +on_exti_isr(id)
        +on_i2c_rx_isr()
    }

    bsp_ctx_t ..|> bsp_t : réalise (bsp.c)
    bsp_ctx_t o-- event_queue_t : pousse dans
    event_queue_t *-- event_t : N
    active_object_t *-- event_queue_t : sa file (1 seul lecteur)
    active_object_t <|-- app_t : hérite (1er champ)
    app_t o-- bsp_t : utilise
    tof_task_t o-- active_object_t : post(EV_TOF_DISTANCE)
```

Notes :
- `push` / `pull` en section critique (PRIMASK) si appelés depuis une ISR — ou utiliser directement une `xQueue` FreeRTOS (TODO : choisir).
- `dispatch(e)*` = « méthode virtuelle » : un pointeur de fonction dans `active_object_t`, rempli par `app_t`.
- 🟥 TODO : liste exacte des fonctions de `bsp_t` (une seule struct ou une `bsp_t` par composant ?), taille `N` de la file, noms des `event_type_t`.

---

## B. Classes existantes dans le code (🟩 EXISTANT)

### B.1 BSP (accès matériel) — carte G431 + composants Nucleo-L476

```mermaid
classDiagram
    direction LR

    class bq25896_t {
        +hi2c : I2C_HandleTypeDef*
        +i2c_addr : uint8_t
        +bq25896_init(me, hi2c) bool
        +bq25896_enable_boost(me, enable) bool
        +bq25896_enable_charge(me, enable) bool
        +bq25896_read_vbat_mv(me, vbat) bool
        +bq25896_read_faults(me, faults) bool
        +bq25896_enter_ship_mode(me) bool
    }
    class bq27220_t {
        +hi2c : I2C_HandleTypeDef*
        +i2c_addr : uint8_t
        +bq27220_init(me, hi2c) bool
        +bq27220_read_voltage_mv(me, mv) bool
        +bq27220_read_soc_pct(me, pct) bool
        +bq27220_read_current_ma(me, ma) bool
    }
    class motor_drv_cfg_t {
        +htim_pwm : TIM_HandleTypeDef*
        +ch_in1 : uint32_t
        +ch_in2 : uint32_t
        +htim_enc : TIM_HandleTypeDef*
        +enc_32bit : bool
        +invert_dir : bool
        +invert_enc : bool
    }
    class motor_drv_t {
        +cfg : motor_drv_cfg_t
        +last_count : uint32_t
        +position : int32_t
        +duty : int16_t
        +motor_drv_init(me, cfg) bool
        +motor_drv_set_duty(me, permille)
        +motor_drv_brake(me)
        +motor_drv_read_delta(me) int32_t
    }
    class apds9960_t {
        +hi2c : I2C_HandleTypeDef*
        +apds9960_init(me, hi2c) bool
        +apds9960_read_rgbc(me, rgbc) bool
    }
    class apds9960_rgbc_t {
        +clear : uint16_t
        +red : uint16_t
        +green : uint16_t
        +blue : uint16_t
    }
    class bsp_lidar {
        <<module, état en static>>
        -rx_dma_buffer : uint8_t[1024]
        -rx_state : bsp_lidar_state_t
        +bsp_lidar_init() int
        +bsp_lidar_process()
        +bsp_lidar_read(buf, cap, received) int
        +bsp_lidar_get_stats() bsp_lidar_stats_t
    }

    motor_drv_t *-- motor_drv_cfg_t : cfg
    apds9960_t ..> apds9960_rgbc_t : remplit
```

### B.2 App (logique) — carte G431 + composants Nucleo-L476

```mermaid
classDiagram
    direction LR

    class motor_app {
        <<module motor.c, état en static>>
        -s_drv : motor_drv_t[2]
        -s_info : motor_info_t[2]
        -s_move : move_ctrl_t
        +motor_init(htim_pwm, htim_enc1, htim_enc2) bool
        +motor_set_speed(id, permille) bool
        +motor_move_distance_mm(mm, speed) bool
        +motor_turn_angle_deg(deg, speed) bool
        +motor_update()
    }
    class motor_info_t {
        +state : motor_state_t
        +cmd_permille : int16_t
        +position_ticks : int32_t
        +speed_tps : int32_t
        +speed_rpm : int32_t
    }
    class power_app {
        <<module power.c, état en static>>
        -s_charger : bq25896_t
        -s_info : power_info_t
        +power_init(hi2c) bool
        +power_enable_5v_boost() bool
        +power_update()
        +power_button_process()
        +power_shutdown()
    }
    class battery_app {
        <<module battery.c, état en static>>
        -s_gauge : bq27220_t
        -s_battery : battery_info_t
        +battery_init(hi2c) bool
        +battery_update()
        +battery_get_info() battery_info_t
    }
    class target_t {
        +state : target_state_t
        +obs : obstacle_t
        +votes : color_vote_t
        +skip : uint8_t
        +centering : int16_t
        +obstacle_color : char
        +target_init(me)
        +target_on_profile(me, d_mm, n)
        +target_on_color(me, clear, red, green)
        +target_reset(me)
    }
    class obstacle_t {
        +found : bool
        +x_mm : uint16_t
        +x_loc_left_mm : uint16_t
        +x_loc_right_mm : uint16_t
        +centering : int16_t
        +obstacle_find(me, d_mm, n) bool
    }
    class color_vote_t {
        +red : uint8_t
        +green : uint8_t
        +total : uint8_t
        +color_vote_add(me, color)
        +color_vote_result(me) char
    }
    class lidar_cans_result_t {
        +status : lidar_cans_status_t
        +completed_at_ms : uint32_t
        +count : size_t
        +cans : lidar_can_t[3]
    }
    class lidar_can_t {
        +bearing_deg : float
        +distance_mm : float
    }

    motor_app *-- motor_drv_t : 2 moteurs
    motor_app *-- motor_info_t : 2
    power_app *-- bq25896_t
    battery_app *-- bq27220_t
    target_t *-- obstacle_t
    target_t *-- color_vote_t
    lidar_cans_result_t *-- lidar_can_t : 3 max
```

Ce que montre la partie B par rapport à la partie A :
- ✅ Déjà « objet » : `bq25896_t`, `bq27220_t`, `motor_drv_t`, `apds9960_t`, `target_t`, `color_vote_t`, `obstacle_t` (struct + fonctions `xxx(me, …)`).
- ⚠️ Encore « module avec `static` » : `motor.c`, `power.c`, `battery.c`, `bsp_lidar.c`, `uart_console.c` → à passer dans un `ctx` (`bsp_ctx_t` / `app_t`).
- ⚠️ Pas encore d'interface `bsp_t` ni d'héritage `active_object_t` : c'est la partie A, à construire (sessions 4 et 5 du cours).
