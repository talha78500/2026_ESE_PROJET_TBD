#include "mission_robot.h"

#include <stdio.h>

#include "approach.h"
#include "ia_drive.h"
#include "color_reader.h"
#include "lidar_app.h"
#include "motor.h"
#include "servo.h"
#include "stm32g4xx_hal.h"

#define SPEED_PERMILLE   300U
#define SCAN_SETTLE_MS   600U   /* le tour doit avoir commence robot arrete */

static bool s_used_approach;    /* le mouvement en cours vient de approach */
static bool s_use_ia;           /* go_to conduit par l'IA au lieu de approach ('ia nav on') */
static bool s_used_ia;          /* le mouvement en cours vient de l'IA */

void mission_robot_set_ia(bool on) { s_use_ia = on; }
bool mission_robot_uses_ia(void)   { return s_use_ia; }

static void op_pose(void *ctx, loc_pose_t *pose)
{
    (void)ctx;
    const motor_odom_t *o = motor_get_odom();
    *pose = (loc_pose_t){ o->x_mm, o->y_mm, o->theta_rad };
}

static bool op_sensors_start(void *ctx)
{
    (void)ctx;
    return lidar_app_start();
}

static mission_result_t op_scan(void *ctx, uint32_t since_ms, loc_detection_t *dets, size_t *n)
{
    (void)ctx;
    lidar_cans_result_t res = lidar_app_get_cans();
    if (res.status == LIDAR_CANS_UNAVAILABLE ||
        (int32_t)(res.completed_at_ms - since_ms) < (int32_t)SCAN_SETTLE_MS) {
        return MISSION_BUSY;
    }
    if (res.status != LIDAR_CANS_VALID) return MISSION_FAIL;
    for (size_t i = 0; i < res.count; ++i) {
        dets[i] = (loc_detection_t){ res.cans[i].bearing_deg, res.cans[i].distance_mm };
    }
    *n = res.count;
    return MISSION_OK;
}

static bool op_go_to(void *ctx, float x_mm, float y_mm, float standoff_mm)
{
    (void)ctx;
    s_used_ia = s_use_ia;
    s_used_approach = !s_use_ia;
    if (s_use_ia) return ia_drive_goto(x_mm, y_mm, standoff_mm);
    return approach_start(x_mm, y_mm, standoff_mm);
}

static bool op_turn(void *ctx, int deg)
{
    (void)ctx;
    s_used_approach = false;
    s_used_ia = false;
    return motor_turn_angle_deg(deg, SPEED_PERMILLE);
}

static bool op_back(void *ctx, int mm)
{
    (void)ctx;
    s_used_approach = false;
    s_used_ia = false;
    return motor_move_distance_mm(-mm, SPEED_PERMILLE);
}

static mission_result_t op_motion(void *ctx)
{
    (void)ctx;
    if (s_used_ia) {
        int r = ia_drive_resultat();
        if (r == 0) return MISSION_BUSY;
        return (r > 0) ? MISSION_OK : MISSION_FAIL;
    }
    if (s_used_approach) {
        if (approach_is_active()) return MISSION_BUSY;
        return approach_succeeded() ? MISSION_OK : MISSION_FAIL;
    }
    if (motor_is_moving()) return MISSION_BUSY;
    return motor_last_move_completed() ? MISSION_OK : MISSION_FAIL;
}

static void op_stop(void *ctx)
{
    (void)ctx;
    ia_drive_stop();
    motor_stop_all();
}

static bool op_gripper(void *ctx, bool close)
{
    (void)ctx;
    return close ? servo_gripper_close() : servo_gripper_open();
}

static bool op_color_start(void *ctx)
{
    (void)ctx;
    return color_reader_start(HAL_GetTick());
}

static mission_result_t op_color_poll(void *ctx, loc_color_t *color)
{
    (void)ctx;
    return color_reader_poll(HAL_GetTick(), color) ? MISSION_OK : MISSION_BUSY;
}

static void op_log(void *ctx, const char *message)
{
    (void)ctx;
    printf("[MISSION] %s\r\n", message);
}

static const mission_ops_t s_ops = {
    .get_pose = op_pose,         .sensors_start = op_sensors_start,
    .scan = op_scan,             .go_to = op_go_to,
    .turn = op_turn,             .back = op_back,
    .motion = op_motion,         .stop = op_stop,
    .gripper = op_gripper,       .color_start = op_color_start,
    .color_poll = op_color_poll, .log = op_log,
};

static mission_t s_mission;
static bool      s_initialized;

bool mission_robot_start(loc_t *loc)
{
    if (s_initialized && mission_is_running(&s_mission)) return false;
    mission_init(&s_mission, &s_ops, loc);
    s_initialized = true;
    return mission_start(&s_mission, HAL_GetTick());
}

void mission_robot_stop(void)
{
    if (s_initialized) mission_abort(&s_mission);
}

void mission_robot_process(void)
{
    if (s_initialized) mission_tick(&s_mission, HAL_GetTick());
}

const char *mission_robot_state(void)
{
    return mission_state_name(s_initialized ? s_mission.state : ST_ATTENTE_DEPART);
}
