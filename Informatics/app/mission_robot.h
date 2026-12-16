#ifndef APP_MISSION_ROBOT_H
#define APP_MISSION_ROBOT_H

/* Relie la FSM de mission aux moteurs, au LiDAR, a la pince et au capteur couleur. */

#include <stdbool.h>

#include "mission.h"

bool mission_robot_start(loc_t *loc);
void mission_robot_stop(void);
void mission_robot_process(void);          /* depuis RobotTask */
const char *mission_robot_state(void);

#endif /* APP_MISSION_ROBOT_H */
