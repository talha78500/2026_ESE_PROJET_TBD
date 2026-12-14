#ifndef LIDAR_APP_H
#define LIDAR_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "lidar_cans.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the LiDAR UART parser, 10 kHz PWM motor driver (0% duty),
 *        and internal scan/telemetry buffers.
 */
bool lidar_app_init(void);

/**
 * @brief Non-blocking periodic LiDAR service called from RobotTask (~5 ms).
 *        Drains incoming bytes, extracts scan points, regulates motor speed,
 *        and streams completed scans/status frames over USART3 -> BLE.
 */
void lidar_app_process(void);

/**
 * @brief Start LiDAR motor rotation at closed-loop target frequency and enable streaming.
 */
bool lidar_app_start(void);

/**
 * @brief Stop LiDAR motor rotation and halt pending scan chunk transmission.
 */
void lidar_app_stop(void);

/**
 * @brief Set manual PWM duty cycle in permille [0..1000] (disables closed-loop auto speed).
 */
bool lidar_app_set_duty(uint16_t duty_permille);

/**
 * @brief Set closed-loop rotation frequency target [4..10 Hz] and re-enable auto regulation.
 */
bool lidar_app_set_target_hz(uint8_t target_hz);

/**
 * @brief Enable or disable binary scan/status streaming to nRF52840 over USART3.
 */
void lidar_app_set_stream(bool enabled);

/**
 * @brief Canettes detectees sur le dernier tour complet (repere capteur).
 *        Utiliser cans[0..count-1] seulement si status == LIDAR_CANS_VALID.
 */
lidar_cans_result_t lidar_app_get_cans(void);

/**
 * @brief Print LiDAR driver, motor, speed regulation and packet diagnostics to console.
 */
void lidar_app_print_diagnostics(void);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_APP_H */
