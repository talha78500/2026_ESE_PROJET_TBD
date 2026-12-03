#ifndef BSP_LIDAR_G4_H
#define BSP_LIDAR_G4_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Interrupt handler for USART1 LiDAR RX ring buffer (called from USART1_IRQHandler).
 */
void bsp_lidar_uart_irq_handler(void);

/**
 * @brief Returns total UART hardware/ring-buffer errors observed since init.
 */
uint32_t bsp_lidar_g4_get_uart_errors(void);

/**
 * @brief Returns total bytes dropped due to software ring buffer saturation.
 */
uint32_t bsp_lidar_g4_get_ring_drops(void);

/**
 * @brief Returns true when the LiDAR UART BSP is initialized and receiving.
 */
bool bsp_lidar_g4_is_ready(void);

/**
 * @brief Returns total USART1_IRQHandler invocations and raw bytes pushed by ISR.
 */
uint32_t bsp_lidar_g4_get_irq_count(void);
uint32_t bsp_lidar_g4_get_isr_rx_bytes(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LIDAR_G4_H */
