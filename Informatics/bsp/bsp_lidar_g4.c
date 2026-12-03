#include "bsp_lidar.h"
#include "bsp_lidar_g4.h"
#include "stm32g4xx_hal.h"

#include <string.h>

extern UART_HandleTypeDef huart1;

#define BSP_LIDAR_RING_SIZE 1024U
#define BSP_LIDAR_RING_MASK (BSP_LIDAR_RING_SIZE - 1U)

static uint8_t s_rx_ring[BSP_LIDAR_RING_SIZE];
/* SPSC indices shared between USART1_IRQHandler (producer) and RobotTask (consumer). */
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static volatile uint32_t s_rx_bytes = 0U;
static volatile uint32_t s_irq_count = 0U;
static volatile uint32_t s_uart_errors = 0U;
static volatile uint32_t s_ring_drops = 0U;
static volatile bool s_fault_latched = false;
static bool s_initialized = false;

static void drain_hardware_rx(void)
{
    for (uint32_t i = 0U; i < 32U; ++i) {
        if ((USART1->ISR & USART_ISR_RXNE_RXFNE) == 0U) {
            break;
        }
        (void)USART1->RDR;
    }
}

int bsp_lidar_init(void)
{
    if (huart1.Instance != USART1) {
        return -1;
    }

    HAL_NVIC_DisableIRQ(USART1_IRQn);
    CLEAR_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
    CLEAR_BIT(USART1->CR3, USART_CR3_EIE);

    __HAL_UART_ENABLE(&huart1);
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF |
                  USART_ICR_PECF | USART_ICR_IDLECF;
    drain_hardware_rx();

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_bytes = 0U;
    s_irq_count = 0U;
    s_uart_errors = 0U;
    s_ring_drops = 0U;
    s_fault_latched = false;
    s_initialized = true;

    HAL_NVIC_SetPriority(USART1_IRQn, 2U, 0U);
    HAL_NVIC_ClearPendingIRQ(USART1_IRQn);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    SET_BIT(USART1->CR3, USART_CR3_EIE);
    SET_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
    return 0;
}

void bsp_lidar_deinit(void)
{
    CLEAR_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
    CLEAR_BIT(USART1->CR3, USART_CR3_EIE);
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    s_initialized = false;
}

void bsp_lidar_process(void)
{
    if (!s_initialized) {
        return;
    }

    if (s_fault_latched) {
        s_fault_latched = false;
    }

    /* Keep RXNE interrupt enabled in case HAL state was touched elsewhere. */
    if ((USART1->CR1 & USART_CR1_RXNEIE_RXFNEIE) == 0U) {
        SET_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
    }
}

int bsp_lidar_read(uint8_t *buffer, size_t capacity, size_t *received)
{
    if (received == NULL || (buffer == NULL && capacity > 0U)) {
        return -1;
    }

    *received = 0U;
    if (!s_initialized || capacity == 0U) {
        return 0;
    }

    uint16_t head = s_rx_head;
    __DMB();
    uint16_t tail = s_rx_tail;
    size_t count = 0U;

    while ((tail != head) && (count < capacity)) {
        buffer[count++] = s_rx_ring[tail];
        tail = (uint16_t)((tail + 1U) & BSP_LIDAR_RING_MASK);
    }

    if (count > 0U) {
        __DMB();
        s_rx_tail = tail;
    }

    *received = count;
    return 0;
}

bsp_lidar_stats_t bsp_lidar_get_stats(void)
{
    bsp_lidar_stats_t stats;
    memset(&stats, 0, sizeof(stats));
    return stats;
}

uint32_t bsp_lidar_g4_get_uart_errors(void)
{
    return s_uart_errors;
}

uint32_t bsp_lidar_g4_get_ring_drops(void)
{
    return s_ring_drops;
}

bool bsp_lidar_g4_is_ready(void)
{
    return s_initialized;
}

uint32_t bsp_lidar_g4_get_irq_count(void)
{
    return s_irq_count;
}

uint32_t bsp_lidar_g4_get_isr_rx_bytes(void)
{
    return s_rx_bytes;
}

void bsp_lidar_uart_irq_handler(void)
{
    s_irq_count++;
    uint32_t isr = USART1->ISR;
    const uint32_t err_mask = USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE;

    if ((isr & err_mask) != 0U) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        s_uart_errors++;
        s_fault_latched = true;
    }

    if (!s_initialized) {
        drain_hardware_rx();
        return;
    }

    for (uint32_t guard = 0U; guard < 16U; ++guard) {
        if ((USART1->ISR & USART_ISR_RXNE_RXFNE) == 0U) {
            break;
        }
        uint8_t byte = (uint8_t)(USART1->RDR & 0xFFU);
        uint16_t head = s_rx_head;
        uint16_t next = (uint16_t)((head + 1U) & BSP_LIDAR_RING_MASK);
        if (next != s_rx_tail) {
            s_rx_ring[head] = byte;
            __DMB();
            s_rx_head = next;
            s_rx_bytes++;
        } else {
            s_ring_drops++;
        }
    }
}
