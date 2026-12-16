#include "lidar_app.h"

#include "bsp_lidar.h"
#include "bsp_lidar_g4.h"
#include "bsp_lidar_motor.h"
#include "lidar.h"
#include "motor.h"
#include "power.h"
#include "ia_drive.h"
#include "stm32g4xx_hal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart3;

/* Wire framing over USART3 -> nRF52840 -> BLE_EVT_LIDAR_DATA */
#define LIDAR_FRAME_SOF0            0xA5U
#define LIDAR_FRAME_SOF1            0xD5U
#define LIDAR_FRAME_KIND_SCAN_CHUNK 0x01U
#define LIDAR_FRAME_KIND_STATUS     0x02U

#define LIDAR_APP_MAX_SCAN_POINTS   600U
#define LIDAR_CHUNK_MAX_POINTS      14U
#define LIDAR_CHUNK_INTERVAL_MS     15U
#define LIDAR_STATUS_MOVE_MS        150U
#define LIDAR_STATUS_RUN_MS         400U
#define LIDAR_STATUS_IDLE_MS        1200U

#define LIDAR_MOTOR_START_DUTY      350U
#define LIDAR_MOTOR_MIN_DUTY        180U
#define LIDAR_MOTOR_MAX_DUTY        900U
#define LIDAR_DEFAULT_TARGET_HZ     5U
#define LIDAR_STALL_TIMEOUT_MS      2500U

typedef struct {
    uint16_t angle_cdeg; /* [0..35999] -> 0.00..359.99 deg */
    uint16_t dist_mm;    /* > 0 detected distance in mm */
} lidar_compact_pt_t;

static lidar_compact_pt_t s_collect_pts[LIDAR_APP_MAX_SCAN_POINTS];
static uint16_t s_collect_count = 0U;
static uint16_t s_collect_raw_count = 0U;
static bool s_collect_truncated = false;

static lidar_compact_pt_t s_tx_pts[LIDAR_APP_MAX_SCAN_POINTS];
static uint16_t s_tx_total = 0U;
static uint16_t s_tx_sent = 0U;
static uint16_t s_tx_scan_id = 0U;
static uint16_t s_tx_period_ms = 0U;
static bool s_tx_truncated = false;
static bool s_tx_active = false;

static bool s_initialized = false;
static bool s_running = false;
static bool s_stream_enabled = true;
static bool s_auto_speed = true;

static uint16_t s_duty_permille = 0U;
static uint16_t s_target_period_ms = 1000U / LIDAR_DEFAULT_TARGET_HZ;
static uint16_t s_last_period_ms = 0U;
static uint16_t s_last_scan_pts = 0U;
static uint16_t s_last_scan_raw_pts = 0U;
static uint16_t s_scan_counter = 0U;
static uint32_t s_scans_skipped_tx = 0U;

static uint32_t s_last_rev_tick_ms = 0U;
static uint32_t s_start_tick_ms = 0U;
static uint8_t s_rev_ctrl_div = 0U;
static uint32_t s_next_chunk_tick_ms = 0U;
static uint32_t s_next_status_tick_ms = 0U;
static uint32_t s_last_losses = 0U;

static void put_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8U) & 0xFFU);
}

static int16_t clamp_f_to_i16(float v)
{
    long r = lroundf(v);
    if (r > 32767L) return 32767;
    if (r < -32768L) return -32768;
    return (int16_t)r;
}

static void put_u32_le(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((val >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((val >> 24U) & 0xFFU);
}

static uint16_t normalize_angle_cdeg(float angle_deg)
{
    while (angle_deg < 0.0f) {
        angle_deg += 360.0f;
    }
    while (angle_deg >= 360.0f) {
        angle_deg -= 360.0f;
    }
    uint32_t cdeg = (uint32_t)(angle_deg * 100.0f + 0.5f);
    if (cdeg >= 36000U) {
        cdeg %= 36000U;
    }
    return (uint16_t)cdeg;
}

static void send_wire_frame(uint8_t kind, const uint8_t *payload, uint16_t payload_len)
{
    if (huart3.Instance != USART3 || payload_len > 96U) {
        return;
    }

    uint8_t frame[102U];
    frame[0] = LIDAR_FRAME_SOF0;
    frame[1] = LIDAR_FRAME_SOF1;
    frame[2] = kind;
    put_u16_le(&frame[3], payload_len);

    if (payload_len > 0U && payload != NULL) {
        memcpy(&frame[5], payload, payload_len);
    }

    uint8_t chk = 0U;
    for (uint16_t i = 2U; i < (uint16_t)(5U + payload_len); ++i) {
        chk ^= frame[i];
    }
    frame[5U + payload_len] = chk;

    (void)HAL_UART_Transmit(&huart3, frame, (uint16_t)(6U + payload_len), 25U);
}

static void send_status_frame(void)
{
    lidar_stats_t stats = lidar_get_stats();
    const power_info_t *pwr = power_get_info();
    const motor_odom_t *odom = motor_get_odom();

    int16_t odom_x = (odom != NULL) ? clamp_f_to_i16(odom->x_mm) : 0;
    int16_t odom_y = (odom != NULL) ? clamp_f_to_i16(odom->y_mm) : 0;
    int16_t odom_theta = (odom != NULL) ? clamp_f_to_i16(odom->theta_deg * 100.0f) : 0;

    uint8_t payload[32];
    payload[0] = s_running ? 1U : 0U;
    payload[1] = s_stream_enabled ? 1U : 0U;
    payload[2] = s_auto_speed ? 1U : 0U;
    payload[3] = (pwr != NULL && pwr->is_5v_active) ? 1U : 0U;
    put_u16_le(&payload[4], s_duty_permille);
    put_u16_le(&payload[6], s_last_period_ms);
    put_u16_le(&payload[8], s_target_period_ms);
    put_u16_le(&payload[10], s_last_scan_pts);
    put_u32_le(&payload[12], stats.valid_packets);
    put_u32_le(&payload[16], stats.rejected_packets);
    put_u32_le(&payload[20], bsp_lidar_g4_get_uart_errors());
    put_u16_le(&payload[24], (uint16_t)odom_x);
    put_u16_le(&payload[26], (uint16_t)odom_y);
    put_u16_le(&payload[28], (uint16_t)odom_theta);
    payload[30] = motor_is_moving() ? 1U : 0U;
    payload[31] = 0U;

    send_wire_frame(LIDAR_FRAME_KIND_STATUS, payload, (uint16_t)sizeof(payload));
}

static void send_next_scan_chunk(void)
{
    if (!s_tx_active || s_tx_sent >= s_tx_total) {
        s_tx_active = false;
        return;
    }

    uint16_t remaining = (uint16_t)(s_tx_total - s_tx_sent);
    uint8_t chunk_pts = (remaining > LIDAR_CHUNK_MAX_POINTS)
                            ? (uint8_t)LIDAR_CHUNK_MAX_POINTS
                            : (uint8_t)remaining;

    uint8_t payload[10U + (LIDAR_CHUNK_MAX_POINTS * 4U)];
    put_u16_le(&payload[0], s_tx_scan_id);
    put_u16_le(&payload[2], s_tx_total);
    put_u16_le(&payload[4], s_tx_sent);
    payload[6] = chunk_pts;
    payload[7] = s_tx_truncated ? 1U : 0U;
    put_u16_le(&payload[8], s_tx_period_ms);

    for (uint8_t i = 0U; i < chunk_pts; ++i) {
        const lidar_compact_pt_t *pt = &s_tx_pts[s_tx_sent + i];
        size_t off = 10U + ((size_t)i * 4U);
        put_u16_le(&payload[off], pt->angle_cdeg);
        put_u16_le(&payload[off + 2U], pt->dist_mm);
    }

    send_wire_frame(LIDAR_FRAME_KIND_SCAN_CHUNK, payload,
                    (uint16_t)(10U + ((uint16_t)chunk_pts * 4U)));

    s_tx_sent = (uint16_t)(s_tx_sent + chunk_pts);
    if (s_tx_sent >= s_tx_total) {
        s_tx_active = false;
    }
}

static void regulate_motor_speed(uint32_t period_ms)
{
    if (period_ms >= 40U && period_ms <= 3000U) {
        s_last_period_ms = (uint16_t)period_ms;
    } else {
        return;
    }

    if (!s_running || !s_auto_speed) {
        return;
    }

    s_rev_ctrl_div++;
    if (s_rev_ctrl_div < 2U) {
        return;
    }
    s_rev_ctrl_div = 0U;

    int32_t err = (int32_t)period_ms - (int32_t)s_target_period_ms;
    if (err >= -6 && err <= 6) {
        return;
    }

    int32_t step = err / 10;
    if (step == 0) {
        step = (err > 0) ? 2 : -2;
    } else if (step > 25) {
        step = 25;
    } else if (step < -25) {
        step = -25;
    }

    int32_t next_duty = (int32_t)s_duty_permille + step;
    if (next_duty < (int32_t)LIDAR_MOTOR_MIN_DUTY) {
        next_duty = (int32_t)LIDAR_MOTOR_MIN_DUTY;
    } else if (next_duty > (int32_t)LIDAR_MOTOR_MAX_DUTY) {
        next_duty = (int32_t)LIDAR_MOTOR_MAX_DUTY;
    }

    if ((uint16_t)next_duty != s_duty_permille) {
        s_duty_permille = (uint16_t)next_duty;
        bsp_lidar_motor_set_duty(s_duty_permille);
    }
}

static void finalize_completed_scan(uint32_t now_ms)
{
    if (s_last_rev_tick_ms != 0U) {
        uint32_t dt = now_ms - s_last_rev_tick_ms;
        regulate_motor_speed(dt);
    }
    s_last_rev_tick_ms = now_ms;
    s_start_tick_ms = now_ms;

    if (s_collect_raw_count > 0U || s_collect_count > 0U) {
        s_last_scan_pts = s_collect_count;
        s_last_scan_raw_pts = s_collect_raw_count;
        s_scan_counter++;

        if (s_stream_enabled && s_collect_count > 0U) {
            if (!s_tx_active) {
                memcpy(s_tx_pts, s_collect_pts,
                       (size_t)s_collect_count * sizeof(lidar_compact_pt_t));
                s_tx_total = s_collect_count;
                s_tx_sent = 0U;
                s_tx_scan_id = s_scan_counter;
                s_tx_period_ms = s_last_period_ms;
                s_tx_truncated = s_collect_truncated;
                s_tx_active = true;
            } else {
                s_scans_skipped_tx++;
            }
        }
    }

    s_collect_count = 0U;
    s_collect_raw_count = 0U;
    s_collect_truncated = false;

    ia_drive_lidar_scan_end();   /* IA : fin de tour -> 16 secteurs a jour */
}

static void collect_point(const lidar_point_t *pt, uint32_t now_ms)
{
    if (pt->starts_rotation) {
        finalize_completed_scan(now_ms);
    }

    if (s_collect_raw_count < 0xFFFFU) {
        s_collect_raw_count++;
    }

    if (pt->distance_mm <= 0.0f) {
        return;
    }

    ia_drive_lidar_point(pt->angle_deg, pt->distance_mm);   /* IA : point valide */

    if (s_collect_count < LIDAR_APP_MAX_SCAN_POINTS) {
        uint32_t dist = (uint32_t)(pt->distance_mm + 0.5f);
        if (dist == 0U) {
            dist = 1U;
        } else if (dist > 65535U) {
            dist = 65535U;
        }
        s_collect_pts[s_collect_count].angle_cdeg = normalize_angle_cdeg(pt->angle_deg);
        s_collect_pts[s_collect_count].dist_mm = (uint16_t)dist;
        s_collect_count++;
    } else {
        s_collect_truncated = true;
    }
}

bool lidar_app_init(void)
{
    lidar_init();
    bool uart_ok = (bsp_lidar_init() == 0) && bsp_lidar_g4_is_ready();
    bool pwm_ok = (bsp_lidar_motor_start() == 0);
    bsp_lidar_motor_set_duty(0U);

    if (!uart_ok || !pwm_ok) {
        printf("[LIDAR] Echec init (uart=%d pwm=%d)\r\n", uart_ok ? 1 : 0, pwm_ok ? 1 : 0);
    }

    s_collect_count = 0U;
    s_collect_raw_count = 0U;
    s_collect_truncated = false;
    s_tx_active = false;
    s_running = false;
    s_stream_enabled = true;
    s_auto_speed = true;
    s_duty_permille = 0U;
    s_target_period_ms = 1000U / LIDAR_DEFAULT_TARGET_HZ;
    s_last_period_ms = 0U;
    s_last_scan_pts = 0U;
    s_last_scan_raw_pts = 0U;
    s_last_rev_tick_ms = 0U;
    s_start_tick_ms = HAL_GetTick();
    s_next_chunk_tick_ms = s_start_tick_ms;
    s_next_status_tick_ms = s_start_tick_ms + 500U;
    s_initialized = uart_ok && pwm_ok;
    return s_initialized;
}

void lidar_app_process(void)
{
    if (!s_initialized) {
        return;
    }

    uint32_t now_ms = HAL_GetTick();
    bsp_lidar_process();

    /* Des octets ou des points perdus rendent le tour en cours inexploitable. */
    uint32_t losses = lidar_get_stats().dropped_points +
                      bsp_lidar_g4_get_ring_drops() +
                      bsp_lidar_g4_get_uart_errors();
    if (losses != s_last_losses) {
        s_last_losses = losses;
        lidar_cans_reset();
    }

    /* Drain ring buffer cleanly even after transient burst without overflowing lidar queue. */
    for (uint32_t pass = 0U; pass < 4U; ++pass) {
        int rc = lidar_process();
        if (rc < 0) {
            lidar_cans_reset();
        }
        lidar_point_t pt;
        while (lidar_get_point(&pt)) {
            collect_point(&pt, now_ms);
            lidar_cans_feed(&pt, now_ms);   /* y compris les retours manquants */
        }
        if (rc <= 0) {
            break;
        }
    }

    /* Gentle anti-stall ramp if motor commanded ON but zero index transitions observed. */
    if (s_running && s_auto_speed && (now_ms - s_start_tick_ms) > LIDAR_STALL_TIMEOUT_MS) {
        s_start_tick_ms = now_ms;
        if (s_duty_permille < 650U) {
            s_duty_permille = (uint16_t)(s_duty_permille + 25U);
            bsp_lidar_motor_set_duty(s_duty_permille);
        }
    }

    if (s_stream_enabled && s_tx_active && (int32_t)(now_ms - s_next_chunk_tick_ms) >= 0) {
        s_next_chunk_tick_ms = now_ms + LIDAR_CHUNK_INTERVAL_MS;
        send_next_scan_chunk();
    }

    if (s_stream_enabled && (int32_t)(now_ms - s_next_status_tick_ms) >= 0) {
        uint32_t period = motor_is_moving()
                              ? LIDAR_STATUS_MOVE_MS
                              : (s_running ? LIDAR_STATUS_RUN_MS : LIDAR_STATUS_IDLE_MS);
        s_next_status_tick_ms = now_ms + period;
        send_status_frame();
    }
}

bool lidar_app_start(void)
{
    if (!s_initialized) {
        if (!lidar_app_init()) {
            return false;
        }
    }

    s_collect_count = 0U;
    s_collect_raw_count = 0U;
    s_collect_truncated = false;
    s_tx_active = false;
    s_last_rev_tick_ms = 0U;
    s_rev_ctrl_div = 0U;
    s_start_tick_ms = HAL_GetTick();
    lidar_cans_reset();

    s_auto_speed = true;
    s_stream_enabled = true;
    s_running = true;
    s_duty_permille = LIDAR_MOTOR_START_DUTY;
    bsp_lidar_motor_set_duty(s_duty_permille);

    s_next_status_tick_ms = s_start_tick_ms;
    return true;
}

void lidar_app_stop(void)
{
    s_running = false;
    s_tx_active = false;
    s_duty_permille = 0U;
    bsp_lidar_motor_set_duty(0U);
    lidar_cans_reset();
    if (s_initialized) {
        s_next_status_tick_ms = HAL_GetTick();
    }
}

bool lidar_app_set_duty(uint16_t duty_permille)
{
    if (!s_initialized) {
        if (!lidar_app_init()) {
            return false;
        }
    }
    if (duty_permille > 1000U) {
        return false;
    }

    s_auto_speed = false;
    s_duty_permille = duty_permille;
    s_running = (duty_permille > 0U);
    if (!s_running) {
        s_tx_active = false;
        lidar_cans_reset();
    } else {
        s_last_rev_tick_ms = 0U;
        s_start_tick_ms = HAL_GetTick();
    }
    bsp_lidar_motor_set_duty(s_duty_permille);
    s_next_status_tick_ms = HAL_GetTick();
    return true;
}

bool lidar_app_set_target_hz(uint8_t target_hz)
{
    if (target_hz < 4U || target_hz > 10U) {
        return false;
    }
    s_target_period_ms = (uint16_t)(1000U / target_hz);
    s_auto_speed = true;
    if (!s_running) {
        return lidar_app_start();
    }
    s_next_status_tick_ms = HAL_GetTick();
    return true;
}

void lidar_app_set_stream(bool enabled)
{
    s_stream_enabled = enabled;
    if (!enabled) {
        s_tx_active = false;
    } else if (s_initialized) {
        s_next_status_tick_ms = HAL_GetTick();
    }
}

lidar_cans_result_t lidar_app_get_cans(void)
{
    return lidar_cans_get_result(HAL_GetTick());
}

void lidar_app_print_diagnostics(void)
{
    lidar_stats_t stats = lidar_get_stats();
    const power_info_t *pwr = power_get_info();
    float meas_hz = (s_last_period_ms > 0U) ? (1000.0f / (float)s_last_period_ms) : 0.0f;
    float target_hz = (s_target_period_ms > 0U) ? (1000.0f / (float)s_target_period_ms) : 0.0f;

    printf("\r\n============= DIAGNOSTIC LIDAR (YDLIDAR X2) =============\r\n");
    printf("Etat moteur   : %s | Mode vitesse : %s | PWM : %u / 1000\r\n",
           s_running ? "ACTIF" : "ARRETE",
           s_auto_speed ? "AUTO" : "MANUEL",
           s_duty_permille);
    printf("Rotation      : %.2f Hz (%u ms) | Cible : %.1f Hz (%u ms)\r\n",
           (double)meas_hz, s_last_period_ms, (double)target_hz, s_target_period_ms);
    printf("Alimentation  : Boost 5V = %s\r\n",
           (pwr != NULL && pwr->is_5v_active) ? "ACTIF" : "INACTIF (tapez 'boost' si batterie)");
    printf("Dernier scan  : %u pts detectes / %u bruts | Scans=%u (ignoresTX=%lu)\r\n",
           s_last_scan_pts, s_last_scan_raw_pts, s_scan_counter,
           (unsigned long)s_scans_skipped_tx);
    printf("Paquets       : valides=%lu rejetes=%lu | pts=%lu drops=%lu\r\n",
           (unsigned long)stats.valid_packets, (unsigned long)stats.rejected_packets,
           (unsigned long)stats.decoded_points, (unsigned long)stats.dropped_points);
    printf("UART1 (PC5)   : rx=%lu B (ISR=%lu, irq=%lu) | errUART=%lu | ringDrops=%lu | StreamBLE=%s\r\n",
           (unsigned long)stats.received_bytes,
           (unsigned long)bsp_lidar_g4_get_isr_rx_bytes(),
           (unsigned long)bsp_lidar_g4_get_irq_count(),
           (unsigned long)bsp_lidar_g4_get_uart_errors(),
           (unsigned long)bsp_lidar_g4_get_ring_drops(),
           s_stream_enabled ? "ON" : "OFF");
    printf("HW DBG        : PC5=%u MOD=%lu AF=%lu | CR1=0x%04lX ISR=0x%04lX BRR=%lu | TIM8 CCR=%lu/%lu BDTR=0x%04lX\r\n",
           (unsigned)((GPIOC->IDR & GPIO_PIN_5) ? 1U : 0U),
           (unsigned long)((GPIOC->MODER >> 10U) & 0x03U),
           (unsigned long)((GPIOC->AFR[0] >> 20U) & 0x0FU),
           (unsigned long)(USART1->CR1 & 0xFFFFU),
           (unsigned long)(USART1->ISR & 0xFFFFU),
           (unsigned long)(USART1->BRR & 0xFFFFU),
           (unsigned long)TIM8->CCR1,
           (unsigned long)TIM8->ARR,
           (unsigned long)(TIM8->BDTR & 0xFFFFU));
    printf("==========================================================\r\n");
}
