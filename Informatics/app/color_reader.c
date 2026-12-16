#include "color_reader.h"

#include "apds9960.h"
#include "color_id.h"

#define SAMPLE_PERIOD_MS 110U   /* une mesure du capteur dure environ 103 ms */

extern I2C_HandleTypeDef hi2c1;   /* defini dans main.c */

static apds9960_t s_sensor;
static bool       s_ready;
static color_id_t s_votes;
static uint32_t   s_next_ms;
static bool       s_skip;         /* la premiere mesure date d'avant l'arret */

static bool ensure_ready(void)
{
    if (!s_ready) s_ready = apds9960_init(&s_sensor, &hi2c1);
    return s_ready;
}

bool color_reader_start(uint32_t now_ms)
{
    if (!ensure_ready()) return false;
    color_id_reset(&s_votes);
    s_skip = true;
    s_next_ms = now_ms + SAMPLE_PERIOD_MS;
    return true;
}

bool color_reader_poll(uint32_t now_ms, loc_color_t *color)
{
    if ((int32_t)(now_ms - s_next_ms) < 0) return false;
    s_next_ms = now_ms + SAMPLE_PERIOD_MS;

    apds9960_rgbc_t v;
    bool ok = apds9960_read_rgbc(&s_sensor, &v);
    if (s_skip) { s_skip = false; return false; }

    loc_color_t c = ok ? color_id_classify(v.clear, v.red, v.green, v.blue)
                       : LOC_COLOR_UNKNOWN;
    if (!color_id_add(&s_votes, c)) return false;
    *color = color_id_result(&s_votes);
    return true;
}

bool color_reader_raw(uint16_t *clear, uint16_t *red, uint16_t *green, uint16_t *blue)
{
    apds9960_rgbc_t v;
    if (!ensure_ready() || !apds9960_read_rgbc(&s_sensor, &v)) return false;
    *clear = v.clear; *red = v.red; *green = v.green; *blue = v.blue;
    return true;
}
