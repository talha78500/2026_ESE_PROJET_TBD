#include "color_id.h"
#include "color.h"

static bool dominates(uint16_t a, uint16_t b)
{
    return (uint32_t)a * 100U > (uint32_t)b * (100U + COLOR_RATIO_PCT);
}

loc_color_t color_id_classify(uint16_t clear, uint16_t red, uint16_t green, uint16_t blue)
{
    if (clear < COLOR_CLEAR_MIN || clear >= COLOR_CLEAR_MAX) return LOC_COLOR_UNKNOWN;
    if (dominates(blue, red) && dominates(blue, green)) return LOC_COLOR_BLUE;

    switch (color_classify(clear, red, green)) {
    case COLOR_RED:   return LOC_COLOR_RED;
    case COLOR_GREEN: return LOC_COLOR_GREEN;
    default:          return LOC_COLOR_UNKNOWN;
    }
}

void color_id_reset(color_id_t *me)
{
    *me = (color_id_t){ {0}, 0 };
}

bool color_id_add(color_id_t *me, loc_color_t color)
{
    ++me->total;
    ++me->votes[color];
    uint8_t valid = (uint8_t)(me->total - me->votes[LOC_COLOR_UNKNOWN]);
    return valid >= COLOR_ID_SAMPLES || me->total >= COLOR_ID_MAX_TRIES;
}

loc_color_t color_id_result(const color_id_t *me)
{
    loc_color_t best = LOC_COLOR_UNKNOWN;
    uint8_t best_votes = 0;
    bool tie = false;
    for (int c = LOC_COLOR_RED; c <= LOC_COLOR_BLUE; ++c) {
        if (me->votes[c] > best_votes) { best = (loc_color_t)c; best_votes = me->votes[c]; tie = false; }
        else if (me->votes[c] == best_votes) { tie = true; }
    }
    return (tie || best_votes < COLOR_ID_MIN_VOTES) ? LOC_COLOR_UNKNOWN : best;
}
