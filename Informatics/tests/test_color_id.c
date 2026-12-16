#include "color_id.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    assert(color_id_classify(1000, 600, 200, 200) == LOC_COLOR_RED);
    assert(color_id_classify(1000, 200, 600, 200) == LOC_COLOR_GREEN);
    assert(color_id_classify(1000, 200, 200, 600) == LOC_COLOR_BLUE);
    assert(color_id_classify(1000, 300, 300, 300) == LOC_COLOR_UNKNOWN);
    assert(color_id_classify(10, 600, 200, 200) == LOC_COLOR_UNKNOWN);   /* trop sombre */

    color_id_t c;
    color_id_reset(&c);
    for (int i = 0; i < 4; ++i) assert(!color_id_add(&c, LOC_COLOR_BLUE));
    assert(color_id_add(&c, LOC_COLOR_BLUE) && color_id_result(&c) == LOC_COLOR_BLUE);

    color_id_reset(&c);
    for (int i = 0; i < 14; ++i) assert(!color_id_add(&c, LOC_COLOR_UNKNOWN));
    assert(color_id_add(&c, LOC_COLOR_RED) && color_id_result(&c) == LOC_COLOR_UNKNOWN);
    puts("couleur : OK");
    return 0;
}
