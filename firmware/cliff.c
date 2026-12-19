#include "cliff.h"

// floor sensor calibration for our field, sensors L, FL, FR, R
//          floor max   white min   black max
// L        2468        2772        277
// FL       2434        2790        157
// FR       2194        2764        94
// R        2470        2779        26
static const int edge_above[4] = {2620, 2610, 2480, 2625}; // halfway floor to white
static const int hole_below[4] = {800, 800, 800, 800}; // far under any floor reading

#define EDGE_READS 3 // white tape must show up this many reads in a row
#define HOLE_READS 2

static int edge_count[4], hole_count[4];

contact_t cliff_read(oi_t *base) {
    contact_t c = {0, 0, 0};
    int value[4], i;

    value[0] = base->cliffLeftSignal;
    value[1] = base->cliffFrontLeftSignal;
    value[2] = base->cliffFrontRightSignal;
    value[3] = base->cliffRightSignal;

    for (i = 0; i < 4; i++) {
        hole_count[i] = value[i] < hole_below[i] ? hole_count[i] + 1 : 0;
        edge_count[i] = value[i] > edge_above[i] ? edge_count[i] + 1 : 0;
        if (hole_count[i] >= HOLE_READS) {
            c.hole |= 1 << i;
        } else if (edge_count[i] >= EDGE_READS) {
            c.edge |= 1 << i;
        }
    }
    c.bump = base->bumpLeft | (base->bumpRight << 1);
    return c;
}

void cliff_limits(int hole[4], int edge[4]) {
    int i;
    for (i = 0; i < 4; i++) {
        hole[i] = hole_below[i];
        edge[i] = edge_above[i];
    }
}
