#ifndef CLIFF_H_
#define CLIFF_H_

#include "open_interface.h"

typedef struct {
    int hole;  // bits: 0 left, 1 front left, 2 front right, 3 right
    int edge;  // same bits, white boundary tape
    int bump;  // bit 0 left, bit 1 right
} contact_t;

contact_t cliff_read(oi_t *base);
void cliff_limits(int hole[4], int edge[4]);

#endif
