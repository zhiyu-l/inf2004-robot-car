#ifndef ENCODER_H
#define ENCODER_H

#include <tk/tkernel.h>

typedef struct
{
    W left;
    W right;
} ENCODER_COUNTS;

ER encoder_init(void);
void encoder_get_counts(ENCODER_COUNTS *counts);

#endif /* ENCODER_H */