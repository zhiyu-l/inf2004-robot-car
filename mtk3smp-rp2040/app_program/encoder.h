#ifndef ENCODER_H
#define ENCODER_H

#include <tk/tkernel.h>

typedef struct
{
    W left;
    W right;
} encoder_counts_t;

ER encoder_init(void);
void encoder_get_counts(encoder_counts_t *p_counts);
void encoder_reset_counts(void);

#endif /* ENCODER_H */