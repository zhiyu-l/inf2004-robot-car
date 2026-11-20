#ifndef ENCODER_H
#define ENCODER_H

#include <tk/tkernel.h>
#include <stdint.h>

/*
 * Bounded encoder-count representation.
 *
 * Each wheel:
 *     valid range = -32768 through +32767
 *     representation = signed 16-bit integer
 *
 * Counters are reset between motion commands.
 * Overflow must latch a fault instead of silently wrapping.
 */
#define ENCODER_COUNT_MIN    (-32767 - 1)
#define ENCODER_COUNT_MAX    (32767)

/*
 * Overflow fault masks.
 *
 * These are masks within one shared fault field,
 * not separate Boolean variables.
 */
#define ENCODER_FAULT_NONE              (0U)
#define ENCODER_FAULT_LEFT_OVERFLOW     (1U << 0)
#define ENCODER_FAULT_RIGHT_OVERFLOW    (1U << 1)

/*
 * Coherent snapshot of encoder application data.
 *
 * Meaningful fields:
 *     left   : 16 bits
 *     right  : 16 bits
 *     faults :  2 bits
 *
 * The compiler may add storage padding.
 * Do not use the raw struct layout as a wire format.
 */
typedef struct
{
    int16_t left;
    int16_t right;
    uint8_t faults : 2;
} ENCODER_COUNTS;

/* Compatibility name used by motion_control.c. */
typedef ENCODER_COUNTS encoder_counts_t;

/*
 * Initialise GPIO inputs, counters, fault bits, and interrupts.
 *
 * Returns E_OK on success, otherwise a kernel/BSP error.
 *
 * Current driver restriction:
 *     Initialise and access from the same core.
 *     Use SMP=0 for the isolated bench test.
 */
ER encoder_init(void);

/*
 * Obtain a coherent snapshot of both counts and fault bits.
 *
 * counts must point to a valid ENCODER_COUNTS object.
 * Implementation must synchronise access with the encoder ISR.
 */
void encoder_get_counts(ENCODER_COUNTS *counts);

/*
 * Reset both counts and clear the latched overflow fault bits.
 *
 * Call with motors stopped and from the same core that
 * initialised the driver.
 *
 * Implementation must synchronise access with the encoder ISR.
 */
void encoder_reset_counts(void);

/*
 * Signed edge totals per wheel since encoder_init().
 * Unlike the per-command counts, these are never cleared by
 * encoder_reset_counts(); callers take differences between samples.
 * Same-core, single-owner task context, as encoder_get_counts().
 */
void encoder_get_odometer(int32_t *left, int32_t *right);

#endif /* ENCODER_H */