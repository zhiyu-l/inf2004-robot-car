#include <stdint.h>
typedef struct {int16_t left,right;uint8_t faults:2;} ENCODER_COUNTS;
void encoder_get_counts(ENCODER_COUNTS *c);
void encoder_reset_counts(void);
void encoder_get_odometer(int32_t *l,int32_t *r);
