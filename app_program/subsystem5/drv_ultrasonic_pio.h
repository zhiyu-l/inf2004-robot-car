#ifndef S5_DRV_ULTRASONIC_PIO_H
#define S5_DRV_ULTRASONIC_PIO_H

#include <stdint.h>

#if defined(TM_WIFI_CYW43)
int s5_ultrasonic_pio_init(unsigned int echo_pin);
int s5_ultrasonic_pio_start(void);
int s5_ultrasonic_pio_read(uint32_t *captured_count);
void s5_ultrasonic_pio_stop(void);
#endif

#endif
