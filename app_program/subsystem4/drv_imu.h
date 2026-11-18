#include <stdbool.h>
#include <stdint.h>

#ifndef DRV_IMU_H
#define DRV_IMU_H

void drv_imu_init(void);
/* Wiring check, call BEFORE drv_imu_init(): reads SDA/SCL as plain
 * inputs with pull-ups.  1 = line high (idle bus, normal); 0 = something
 * holds it low (unpowered module, short, wrong pin). */
void imu_bus_line_levels(uint8_t *sda, uint8_t *scl);
/* Robot-side magnetometer-only setup, returns false on I2C NACK/timeout. */
bool imu_magn_begin(void);

bool imu_accl_read(float *ax, float *ay, float *az);
bool imu_magn_probe(uint8_t ids[3]);
bool imu_magn_read(float *mx, float *my, float *mz);
bool imu_accl_config_ok(void);
bool imu_accl_reinit(void);

#endif