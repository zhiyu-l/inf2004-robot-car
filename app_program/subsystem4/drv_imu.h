#include <stdbool.h>
#include <stdint.h>

#ifndef DRV_IMU_H
#define DRV_IMU_H

void drv_imu_init(void);
/* Robot-side magnetometer-only setup, returns false on I2C NACK/timeout. */
bool imu_magn_begin(void);

bool imu_accl_read(float *ax, float *ay, float *az);
bool imu_magn_probe(uint8_t ids[3]);
bool imu_magn_read(float *mx, float *my, float *mz);
bool imu_accl_config_ok(void);
bool imu_accl_reinit(void);

#endif