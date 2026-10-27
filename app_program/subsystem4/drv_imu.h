#ifndef DRV_IMU_H
#define DRV_IMU_H

/* Initialize the Pico I2C hardware and sensor registers */
void drv_imu_init(void);

/* Sensor read functions */
void imu_accl_read(float *ax, float *ay, float *az);
void imu_magn_read(float *mx, float *my, float *mz);

#endif