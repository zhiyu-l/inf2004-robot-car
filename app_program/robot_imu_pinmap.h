/* Pico role-specific IMU pin map. Match the PHYSICAL wiring before flashing.
 * Client/controller: existing accelerometer GY-511 #1 on GP2/GP3, I2C1.
 * Server/robot: compass GY-511 #2 on GP16/GP17, I2C0.
 * Pins are compile-time constants, not runtime application state.
 */
#ifndef ROBOT_IMU_PINMAP_H
#define ROBOT_IMU_PINMAP_H

#if defined(TM_REST_SERVER) && TM_REST_SERVER
#define ROBOT_IMU_I2C_BUS 0U
#define ROBOT_IMU_SDA_PIN 16U
#define ROBOT_IMU_SCL_PIN 17U
#else
#define ROBOT_IMU_I2C_BUS 0U
#define ROBOT_IMU_SDA_PIN 4U
#define ROBOT_IMU_SCL_PIN 5U
#endif

#endif
