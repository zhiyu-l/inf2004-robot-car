/* Pico role-specific IMU pin map. Match the PHYSICAL wiring before flashing.
 * Client/controller: accelerometer GY-511 #1 on GP4 (SDA) / GP5 (SCL), I2C0.
 * Server/robot: compass GY-511 #2 on GP16 (SDA) / GP17 (SCL), I2C0
 * (GP16/GP17 still to be confirmed on the car hardware).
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
