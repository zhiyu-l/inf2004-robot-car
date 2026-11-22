#include <tm/tmonitor.h>
#include "drv_imu.h"
#include <stdint.h>
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "../hardware_pinmap/robot_imu_pinmap.h"

#if ROBOT_IMU_I2C_BUS == 0U
#define I2C_PORT i2c0
#else
#define I2C_PORT i2c1
#endif
#define I2C_SDA ROBOT_IMU_SDA_PIN
#define I2C_SCL ROBOT_IMU_SCL_PIN

#define accel 0x19
#define magn 0x1E

#define CTRL_REG1_A 0x20
#define CTRL_REG4_A 0x23
#define OUT_X_L_A 0x28
#define OUT_X_H_A 0x29

#define MR_REG_M 0X02
#define CRA_REG_M 0x00
#define OUT_X_H_M 0x03
#define OUT_X_L_M 0x04 

#define HPF_REG_A 0X21

#define IMU_I2C_TIMEOUT_US 10000 //equates to 10ms 

static void imu_accl_init(void)
{
    uint8_t reg4[2] = {CTRL_REG4_A, 0X80}; //reg4 because 80 = 1000 0000
    uint8_t reg2[2] = {HPF_REG_A, 0X00}; //no hpf on yet

    uint8_t areg1[2] = {CTRL_REG1_A, 0x47};
    /* Timeouts, not i2c_write_blocking(): with the IMU missing or a loose
     * wire, a blocking write can spin forever and starve every
     * lower-priority task (wifi_task stopped updating the link state). */
    (void)i2c_write_timeout_us(I2C_PORT, accel, areg1, 2, false, IMU_I2C_TIMEOUT_US);
    (void)i2c_write_timeout_us(I2C_PORT, accel, reg2, 2, false, IMU_I2C_TIMEOUT_US);
    (void)i2c_write_timeout_us(I2C_PORT, accel, reg4, 2, false, IMU_I2C_TIMEOUT_US);
}

static bool imu_magn_init(void)
{
    uint8_t mreg[2] = {MR_REG_M, 0x00};
    return i2c_write_timeout_us(I2C_PORT, magn, mreg, 2, false,
                                IMU_I2C_TIMEOUT_US) == 2;
}

static void imu_bus_init(void)
{
    i2c_init(I2C_PORT, 400 * 1000);

    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);

    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
}

/* Safe robot-side magnetometer-only startup: no blocking accelerometer writes.
 * The caller still verifies the H43 ID and monitors read errors. */
bool imu_magn_begin(void)
{
    imu_bus_init();
    return imu_magn_init();
}

void imu_bus_line_levels(uint8_t *sda, uint8_t *scl)
{
    gpio_init(I2C_SDA);
    gpio_init(I2C_SCL);
    gpio_set_dir(I2C_SDA, GPIO_IN);
    gpio_set_dir(I2C_SCL, GPIO_IN);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
    /* Let the pull-ups settle (~100 us; SDK timer lib is not linked). */
    for (volatile uint32_t i = 0U; i < 5000U; i++) {
    }
    *sda = gpio_get(I2C_SDA) ? 1U : 0U;
    *scl = gpio_get(I2C_SCL) ? 1U : 0U;
}

void drv_imu_init(void)
{
    imu_bus_init();
    imu_accl_init();
    (void)imu_magn_init();
}

bool imu_accl_read(float *ax, float *ay, float *az)
{
    if (ax == NULL || ay == NULL || az == NULL)
    {
        return false;
    }

    *ax = 0.0f;
    *ay = 0.0f;
    *az = 0.0f;

    uint8_t areg_add = OUT_X_L_A | 0x80; 
    uint8_t abyte_output[6];

    int written = i2c_write_timeout_us(I2C_PORT, accel, &areg_add, 1, true, IMU_I2C_TIMEOUT_US);
    
    if (written != 1)
    {
        return false;
    }

    int received = i2c_read_timeout_us(I2C_PORT, accel, abyte_output, 6, false, IMU_I2C_TIMEOUT_US);

    if (received != 6)
    {
        return false;
    }

    int16_t X_OUTPUT = (uint16_t)(abyte_output[1]) << 8 | abyte_output[0]; 
    int16_t Y_OUTPUT = (uint16_t)(abyte_output[3]) << 8 | abyte_output[2]; 
    int16_t Z_OUTPUT = (uint16_t)(abyte_output[5]) << 8 | abyte_output[4]; 
    
    int16_t Xa_OUTPUT = X_OUTPUT >> 6; 
    int16_t Ya_OUTPUT = Y_OUTPUT >> 6;
    int16_t Za_OUTPUT = Z_OUTPUT >> 6;

    *ax = Xa_OUTPUT * 0.004f;
    *ay = Ya_OUTPUT * 0.004f;
    *az = Za_OUTPUT * 0.004f;

    return true;
}


bool imu_accl_config_ok(void)
{
    uint8_t reg_addr = CTRL_REG1_A;
    uint8_t reg_value = 0;

    // Select register 0x20
    int written = i2c_write_timeout_us(
        I2C_PORT,
        accel,
        &reg_addr,
        1,
        true,
        IMU_I2C_TIMEOUT_US
    );

    if (written != 1)
    {
        return false;
    }

    // Read its current value
    int received = i2c_read_timeout_us(
        I2C_PORT,
        accel,
        &reg_value,
        1,
        false,
        IMU_I2C_TIMEOUT_US
    );

    if (received != 1)
    {
        return false;
    }

   // tm_printf((UB*)"[IMU CONFIG] register=0x%02x\n",(unsigned int)reg_value);

    return reg_value == 0x47;   
}


bool imu_accl_reinit(void)
{
    // Same configuration as initial startup
    uint8_t areg1[2] = {CTRL_REG1_A, 0x47};
    uint8_t reg2[2]  = {HPF_REG_A, 0x00};
    uint8_t reg4[2]  = {CTRL_REG4_A, 0x80};

    // Restore accelerometer configuration
    if (i2c_write_timeout_us(
            I2C_PORT, accel, areg1, 2,
            false, IMU_I2C_TIMEOUT_US) != 2)
    {
        return false;
    }

    if (i2c_write_timeout_us(
            I2C_PORT, accel, reg2, 2,
            false, IMU_I2C_TIMEOUT_US) != 2)
    {
        return false;
    }

    if (i2c_write_timeout_us(
            I2C_PORT, accel, reg4, 2,
            false, IMU_I2C_TIMEOUT_US) != 2)
    {
        return false;
    }

    // Confirm the accelerometer is configured again
    return imu_accl_config_ok();
}



// Read the three identification registers (0x0A-0x0C) from the
// LSM303DLHC-style magnetometer, without hanging if it is absent.
bool imu_magn_probe(uint8_t ids[3])
{
    uint8_t reg = 0x0AU;

    if (ids == NULL)
        return false;

    ids[0] = ids[1] = ids[2] = 0U;

    if (i2c_write_timeout_us(I2C_PORT, magn, &reg, 1, true,
                             IMU_I2C_TIMEOUT_US) != 1)
        return false;

    return i2c_read_timeout_us(I2C_PORT, magn, ids, 3, false,
                               IMU_I2C_TIMEOUT_US) == 3;
}

// The magnetic output is big-endian, ordered X, Z, Y.
// Returns false on failed I2C or a sensor overflow indication.
bool imu_magn_read(float *mx, float *my, float *mz)
{
    uint8_t reg = OUT_X_H_M;
    uint8_t data[6] = {0};

    if (mx == NULL || my == NULL || mz == NULL)
        return false;

    *mx = *my = *mz = 0.0f;
    /* Temporary diagnostic: check mode and data freshness
   BEFORE reading the magnetic output registers. */

    /* Do not read MODE here: reading it may assert HMC5883L LOCK. */
    uint8_t status_reg = 0x09U;
    uint8_t status_value = 0xFFU;
    bool status_ok =
        i2c_write_timeout_us(I2C_PORT, magn, &status_reg, 1,
                             true, IMU_I2C_TIMEOUT_US) == 1 &&
        i2c_read_timeout_us(I2C_PORT, magn, &status_value, 1,
                            false, IMU_I2C_TIMEOUT_US) == 1;

    tm_printf((UB*)"[MAG STATE] STATUS_OK=%u SR=%02X DRDY=%u LOCK=%u\n",
              (unsigned)status_ok, (unsigned)status_value,
              (unsigned)(status_value & 1U),
              (unsigned)((status_value >> 1) & 1U));

    if (i2c_write_timeout_us(I2C_PORT, magn, &reg, 1, true,
                             IMU_I2C_TIMEOUT_US) != 1)
        return false;

    if (i2c_read_timeout_us(I2C_PORT, magn, data, 6, false,
                            IMU_I2C_TIMEOUT_US) != 6)
        return false;

    /* Reading all six bytes clears a previous data-register lock.  Do
     * not use that potentially stale sample; the AUTO caller may retry
     * after the magnetometer produces a fresh conversion. */
    if (!status_ok || (status_value & 0x03U) != 0x01U) {
        tm_printf((UB*)"[MAG STATE] sample rejected (DRDY/LOCK); retry\n");
        return false;
    }

    int16_t x = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    int16_t z = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    int16_t y = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

    // 0xF000 (-4096) indicates magnetic overflow on this device family.
    if (x == -4096 || y == -4096 || z == -4096)
        return false;

    // Default +/-1.3 gauss gain: 1100 LSB/G (X/Y), 980 LSB/G (Z).
    *mx = (float)x / 1100.0f;
    *my = (float)y / 1100.0f;
    *mz = (float)z / 980.0f;
    return true;
}
