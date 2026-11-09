#include <tm/tmonitor.h>
#include "drv_imu.h"
#include <stdint.h>
#include "hardware/i2c.h"
#include "hardware/gpio.h"

#define I2C_PORT i2c1
#define I2C_SDA 2
#define I2C_SCL 3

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
    i2c_write_blocking(I2C_PORT, accel, areg1, 2, false);
    i2c_write_blocking(I2C_PORT, accel, reg2, 2, false);
    i2c_write_blocking(I2C_PORT, accel, reg4, 2, false);
}

static void imu_magn_init(void)
{
    uint8_t mreg[2] = {MR_REG_M, 0x00};
    i2c_write_blocking(I2C_PORT, magn, mreg, 2, false);
}

void drv_imu_init(void)
{
    i2c_init(I2C_PORT, 400 * 1000);

    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);

    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);

    imu_accl_init();
    imu_magn_init();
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



void imu_magn_read(float *mx, float *my, float *mz)
{
    uint8_t mreg_add = OUT_X_H_M;
    uint8_t mbyte_output[6];

    i2c_write_blocking(I2C_PORT, magn, &mreg_add, 1, true);
    i2c_read_blocking(I2C_PORT, magn, mbyte_output, 6, false);

    int16_t Xm_OUTPUT = (uint16_t)(mbyte_output[0] << 8 | mbyte_output[1]);
    int16_t Zm_OUTPUT = (uint16_t)(mbyte_output[2] << 8 | mbyte_output[3]);
    int16_t Ym_OUTPUT = (uint16_t)(mbyte_output[4] << 8 | mbyte_output[5]);

    *mx = Xm_OUTPUT / 1100.0f;
    *my = Ym_OUTPUT / 1100.0f;
    *mz = Zm_OUTPUT / 980.0f;
}

