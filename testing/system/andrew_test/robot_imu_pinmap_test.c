#include <assert.h>
#include <stdio.h>
#include "../../../app_program/hardware_pinmap/robot_imu_pinmap.h"

int main(void)
{
#if defined(TM_REST_SERVER) && TM_REST_SERVER
    assert(ROBOT_IMU_I2C_BUS == 0U);
    assert(ROBOT_IMU_SDA_PIN == 16U);
    assert(ROBOT_IMU_SCL_PIN == 17U);
    puts("PASS: Pico #2 pins GP16/GP17 on I2C0");
#else
    assert(ROBOT_IMU_I2C_BUS == 0U);
    assert(ROBOT_IMU_SDA_PIN == 4U);
    assert(ROBOT_IMU_SCL_PIN == 5U);
    puts("PASS: Pico #1 pins GP4/GP5 on I2C0");
#endif
    return 0;
}
