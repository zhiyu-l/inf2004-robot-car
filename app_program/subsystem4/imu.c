
#include "cyw43_utk.h"
#include "imu.h"
#include "drv_imu.h"
#include "controller_http.h"

#define FORWARD_THRESHOLD  0.35f
#define STEERING_THRESHOLD 0.30f

EXPORT void imu_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;

    // Initialise the GY-511 IMU
    drv_imu_init();

    for (;;)
    {
        float a_X, a_Y, a_Z;
        float m_X, m_Y, m_Z;

        imu_accl_read(&a_X, &a_Y, &a_Z);
        imu_magn_read(&m_X, &m_Y, &m_Z);

        CONTROLLER_COMMAND command = {
            .movement = MOVE_STOP,
            .steering = STEER_STRAIGHT
        };

        if (a_Y > FORWARD_THRESHOLD)
        {
            command.movement = MOVE_FORWARD;
        }

        if (a_X > STEERING_THRESHOLD)
        {
            command.steering = STEER_LEFT;
        }
        else if (a_X < -STEERING_THRESHOLD)
        {
            command.steering = STEER_RIGHT;
        }

        controller_http_set_command(command);

        tm_printf(
            (UB*)"[IMU] X:%d Y:%d Z:%d\n",
            (int)(a_X * 1000),
            (int)(a_Y * 1000),
            (int)(a_Z * 1000)
        );

        tm_printf(
            (UB*)"[CONTROL] Move:%d Steer:%d\n",
            (int)command.movement,
            (int)command.steering
        );

        T_CYW43_UTK_STATUS wifi_status;
        cyw43_utk_get_status(&wifi_status);

        tm_printf(
            (UB*)"[WIFI] ready=%d link=%d\n",
            (int)wifi_status.ready,
            (int)wifi_status.link_status
        );

        tk_dly_tsk(100);
    }
}
