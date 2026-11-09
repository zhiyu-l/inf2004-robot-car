#include "cyw43_utk.h"
#include "imu.h"
#include "drv_imu.h"
#include "../subsystem1/subsystem1.h"

#define FORWARD_THRESHOLD  0.35f
#define STEERING_THRESHOLD 0.30f

EXPORT void imu_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;

    tm_printf((UB*)"[IMU] Starting initialization\n");

    drv_imu_init();

    tm_printf((UB*)"[IMU] Initialization completed\n");

    for (;;)
    {
        float a_X = 0.0f, a_Y = 0.0f, a_Z = 0.0f;
        // float m_X = 0.0f, m_Y = 0.0f, m_Z = 0.0f;

        
        bool config_ok = imu_accl_config_ok();
        bool imu_ok = false;

        if (config_ok)
        {
            // Normal operation
            imu_ok = imu_accl_read(&a_X, &a_Y, &a_Z);
        }
        else
        {
            // Configuration missing or sensor unavailable
            tm_printf((UB*)"[IMU] Fault detected, attempting recovery\n");

            bool recovered = imu_accl_reinit();

            if (recovered)
            {
                tm_printf((UB*)"[IMU] Configuration restored\n");
            }
            else
            {
                tm_printf((UB*)"[IMU] Recovery unsuccessful\n");
            }

            // Deliberately DO NOT set imu_ok = true here.
            // This iteration must still generate STOP.
        }

        // tm_printf(
        //     (UB*)"[DEBUG] config_ok=%d imu_ok=%d\n",
        //     (int)config_ok,
        //     (int)imu_ok
        // );
        
        // Default: STOP and STRAIGHT
        UB movement = WIFI_DRIVE_MOVE_STOP;
        UB steering = WIFI_DRIVE_STEER_STRAIGHT;
        if (imu_ok)
        {
                // Forward tilt
            if (a_Y > FORWARD_THRESHOLD)
            {
                movement = WIFI_DRIVE_MOVE_FORWARD;
            }

            // Sideways tilt
            if (a_X > STEERING_THRESHOLD)
            {
                steering = WIFI_DRIVE_STEER_LEFT;
            }
            else if (a_X < -STEERING_THRESHOLD)
            {
                steering = WIFI_DRIVE_STEER_RIGHT;
            }
        }
        else
        {
            // Failed read: STOP remains selected
            tm_printf((UB*)"[IMU] ERROR: Accelerometer read failed\n");
        }

        // movement + steering packed into the 3-bit DRIVE argument
        // (format owned by subsystem1, see WIFI_DRIVE_ARG in subsystem1.h)
        H arg = WIFI_DRIVE_ARG(movement, steering);

        ER send_result = wifi_command_send(WIFI_CMD_DRIVE, arg);

        // tm_printf(
        //     (UB*)"[REST] command=%d result=%d\n",
        //     (int)arg,
        //     (int)send_result
        // );

        if (send_result != E_OK)
        {
            tm_printf(
                (UB*)"[REST] Command queue failed: %d\n",
                (int)send_result
            );
        }

        // accelerometer readings in milli-g
        
        // tm_printf(
        //     (UB*)"[IMU] X:%d Y:%d Z:%d\n",
        //     (int)(a_X * 1000),
        //     (int)(a_Y * 1000),
        //     (int)(a_Z * 1000)
        // );

        tm_printf(
            (UB*)"[CONTROL] Move:%d Steer:%d Packed:%d\n",
            (int)movement,
            (int)steering,
            (int)arg
        );

        // Existing Wi-Fi status monitoring
        T_CYW43_UTK_STATUS wifi_status;
        cyw43_utk_get_status(&wifi_status);

        tm_printf(
            (UB*)"[WIFI] ready=%d link=%d\n",
            (int)wifi_status.ready,
            (int)wifi_status.link_status
        );

        // Sample approximately every 500 ms
        tk_dly_tsk(200);
            
    }
}
