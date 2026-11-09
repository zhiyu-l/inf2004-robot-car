
#include "imu.h"
#include "drv_imu.h"
#include "../subsystem1/subsystem1.h"

#define FORWARD_THRESHOLD   0.35f
#define STEERING_THRESHOLD  0.30f

#define THROTTLE_MAX_LEVEL  15U
#define THROTTLE_MAX_TILT   1.00f

#define IMU_SAMPLE_MS       200
#define DRIVE_HEARTBEAT_CYCLES 2


static UINT imu_calculate_throttle(float ay)
{
    // Use tilt magnitude regardless of forward/reverse direction.
    float magnitude = (ay < 0.0f) ? -ay : ay;

    // Neutral dead zone: no throttle.
    if (magnitude <= FORWARD_THRESHOLD)
    {
        return 0U;
    }

    // Maximum tilt: maximum throttle.
    if (magnitude >= THROTTLE_MAX_TILT)
    {
        return THROTTLE_MAX_LEVEL;
    }

    // Map the remaining tilt range onto levels 1 to 15.
    float ratio =
        (magnitude - FORWARD_THRESHOLD) /
        (THROTTLE_MAX_TILT - FORWARD_THRESHOLD);

    return 1U + (UINT)(ratio * 14.0f);
}


EXPORT void imu_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;

    H last_sent_command = -1;
    H last_logged_command = -1;
    UINT cycles_since_send = DRIVE_HEARTBEAT_CYCLES;
    UINT was_connected = 0U;

    tm_printf((UB*)"[IMU] Starting initialization\n");

    drv_imu_init();

    tm_printf((UB*)"[IMU] Initialization completed\n");

    for (;;)
    {
        float a_X = 0.0f;
        float a_Y = 0.0f;
        float a_Z = 0.0f;

        bool imu_ok = false;

        if (imu_accl_config_ok())
        {
            imu_ok = imu_accl_read(&a_X, &a_Y, &a_Z);
        }
        else
        {
            tm_printf(
                (UB*)"[IMU] Configuration fault; recovering\n"
            );

            if (imu_accl_reinit())
            {
                tm_printf(
                    (UB*)"[IMU] Configuration restored\n"
                );
            }
        }
        // Default to STOP.
        UB mode = WIFI_DRIVE_MODE_STOP;
        UINT throttle = 0U;

        if (imu_ok)
        {
            throttle = imu_calculate_throttle(a_Y);

            if (a_Y < -FORWARD_THRESHOLD)
            {
                // Reverse must always be straight.
                mode = WIFI_DRIVE_MODE_REVERSE;
            }
            else if (a_Y > FORWARD_THRESHOLD)
            {
                // Forward driving can also steer.
                if (a_X > STEERING_THRESHOLD)
                {
                    mode = WIFI_DRIVE_MODE_FORWARD_LEFT;
                }
                else if (a_X < -STEERING_THRESHOLD)
                {
                    mode = WIFI_DRIVE_MODE_FORWARD_RIGHT;
                }
                else
                {
                    mode = WIFI_DRIVE_MODE_FORWARD;
                }
            }
            else if (a_X > STEERING_THRESHOLD)
            {
                // Rotate on the spot.
                mode = WIFI_DRIVE_MODE_SPIN_LEFT;
                throttle = 8U;
            }
            else if (a_X < -STEERING_THRESHOLD)
            {
                mode = WIFI_DRIVE_MODE_SPIN_RIGHT;
                throttle = 8U;
            }
            else
            {
                mode = WIFI_DRIVE_MODE_STOP;
                throttle = 0U;
            }
        }
        else
        {
            tm_printf(
                (UB*)"[IMU] Read failed; requesting STOP\n"
            );
        }

        tm_printf(
            (UB*)"[IMU RAW] OK=%u X=%d Y=%d Z=%d mg Mode=%u Throttle=%u\n",
            (unsigned int)imu_ok,
            (int)(a_X * 1000.0f),
            (int)(a_Y * 1000.0f),
            (int)(a_Z * 1000.0f),
            (unsigned int)mode,
            (unsigned int)throttle
        );

        // Use Subsystem 1's shared command format.
        // Pack the mode (3 bits) and throttle (4 bits).
        H command = WIFI_DRIVE_ARG(mode, throttle);
        if (command != last_logged_command)
        {
            tm_printf(
                (UB*)"[PROTO TEST] Mode=%u Throttle=%u Packed=%d\n",
                (unsigned)mode,
                (unsigned)throttle,
                (int)command
            );

            last_logged_command = command;
        }
        // This state indicates REST peer communication,
        // not merely association with the hotspot.


        WIFI_LINK_STATE link = wifi_get_state();

        if (link != WIFI_LINK_CONNECTED)
        {
            if (was_connected)
            {
                tm_printf(
                    (UB*)"[IMU] Connection lost; DRIVE paused\n"
                );
            }

            was_connected = 0U;
            last_sent_command = -1;
            cycles_since_send = DRIVE_HEARTBEAT_CYCLES;

            // Do not fill the outgoing queue while disconnected.
            tk_dly_tsk(IMU_SAMPLE_MS);
            continue;
        }

        if (!was_connected)
        {
            tm_printf(
                (UB*)"[IMU] Car connection established\n"
            );

            was_connected = 1U;
        }

        // Transmit on a change or at the heartbeat interval.
        if (command != last_sent_command ||
            cycles_since_send >= DRIVE_HEARTBEAT_CYCLES)
        {
            ER er = wifi_command_send(
                WIFI_CMD_DRIVE,
                command
            );

            if (er == E_OK)
            {
                if (command != last_sent_command)
                {
                    tm_printf(
                        (UB*)"[CONTROL] Mode:%u Throttle:%u Packed:%d\n",
                        (unsigned)mode,
                        (unsigned)throttle,
                        (int)command
                    );
                }

                last_sent_command = command;
                cycles_since_send = 0U;
            }
            else if (er != E_TMOUT)
            {
                tm_printf(
                    (UB*)"[IMU] DRIVE queue error=%d\n",
                    (int)er
                );
            }
        }

        if (cycles_since_send < DRIVE_HEARTBEAT_CYCLES)
        {
            cycles_since_send++;
        }

        tk_dly_tsk(IMU_SAMPLE_MS);
    }
}
