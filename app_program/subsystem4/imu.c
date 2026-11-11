
#include "imu.h"
#include "../robot_manual_diagonal.h"
#include "../robot_manual_imu_stable.h"
#include "drv_imu.h"
#include "../subsystem1/subsystem1.h"

/* Keep the stabilizer aligned with Subsystem 1's existing wire modes. */
#if WIFI_DRIVE_MODE_STOP != ROBOT_IMU_MODE_STOP || \
    WIFI_DRIVE_MODE_FORWARD != ROBOT_IMU_MODE_FORWARD || \
    WIFI_DRIVE_MODE_SPIN_LEFT != ROBOT_IMU_MODE_SPIN_LEFT || \
    WIFI_DRIVE_MODE_FORWARD_LEFT != ROBOT_IMU_MODE_FORWARD_LEFT || \
    WIFI_DRIVE_MODE_SPIN_RIGHT != ROBOT_IMU_MODE_SPIN_RIGHT || \
    WIFI_DRIVE_MODE_FORWARD_RIGHT != ROBOT_IMU_MODE_FORWARD_RIGHT || \
    WIFI_DRIVE_MODE_REVERSE != ROBOT_IMU_MODE_REVERSE
#error "Phase 7E mode constants must match Subsystem 1's 3-bit protocol"
#endif

#define FORWARD_THRESHOLD   0.35f

#define THROTTLE_MAX_LEVEL  15U
#define THROTTLE_MAX_TILT   1.00f

#define IMU_SAMPLE_MS       200
#define DRIVE_HEARTBEAT_CYCLES 2

/* Handheld #1 uses the accelerometer for MANUAL. Its compass is not used. */
#define IMU_MAG_DIAGNOSTIC 1


extern float atan2f(float y, float x);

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
    robot_manual_imu_stable_state tilt_state = {0U, 0U};

    tm_printf((UB*)"[IMU] Starting initialization\n");

    drv_imu_init();

    tm_printf((UB*)"[IMU] Initialization completed\n");

#if IMU_MAG_DIAGNOSTIC
    uint8_t mag_ids[3] = {0U, 0U, 0U};
    bool mag_id_ok = imu_magn_probe(mag_ids);
    bool mag_supported = mag_id_ok &&
                         mag_ids[0] == 0x48U &&
                         mag_ids[1] == 0x34U &&
                         mag_ids[2] == 0x33U;

    tm_printf((UB*)"[MAG PROBE] ACK=%u ID=%02X-%02X-%02X H43=%u\n",
              (unsigned)mag_id_ok,
              (unsigned)mag_ids[0], (unsigned)mag_ids[1],
              (unsigned)mag_ids[2], (unsigned)mag_supported);
#endif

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

        /* Mode stabilization is intentionally handheld-only. Invalid
         * acceleration or a failed read immediately commands STOP. */
        bool sample_valid = imu_ok &&
            robot_manual_imu_sample_valid(a_X, a_Y, a_Z);
        mode = (UB)robot_manual_imu_stable_step(
            &tilt_state, imu_ok, a_X, a_Y, a_Z);

        if (!imu_ok)
        {
            tm_printf((UB*)"[IMU] Read failed; requesting STOP\n");
        }
        else if (!sample_valid)
        {
            tm_printf((UB*)"[IMU] Implausible acceleration; requesting STOP\n");
        }

        if (mode == WIFI_DRIVE_MODE_FORWARD ||
            mode == WIFI_DRIVE_MODE_FORWARD_LEFT ||
            mode == WIFI_DRIVE_MODE_FORWARD_RIGHT ||
            mode == WIFI_DRIVE_MODE_REVERSE)
        {
            throttle = imu_calculate_throttle(a_Y);
        }
        else if (mode == WIFI_DRIVE_MODE_SPIN_LEFT ||
                 mode == WIFI_DRIVE_MODE_SPIN_RIGHT)
        {
            throttle = 8U;
        }

        /* Keep Phase 7B's diagonal assist and the existing 4-bit format. */
        if (mode == WIFI_DRIVE_MODE_FORWARD_LEFT ||
            mode == WIFI_DRIVE_MODE_FORWARD_RIGHT)
        {
            throttle = robot_manual_diagonal_throttle(throttle, a_X);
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

#if IMU_MAG_DIAGNOSTIC
        if (mag_supported)
        {
            float mx = 0.0f, my = 0.0f, mz = 0.0f;
            bool mag_ok = imu_magn_read(&mx, &my, &mz);
            tm_printf((UB*)"[MAG RAW] OK=%u X=%d Y=%d Z=%d mG\n",
                      (unsigned)mag_ok,
                      (int)(mx * 1000.0f),
                      (int)(my * 1000.0f),
                      (int)(mz * 1000.0f));

            if (mag_ok)
            {
                float mx_cal = mx - 0.032f;
                float my_cal = my + 0.1115f;

                float heading = atan2f(my_cal, mx_cal) * 57.2957795f;

                if (heading < 0.0f)
                {
                    heading += 360.0f;
                }

                tm_printf(
                    (UB*)"[MAG HEADING RAW] %u deg\n",
                    (unsigned)heading
                );

                static bool yaw_initialized = false;
                static float previous_heading = 0.0f;
                static float clockwise_total = 0.0f;

                if (!yaw_initialized)
                {
                    previous_heading = heading;
                    yaw_initialized = true;
                }

                float change = heading - previous_heading;

                /* Handle the 0/360 degree boundary. */
                if (change > 180.0f)
                    change -= 360.0f;

                if (change < -180.0f)
                    change += 360.0f;

                clockwise_total += change;
                previous_heading = heading;

                tm_printf(
                    (UB*)"[CAR YAW] CW=%d deg\n",
                    (int)clockwise_total
                );
                
            }
        }
        
#endif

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
