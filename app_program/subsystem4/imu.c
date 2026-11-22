
#include "imu.h"
#include "../manual/robot_manual_diagonal.h"
#include "../manual/robot_manual_imu_stable.h"
#include "drv_imu.h"
#include "../hardware_pinmap/robot_imu_pinmap.h"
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

/* 1 = print every 200 ms sample ([IMU RAW], compass [MAG RAW]/[MAG HEADING
 * RAW]/[CAR YAW]) and every mode/throttle change ([PROTO TEST]).
 * 0 = quiet console: only boot lines, errors, link/DRIVE pause messages
 * and one [PROTO TEST] line per MODE change. */
#ifndef IMU_VERBOSE
#define IMU_VERBOSE 0
#endif


/* LED driver lives in drv_ultrasonic_pio.c so Pico SDK headers never
 * conflict with microT-Kernel types/macros in this translation unit. */
#if defined(TM_WIFI_CYW43) && TM_WIFI_CYW43
extern int handheld_led_init(void);
extern void handheld_led_status(unsigned int car_mode, unsigned int blink_cycle);
/* drv_ultrasonic_pio.c hardcodes MANUAL = 1, AUTO = 2 for the LED. */
typedef char handheld_led_mode_values_match[
    (WIFI_CAR_MODE_MANUAL == 1U && WIFI_CAR_MODE_AUTO == 2U) ? 1 : -1];
#else
static int handheld_led_init(void) { return 0; }
static void handheld_led_status(UB car_mode, UINT blink_cycle)
{ (void)car_mode; (void)blink_cycle; }
#endif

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
    UINT drive_paused = 0U;
    UINT led_cycle = 0U;
    UINT last_active_throttle = 0U;
    UB last_active_mode = WIFI_DRIVE_MODE_STOP;
    robot_manual_imu_stable_state tilt_state = {0U, 0U};

    tm_printf((UB*)"[IMU] Starting initialization\n");

    if (handheld_led_init())
        tm_printf((UB*)"[RGB] Maker Pi Pico GP28 ready\n");
    else
        tm_printf((UB*)"[RGB] PIO unavailable; indicator disabled\n");
#if IMU_MAG_DIAGNOSTIC
    {
        uint8_t sda_level = 0U;
        uint8_t scl_level = 0U;
        imu_bus_line_levels(&sda_level, &scl_level);
        tm_printf((UB*)"[I2C CHECK] SDA(GP%u)=%u SCL(GP%u)=%u  (1 = OK idle,"
                  " 0 = held low: module unpowered/short/wrong pin)\n",
                  (unsigned)ROBOT_IMU_SDA_PIN, (unsigned)sda_level,
                  (unsigned)ROBOT_IMU_SCL_PIN, (unsigned)scl_level);
    }
#endif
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

        /* Limit speed jumps from IMU tilt fluctuations. Never delay a
         * neutral/fault STOP, and don't carry momentum into a new mode. */
        if (mode == WIFI_DRIVE_MODE_STOP || throttle == 0U) {
            last_active_mode = WIFI_DRIVE_MODE_STOP;
            last_active_throttle = 0U;
        } else {
            if (mode == last_active_mode) {
                if (throttle > last_active_throttle + 3U)
                    throttle = last_active_throttle + 3U;
                else if (last_active_throttle > throttle + 3U)
                    throttle = last_active_throttle - 3U;
            }
            last_active_mode = mode;
            last_active_throttle = throttle;
        }

#if IMU_VERBOSE
        tm_printf(
            (UB*)"[IMU RAW] OK=%u X=%d Y=%d Z=%d mg Mode=%u Throttle=%u\n",
            (unsigned int)imu_ok,
            (int)(a_X * 1000.0f),
            (int)(a_Y * 1000.0f),
            (int)(a_Z * 1000.0f),
            (unsigned int)mode,
            (unsigned int)throttle
        );
#endif

#if IMU_MAG_DIAGNOSTIC && IMU_VERBOSE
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
#if IMU_VERBOSE
        if (command != last_logged_command)
#else
        /* Quiet: throttle jitters with every hand tremor; log mode only. */
        if (WIFI_DRIVE_MODE(command) != WIFI_DRIVE_MODE(last_logged_command))
#endif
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


        handheld_led_status(wifi_car_reported_mode(), led_cycle++);

        WIFI_LINK_STATE link = wifi_get_state();

        if (link != WIFI_LINK_CONNECTED)
        {
            (void)wifi_car_manual_selected(); /* Clear stale owner cache. */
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

        /* An HTTP 204 only acknowledges receipt, not motor ownership.
         * The car's latest telemetry is authoritative for MANUAL DRIVE. */
        if (!wifi_car_manual_selected())
        {
            if (!drive_paused)
            {
                tm_printf((UB*)"[IMU] DRIVE paused: waiting for car MANUAL telemetry\n");
                drive_paused = 1U;
            }
            last_sent_command = -1;
            cycles_since_send = DRIVE_HEARTBEAT_CYCLES;
            tk_dly_tsk(IMU_SAMPLE_MS);
            continue;
        }
        if (drive_paused)
        {
            tm_printf((UB*)"[IMU] Car confirmed MANUAL; DRIVE resumed\n");
            drive_paused = 0U;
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
