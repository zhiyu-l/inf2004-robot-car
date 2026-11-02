/*
 * Isolated Buddy 2 motion bench test.
 *
 * Build with SMP=0.
 * Buddy 5 is started for stop-event integration; other subsystems remain off.
 *
 * Firmware runs the selected test once on every boot.
 * Keep both drive wheels lifted for initial regression testing.
 *
 * Console output follows the selected build profile:
 * CONSOLE=uart uses UART0, not USB CDC.
 *
 * WIFI_ONLY=1 (Buddy 1): the motion bench is left out and only subsystem 1
 * (WiFi, REST server or client) runs, on the default SMP=1 build.  See the
 * usermain() at the end of this file.
 */

#include "app.h"
#include "motor_bench/motor.h"
#include "motor_bench/encoder.h"
#include "motor_bench/motion_control.h"
#include "subsystem5/subsystem5.h"
#include <sys/machine.h>
#include <bsp/libbsp.h> 
#include "subsystem4/imu.h"

/*
 * Change these settings to select the bench test.
 *
 * Forward/backward values: cm.
 * Left/right values: degrees.
 */
#define BENCH_COMMAND             (CMD_FORWARD)
#define BENCH_COMMAND_VALUE       (60.0f)
#define BENCH_BASE_SPEED_CMS      (8.0f)

#define BENCH_START_DELAY_MS      (5000U)
#define BENCH_TIMEOUT_MS          (30000U)
#define BENCH_ENCODER_TIMEOUT_MS  (750U)
#define BENCH_UPDATE_DELAY_MS     (10U)

/*
 * This bench driver relies on same-core encoder access.
 * Prevent accidental use of the unpinned initial task in SMP mode.
 */
#if TK_SUPPORT_SMP && !APP_WIFI_ONLY
#error "Buddy 2 bench test requires SMP=0"
#endif

/*
 * Historical type declarations for sizeof comparisons only.
 * No instances of these legacy structures are allocated.
 */
typedef struct
{
    W left;
    W right;
} bench_legacy_encoder_t;

typedef struct
{
    int32_t left_ticks;
    int32_t right_ticks;
    float left_speed_cms;
    float right_speed_cms;
    float distance_cm;
    motion_state_t state;
} bench_legacy_feedback_t;

/*
 * Nine possible test outcomes require four bits.
 */
typedef enum
{
    BENCH_NOT_RUN = 0,
    BENCH_COMPLETED,
    BENCH_OVERALL_TIMEOUT,
    BENCH_ENCODER_INACTIVE,
    BENCH_MOTION_FAULT,
    BENCH_KERNEL_ERROR,
    BENCH_COMMAND_REJECTED,
    BENCH_OBSTACLE_STOPPED,
    BENCH_SENSOR_FAULT_STOPPED
} bench_result_t;

typedef struct
{
    uint8_t result : 4;
    uint8_t motion_ready : 1;
} bench_flags_t;

/*
 * Retained because the application headers/subsystem objects use it.
 * No application subsystem is started by this bench entry point.
 */
EXPORT ID app_start_task(
    FP entry,
    PRI pri,
    UW prc,
    const char *name
)
{
    T_CTSK ctsk = {0};
    ID tid;
    ER er;

    ctsk.task = entry;
    ctsk.itskpri = pri;
    ctsk.stksz = TASK_STACK_SIZE;
    ctsk.tskatr = TA_HLNG | TA_RNG3;

#if TK_SUPPORT_SMP
    if (prc != 0)
    {
        ctsk.tskatr |= TA_ASSPRC;
        ctsk.assprc = prc;
    }
#else
    (void)prc;
#endif

    tid = tk_cre_tsk(&ctsk);

    if (tid < E_OK)
    {
        CHECK(tid, name);
        return tid;
    }

    er = tk_sta_tsk(tid, 0);
    CHECK(er, name);

    return tid;
}

#if !APP_WIFI_ONLY	/* the motion bench; WIFI_ONLY=1 uses the usermain() at the end */

static void bench_print_sizes(void)
{
    tm_printf(
        (UB *)"[SIZE] encoder old=%u new=%u bytes\n",
        (UINT)sizeof(bench_legacy_encoder_t),
        (UINT)sizeof(ENCODER_COUNTS)
    );

    tm_printf(
        (UB *)"[SIZE] feedback old=%u new=%u bytes\n",
        (UINT)sizeof(bench_legacy_feedback_t),
        (UINT)sizeof(motion_feedback_t)
    );
}

static void bench_print_result(UINT result)
{
    switch ((bench_result_t)result)
    {
    case BENCH_COMPLETED:
        tm_printf((UB *)"[RESULT] command completed without latched faults\n");
        break;

    case BENCH_OVERALL_TIMEOUT:
        tm_printf((UB *)"[RESULT] overall timeout; forced stop\n");
        break;

    case BENCH_ENCODER_INACTIVE:
        tm_printf((UB *)"[RESULT] encoder inactivity; forced stop\n");
        break;

    case BENCH_MOTION_FAULT:
        tm_printf((UB *)"[RESULT] motion/encoder/motor API fault\n");
        break;

    case BENCH_KERNEL_ERROR:
        tm_printf((UB *)"[RESULT] kernel or driver initialisation error\n");
        break;

    case BENCH_COMMAND_REJECTED:
        tm_printf((UB *)"[RESULT] command rejected\n");
        break;

    case BENCH_OBSTACLE_STOPPED:
        tm_printf((UB *)"[RESULT] obstacle request stopped the car\n");
        break;

    case BENCH_SENSOR_FAULT_STOPPED:
        tm_printf((UB *)"[RESULT] sensor fault request stopped the car\n");
        break;

    default:
        tm_printf((UB *)"[RESULT] test not run\n");
        break;
    }
}

/*
 * Read Buddy 5's sticky event bits from the motion-owning task.
 * A failed read is treated as a stop condition by the caller.
 */
static ER bench_read_s5_stop_request(UINT *requests)
{
    T_RFLG flag_state = {0};
    ER er;

    if (requests == 0)
    {
        return E_PAR;
    }

    *requests = 0U;
    er = tk_ref_flg(s5_stop_events, &flag_state);
    if (er != E_OK)
    {
        return er;
    }

    *requests = (UINT)flag_state.flgptn &
        (S5_STOP_REQUEST_OBSTACLE | S5_STOP_REQUEST_SENSOR_FAULT);
    return E_OK;
}

static bool bench_s5_stop_requested(bench_result_t *result)
{
    UINT requests;
    ER er;

    er = bench_read_s5_stop_request(&requests);
    if (er != E_OK)
    {
        tm_printf((UB *)"[BENCH] CRITICAL: cannot read Buddy 5 stop flag: %d\n",
                  (INT)er);
        *result = BENCH_KERNEL_ERROR;
        return true;
    }

    if ((requests & S5_STOP_REQUEST_SENSOR_FAULT) != 0U)
    {
        tm_printf((UB *)"[BENCH] Buddy 5 sensor fault; stopping\n");
        *result = BENCH_SENSOR_FAULT_STOPPED;
        return true;
    }

    if ((requests & S5_STOP_REQUEST_OBSTACLE) != 0U)
    {
        tm_printf((UB *)"[BENCH] Buddy 5 obstacle request; stopping\n");
        *result = BENCH_OBSTACLE_STOPPED;
        return true;
    }

    return false;
}

EXPORT INT usermain(void)
{
    ER er;
    motion_status_t status;
    motion_feedback_t feedback = {0};

    bench_result_t result = BENCH_NOT_RUN;
    bool motion_ready = false;

    int16_t previous_left = 0;
    int16_t previous_right = 0;

    uint32_t elapsed_ms = 0U;
    uint32_t left_inactive_ms = 0U;
    uint32_t right_inactive_ms = 0U;
    uint32_t print_elapsed_ms = 0U;
    uint32_t start_wait_ms;
    UINT s5_requests;
    bool s5_started = false;
    bool s5_obstacle_acknowledged = false;

    /*
     * Initialise the motor driver first and establish a stopped state.
     */
    er = motor_init();

    if (er != E_OK)
    {
        tm_printf(
            (UB *)"[BENCH] motor_init failed: %d\n",
            (INT)er
        );

        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }

    er = motor_stop_all();

    if (er != E_OK)
    {
        tm_printf(
            (UB *)"[BENCH] initial motor stop failed: %d\n",
            (INT)er
        );

        result = BENCH_MOTION_FAULT;
        goto stopped;
    }

    er = encoder_init();

    if (er != E_OK)
    {
        tm_printf(
            (UB *)"[BENCH] encoder_init failed: %d\n",
            (INT)er
        );

        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }

    motion_init();
    motion_ready = true;

    motion_reset_encoders();
    motion_set_base_speed(BENCH_BASE_SPEED_CMS);

    /* The bench task remains the sole owner of all motion API calls. */
    er = subsystem5_init();
    if (er != E_OK)
    {
        tm_printf((UB *)"[BENCH] subsystem5_init failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }

    er = subsystem5_start();
    if (er != E_OK)
    {
        tm_printf((UB *)"[BENCH] subsystem5_start failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    s5_started = true;

    feedback = motion_get_feedback();

    if ((feedback.faults != MOTION_FAULT_NONE) ||
        (feedback.state == MOTION_FAULT))
    {
        tm_printf(
            (UB *)"[BENCH] initial motion fault: 0x%x\n",
            (UINT)feedback.faults
        );

        result = BENCH_MOTION_FAULT;
        goto stopped;
    }

    bench_print_sizes();

    tm_printf(
        (UB *)"\n[BENCH] one-shot forward test: 600 mm\n"
                "[BENCH] left encoder GP2/GP3; right GP4/GP5\n"
                "[BENCH] base-speed setting: 80 mm/s\n"
                "[BENCH] starting in %u ms\n",
        (UINT)BENCH_START_DELAY_MS
    );

    for (start_wait_ms = 0U;
         start_wait_ms < BENCH_START_DELAY_MS;
         start_wait_ms += BENCH_UPDATE_DELAY_MS)
    {
        if (bench_s5_stop_requested(&result))
        {
            goto stopped;
        }

        er = tk_dly_tsk(BENCH_UPDATE_DELAY_MS);
        if (er != E_OK)
        {
            tm_printf((UB *)"[BENCH] start delay failed: %d\n", (INT)er);
            result = BENCH_KERNEL_ERROR;
            goto stopped;
        }
    }

    /* Close the race between the final delay poll and starting the motors. */
    if (bench_s5_stop_requested(&result))
    {
        goto stopped;
    }

    status = motion_execute(
        BENCH_COMMAND,
        BENCH_COMMAND_VALUE
    );

    if (status != MOTION_OK)
    {
        tm_printf(
            (UB *)"[BENCH] command rejected: status=%u\n",
            (UINT)status
        );

        result = BENCH_COMMAND_REJECTED;
        goto stopped;
    }

    feedback = motion_get_feedback();

    previous_left = feedback.left_ticks;
    previous_right = feedback.right_ticks;

    tm_printf((UB *)"[BENCH] command accepted\n");

    for (;;)
    {
        /*
         * The owner task must call this repeatedly.
         */
        motion_update();
        feedback = motion_get_feedback();

        if (bench_s5_stop_requested(&result))
        {
            break;
        }

        /*
         * Check faults before treating not-busy as completion.
         */
        if ((feedback.faults != MOTION_FAULT_NONE) ||
            (feedback.state == MOTION_FAULT))
        {
            tm_printf(
                (UB *)"[BENCH] motion fault: 0x%x\n",
                (UINT)feedback.faults
            );

            result = BENCH_MOTION_FAULT;
            break;
        }

        if (!feedback.busy)
        {
            result = BENCH_COMPLETED;
            break;
        }

        if (elapsed_ms >= BENCH_TIMEOUT_MS)
        {
            result = BENCH_OVERALL_TIMEOUT;
            break;
        }

        er = tk_dly_tsk(BENCH_UPDATE_DELAY_MS);

        if (er != E_OK)
        {
            tm_printf(
                (UB *)"[BENCH] update delay failed: %d\n",
                (INT)er
            );

            result = BENCH_KERNEL_ERROR;
            break;
        }

        /*
         * These are nominal delay-based budgets, not wall-clock
         * measurements. Console output and execution add time.
         */
        elapsed_ms += BENCH_UPDATE_DELAY_MS;
        print_elapsed_ms += BENCH_UPDATE_DELAY_MS;

        /*
         * Refresh the controller and feedback after the delay
         * before checking encoder activity.
         */
        motion_update();
        feedback = motion_get_feedback();

        if (bench_s5_stop_requested(&result))
        {
            break;
        }

        if ((feedback.faults != MOTION_FAULT_NONE) ||
            (feedback.state == MOTION_FAULT))
        {
            tm_printf(
                (UB *)"[BENCH] motion fault: 0x%x\n",
                (UINT)feedback.faults
            );

            result = BENCH_MOTION_FAULT;
            break;
        }

        if (!feedback.busy)
        {
            result = BENCH_COMPLETED;
            break;
        }

        if (feedback.left_ticks != previous_left)
        {
            previous_left = feedback.left_ticks;
            left_inactive_ms = 0U;
        }
        else
        {
            left_inactive_ms += BENCH_UPDATE_DELAY_MS;
        }

        if (feedback.right_ticks != previous_right)
        {
            previous_right = feedback.right_ticks;
            right_inactive_ms = 0U;
        }
        else
        {
            right_inactive_ms += BENCH_UPDATE_DELAY_MS;
        }

        if ((left_inactive_ms >= BENCH_ENCODER_TIMEOUT_MS) ||
            (right_inactive_ms >= BENCH_ENCODER_TIMEOUT_MS))
        {
            tm_printf(
                (UB *)"[BENCH] encoder inactivity: "
                        "left=%u ms right=%u ms\n",
                (UINT)left_inactive_ms,
                (UINT)right_inactive_ms
            );

            result = BENCH_ENCODER_INACTIVE;
            break;
        }

        if (print_elapsed_ms >= 250U)
        {
            print_elapsed_ms = 0U;

            tm_printf(
                (UB *)"[MOVE] L=%d R=%d distance=%u mm "
                        "state=%u busy=%u faults=0x%x\n",
                (INT)feedback.left_ticks,
                (INT)feedback.right_ticks,
                (UINT)feedback.distance_mm,
                (UINT)feedback.state,
                (UINT)feedback.busy,
                (UINT)feedback.faults
            );
        }
    }

stopped:
    /*
     * Stop through the controller, then explicitly command
     * the motor driver off as well.
     */
    if (motion_ready)
    {
        motion_stop();
    }

    er = motor_stop_all();

    if (er != E_OK)
    {
        tm_printf(
            (UB *)"[BENCH] final motor stop failed: %d\n",
            (INT)er
        );

        result = BENCH_MOTION_FAULT;
    }

    /* Acknowledge only after the explicit zero-output command succeeded. */
    if (s5_started && er == E_OK &&
        bench_read_s5_stop_request(&s5_requests) == E_OK &&
        (s5_requests & S5_STOP_REQUEST_OBSTACLE) != 0U)
    {
        ER ack_error = tk_set_flg(s5_stop_events, S5_STOP_ACKNOWLEDGED);
        if (ack_error == E_OK)
        {
            s5_obstacle_acknowledged = true;
            tm_printf((UB *)"[BENCH] stopped; Buddy 5 may measure side ranges\n");
        }
        else
        {
            tm_printf((UB *)"[BENCH] stop acknowledgement failed: %d\n",
                      (INT)ack_error);
            result = BENCH_MOTION_FAULT;
        }
    }

    if (motion_ready)
    {
        feedback = motion_get_feedback();

        if ((feedback.faults != MOTION_FAULT_NONE) ||
            (feedback.state == MOTION_FAULT))
        {
            result = BENCH_MOTION_FAULT;
        }

        tm_printf(
            (UB *)"[FINAL] L=%d R=%d distance=%u mm "
                    "state=%u faults=0x%x\n",
            (INT)feedback.left_ticks,
            (INT)feedback.right_ticks,
            (UINT)feedback.distance_mm,
            (UINT)feedback.state,
            (UINT)feedback.faults
        );
    }

    bench_print_result((UINT)result);

    /*
     * Never restart movement automatically. Keep servicing a late Buddy 5
     * stop event so its scan task can finish side measurements even when the
     * one-shot bench movement has already completed.
     */
    for (;;)
    {
        if (s5_started && !s5_obstacle_acknowledged &&
            bench_read_s5_stop_request(&s5_requests) == E_OK &&
            (s5_requests & S5_STOP_REQUEST_OBSTACLE) != 0U)
        {
            /* The motion has already ended; reaffirm zero output first. */
            er = motor_stop_all();
            if (er == E_OK)
            {
                er = tk_set_flg(s5_stop_events, S5_STOP_ACKNOWLEDGED);
            }

            if (er == E_OK)
            {
                s5_obstacle_acknowledged = true;
                tm_printf((UB *)"[BENCH] already stopped; Buddy 5 may measure sides\n");
            }
            else
            {
                tm_printf((UB *)"[BENCH] late stop acknowledgement failed: %d\n",
                          (INT)er);
            }
        }

        (void)tk_dly_tsk(BENCH_UPDATE_DELAY_MS);
    }

    return 0;
}

#else /* APP_WIFI_ONLY */

/*
 * make WIFI_ONLY=1: Buddy 1 WiFi bench image (REST=server on the car Pico,
 * REST=client on the remote Pico).  Only subsystem 1 runs, so the link can
 * be tested on a bare Pico W with nothing else printing.  With TEST=1 it
 * also runs subsystem 1's self-tests (S1-Uxx).
 */
EXPORT INT usermain(void)
{
    T_RVER ver;

    tk_ref_ver(&ver);
    tm_printf((UB *)"\n=== micro T-Kernel on Raspberry Pi Pico W"
              " (spec 0x%04x, product 0x%04x) ===\n", ver.spver, ver.prver);
#if TK_SUPPORT_SMP
    tm_printf((UB *)"dual-core (SMP) build, usermain on core %d\n",
              tk_get_prc() - 1);    /* tk_get_prc() counts from 1 */
#else
    tm_printf((UB *)"single-core build\n");
#endif

    CHECK(subsystem1_init(), "subsystem1_init");
    CHECK(subsystem1_start(), "subsystem1_start");
    tm_printf((UB *)"WIFI_ONLY build: only subsystem1 (WiFi) started\n\n");
    
    ID imu_tid = app_start_task(imu_task, 19, 0, "imu_task");

    if (imu_tid < E_OK)
    {
        tm_printf((UB*)"[IMU] Failed to start task\n");
    }

#if APP_TEST
    /* Give USB CDC time to enumerate so the start of the test report is
       not lost before the serial monitor connects. */
    tk_dly_tsk(2000);
    tm_printf((UB *)"[TEST] === test run start ===\n");
    subsystem1_test();
    tm_printf((UB *)"[TEST] === test run end ===\n");
#endif

    /* Sleep forever.  Returning from usermain() would shut down. */
    tk_slp_tsk(TMO_FEVR);
    return 0;
}

#endif /* APP_WIFI_ONLY */
