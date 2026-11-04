/*
 * task_monitor.c
 * Subsystem 4 -- legacy monitor task and alarm handler.
 *
 * Retains alarm/event handling and message-buffer logging.
 * The old Subsystem 2/3 sample-statistics dependencies are removed.
 */

#include "subsystem4.h"

EXPORT UW s4_lines_received;

/*
 * Alarm handler: one-shot, interrupt context.
 * Keep it short and never wait.
 */
EXPORT void monitor_alarm_handler(void *exinf)
{
    (void)exinf;

    tk_set_flg(flg_events, FLG_ALARM);
}

EXPORT void monitor_task(INT stacd, void *exinf)
{
    UINT flgptn;
    UB text[S4_SUMMARY_MAX + 1];
    INT len;
    ER er;

    (void)stacd;
    (void)exinf;

    tm_printf((UB *)"monitor: I am task %d\n", tk_get_tid());

    while (1) {
        /*
         * Arm the one-shot alarm and wait for an alarm or batch event.
         */
        er = tk_sta_alm(alm_monitor, S4_ALARM_MS);
        if (er != E_OK) {
            CHECK(er, "monitor: tk_sta_alm");
            (void)tk_dly_tsk(S4_ALARM_MS);
            continue;
        }

        flgptn = 0U;

        er = tk_wai_flg(
            flg_events,
            FLG_ALARM | FLG_BATCH,
            TWF_ORW | TWF_CLR,
            &flgptn,
            S4_ALARM_MS * 2
        );

        /* Cancel the alarm if a batch event arrived first. */
        (void)tk_stp_alm(alm_monitor);

        if (er == E_TMOUT) {
            tm_printf((UB *)"monitor: event wait timed out\n");
            continue;
        }

        if (er != E_OK) {
            CHECK(er, "monitor: tk_wai_flg");
            (void)tk_dly_tsk(S4_ALARM_MS);
            continue;
        }

        if ((flgptn & FLG_ALARM) != 0U) {
            tm_printf(
                (UB *)"monitor: alarm -- no batch for %d ms\n",
                S4_ALARM_MS
            );
        }

        /*
         * Drain queued summaries without waiting.
         * The message-buffer configuration must limit messages to
         * S4_SUMMARY_MAX bytes, leaving room for the terminator.
         */
        while ((len = tk_rcv_mbf(
                    mbf_summary,
                    text,
                    TMO_POL
                )) > 0) {
            text[len] = '\0';
            s4_lines_received++;

            tm_printf((UB *)"monitor: batch %s\n", text);
        }

        if (len < E_OK && len != E_TMOUT) {
            CHECK(len, "monitor: tk_rcv_mbf");
        }
    }
}