/*
 *	subsystem_wifi_test.c
 *	On-target tests for the WiFi subsystem.  Built only with: make TEST=1
 *	Record results in testing/subsystem_wifi/TEST_LOG.md.  IDs: W-U01, ...
 */

#include "subsystem_wifi.h"
#include "../test_report.h"

#if APP_TEST

/* Defined in subsystem_wifi.c; normally called by mqtt_utk.c when a
   message arrives.  Called directly here to inject commands. */
IMPORT void mqtt_utk_app_rx(const char *topic, const char *payload);

/* Empty the command queue so each test starts clean. */
static void drain_commands(void)
{
	WIFI_COMMAND c;

	while (wifi_command_poll(&c) == E_OK) {
	}
}

EXPORT void subsystem_wifi_test(void)
{
	WIFI_COMMAND c = {0};
	WIFI_STATS before, after;
	ER er;

	TEST_INIT();

	TEST_CHECK("W-U01", tk_get_tid() > 0, "running in a task context");

	/* Telemetry API */
	TEST_CHECK("W-U02", wifi_telemetry_publish(WIFI_TOPIC_COUNT, 0) == E_PAR,
		   "publish rejects an invalid topic");

	wifi_get_stats(&before);
	er = wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_CM, 123);
	wifi_get_stats(&after);
	TEST_CHECK("W-U03", er == E_OK && after.published == before.published + 1,
		   "valid publish is queued and counted");

	/* Command API */
	TEST_CHECK("W-U04", wifi_command_poll(NULL) == E_PAR,
		   "command_poll rejects NULL");

	drain_commands();
	mqtt_utk_app_rx("car22/cmd", "stop 7");
	er = wifi_command_poll(&c);
	TEST_CHECK("W-U05", er == E_OK && c.id == WIFI_CMD_STOP && c.arg == 7,
		   "\"stop 7\" on car22/cmd -> WIFI_CMD_STOP arg 7");

	drain_commands();
	mqtt_utk_app_rx("car22/cmd", "ESTOP");
	er = wifi_command_poll(&c);
	TEST_CHECK("W-U06", er == E_OK && c.id == WIFI_CMD_ESTOP,
		   "commands are case-insensitive, estop not mistaken for stop");

	drain_commands();
	mqtt_utk_app_rx("mtk3smp-pico/heartbeat", "stop");
	mqtt_utk_app_rx("car22/cmd", "fly");
	TEST_CHECK("W-U07", wifi_command_poll(&c) == E_TMOUT,
		   "other topics and unknown commands are ignored");

	TEST_SUMMARY("subsystem_wifi");
}

#endif /* APP_TEST */
