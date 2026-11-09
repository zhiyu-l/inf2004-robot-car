/*
 *	subsystem1_test.c
 *	On-target tests for the WiFi subsystem.  Built only with: make TEST=1
 *	Record results in testing/subsystem1/TEST_LOG.md.  IDs: S1-U01, ...
 *
 *	S1-U05..S1-U07 tested the old text commands and are retired (IDs are
 *	never reused).  S1-U08 onwards test the minimum-bit change requirement:
 *	binary commands, range limits, frame packing and the fault flag.
 *
 *	Until 2026-10-28 this code lived in subsystem_wifi/ and the IDs were
 *	W-U01..., W-I01...; each S1- ID keeps the number of its W- ID.
 */

#include "subsystem1.h"
#include "../test_report.h"

#if APP_TEST

/* Defined in subsystem1.c; normally called by mqtt_utk.c when a
   message arrives.  Called directly here to inject commands.  The
   signature must match subsystem1.c exactly: C does not check it
   across files. */
IMPORT void mqtt_utk_app_rx(const char *topic, const UB *data, int len);
IMPORT INT wifi_build_frame(UB *buf, INT buf_max, TMO tmo);
#if TM_REST_SERVER
/* Normally called by rest_utk_server.c for POST /cmd and GET /telemetry. */
IMPORT int rest_utk_app_cmd(const UB *data, int len, UB *reply, int reply_max);
IMPORT int rest_utk_app_frame(UB *buf, int buf_max);
#endif

#define CMD_TOPIC "car22/cmd"

/* Command byte 0, as the laptop tool builds it: id bits 0-2, seq 3-7. */
#define CMD_BYTE(id, seq) ((UB)(((id) & 0x07U) | (((seq) & 0x1FU) << 3)))

/* Empty the command queue so each test starts clean. */
static void drain_commands(void)
{
	WIFI_COMMAND c;

	while (wifi_command_poll(&c) == E_OK) {
	}
}

/* Read nbits at bit position *pos, LSB first: the inverse of the
   firmware's put_bits(), written separately so the test checks it. */
static UW get_bits(const UB *buf, UH *pos, UB nbits)
{
	UW v = 0;
	UB i;

	for (i = 0; i < nbits; i++) {
		if ((buf[*pos >> 3] >> (*pos & 7U)) & 1U) {
			v |= (UW)1U << i;
		}
		(*pos)++;
	}
	return v;
}

typedef struct {
	UW seq, link, present, state, distance, hump, obstacle, obstacle_status;
	UW barcode, fault;
} FRAME_FIELDS;

static void unpack(const UB *f, FRAME_FIELDS *o)
{
	UH pos = 0;

	o->seq      = get_bits(f, &pos, WIFI_BITS_SEQ);
	o->link     = get_bits(f, &pos, WIFI_BITS_LINK);
	o->present  = get_bits(f, &pos, WIFI_TOPIC_COUNT);
	o->state    = get_bits(f, &pos, WIFI_BITS_STATE);
	o->distance = get_bits(f, &pos, WIFI_BITS_DISTANCE_MM);
	o->hump     = get_bits(f, &pos, WIFI_BITS_HUMP_PEAK_MM);
	o->obstacle = get_bits(f, &pos, WIFI_BITS_OBSTACLE_CM_X10);
	o->obstacle_status = get_bits(f, &pos, WIFI_BITS_OBSTACLE_STATUS);
	o->barcode  = get_bits(f, &pos, WIFI_BITS_BARCODE);
	o->fault    = get_bits(f, &pos, WIFI_BITS_FAULT);
}

/* Publish one value for every field, build a frame, unpack it and
   compare.  The WiFi-loss bit depends on the live link, so it is
   masked out of the fault comparison. */
static BOOL frame_round_trip(INT state, INT dist, INT hump, INT obst,
			     INT obst_status, INT code, INT fault)
{
	UB f[WIFI_FRAME_BYTES];
	FRAME_FIELDS o;

	if (wifi_telemetry_publish(WIFI_TOPIC_STATE, state) != E_OK ||
	    wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM, dist) != E_OK ||
	    wifi_telemetry_publish(WIFI_TOPIC_HUMP_PEAK_MM, hump) != E_OK ||
	    wifi_telemetry_publish(WIFI_TOPIC_OBSTACLE_CM_X10, obst) != E_OK ||
	    wifi_telemetry_publish(WIFI_TOPIC_OBSTACLE_STATUS,
				   obst_status) != E_OK ||
	    wifi_telemetry_publish(WIFI_TOPIC_BARCODE, code) != E_OK ||
	    wifi_telemetry_publish(WIFI_TOPIC_FAULT, fault) != E_OK) {
		return FALSE;
	}
	if (wifi_build_frame(f, (INT)sizeof(f), TMO_FEVR) != WIFI_FRAME_BYTES) {
		return FALSE;
	}
	unpack(f, &o);
	return (o.present == 0x7FU && o.state == (UW)state &&
		o.distance == (UW)dist && o.hump == (UW)hump &&
		o.obstacle == (UW)obst &&
		o.obstacle_status == (UW)obst_status &&
		o.barcode == (UW)code &&
		(o.fault & ~(UW)WIFI_FAULT_WIFI_LOSS) ==
		((UW)fault & ~(UW)WIFI_FAULT_WIFI_LOSS) &&
		o.link <= (UW)WIFI_LINK_RADIO_FAULT) ? TRUE : FALSE;
}

EXPORT void subsystem1_test(void)
{
	WIFI_COMMAND c = {0};
	WIFI_STATS before, after;
	UB cmd[3];
	UB f[WIFI_FRAME_BYTES];
	FRAME_FIELDS o;
	T_CFLG cflg = {0};
	T_RFLG rflg;
	ID flg;
	ER er;
	BOOL ok;
	INT i;
#if TM_REST_SERVER
	UB rbuf[16];
	int rr;
#endif

	TEST_INIT();

	TEST_CHECK("S1-U01", tk_get_tid() > 0, "running in a task context");

	/* Telemetry API */
	TEST_CHECK("S1-U02", wifi_telemetry_publish(WIFI_TOPIC_COUNT, 0) == E_PAR,
		   "publish rejects an invalid topic");

	wifi_get_stats(&before);
	er = wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM, 123);
	wifi_get_stats(&after);
	TEST_CHECK("S1-U03", er == E_OK &&
		   (UH)(after.published - before.published) == 1U,
		   "valid publish is stored and counted");

	/* Command API */
	TEST_CHECK("S1-U04", wifi_command_poll(NULL) == E_PAR,
		   "command_poll rejects NULL");

	/* ---- Change requirement: binary commands ---------------------- */

	drain_commands();
	cmd[0] = CMD_BYTE(WIFI_CMD_STOP, 9);
	cmd[1] = 7;
	cmd[2] = 0;
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 3);
	er = wifi_command_poll(&c);
	TEST_CHECK("S1-U08", er == E_OK && c.id == WIFI_CMD_STOP &&
		   c.seq == 9 && c.arg == 7,
		   "3-byte binary STOP, seq 9, arg 7 is decoded");

	drain_commands();
	cmd[0] = CMD_BYTE(WIFI_CMD_START, 31);
	cmd[1] = 0xFF;
	cmd[2] = 0xFF;
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 3);
	er = wifi_command_poll(&c);
	TEST_CHECK("S1-U09", er == E_OK && c.id == WIFI_CMD_START &&
		   c.seq == 31 && c.arg == -1,
		   "max seq (31) and negative arg (-1) survive packing");

	drain_commands();
	wifi_get_stats(&before);
	cmd[0] = CMD_BYTE(WIFI_CMD_STOP, 1);
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 2);		/* bad length    */
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 0);		/* empty payload */
	cmd[0] = CMD_BYTE(WIFI_CMD_NONE, 1);
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 1);		/* id NONE       */
	cmd[0] = CMD_BYTE(7, 1);
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 1);		/* id out of range */
	cmd[0] = CMD_BYTE(WIFI_CMD_STOP, 1);
	mqtt_utk_app_rx("car22/other", cmd, 1);	/* other topic   */
	wifi_get_stats(&after);
	TEST_CHECK("S1-U10", wifi_command_poll(&c) == E_TMOUT &&
		   (UH)(after.commands_rejected - before.commands_rejected) == 4U,
		   "bad length/empty/bad id rejected and counted; other topics ignored");

	/* ---- DRIVE: the tilt remote's movement + steering ------------- */

	drain_commands();
	cmd[0] = CMD_BYTE(WIFI_CMD_DRIVE, 12);
	cmd[1] = (UB)WIFI_DRIVE_ARG(WIFI_DRIVE_MOVE_FORWARD, WIFI_DRIVE_STEER_LEFT);
	cmd[2] = 0;
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 3);
	er = wifi_command_poll(&c);
	ok = (er == E_OK && c.id == WIFI_CMD_DRIVE && c.seq == 12 &&
	      WIFI_DRIVE_MOVE(c.arg) == WIFI_DRIVE_MOVE_FORWARD &&
	      WIFI_DRIVE_STEER(c.arg) == WIFI_DRIVE_STEER_LEFT);
	cmd[0] = CMD_BYTE(WIFI_CMD_DRIVE, 13);		/* 1 byte: stop, straight */
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 1);
	er = wifi_command_poll(&c);
	TEST_CHECK("S1-U27", ok && er == E_OK && c.id == WIFI_CMD_DRIVE &&
		   WIFI_DRIVE_MOVE(c.arg) == WIFI_DRIVE_MOVE_STOP &&
		   WIFI_DRIVE_STEER(c.arg) == WIFI_DRIVE_STEER_STRAIGHT,
		   "DRIVE forward+left (3 bytes) and stop+straight (1 byte) decoded");

	drain_commands();
	wifi_get_stats(&before);
	cmd[0] = CMD_BYTE(WIFI_CMD_DRIVE, 14);
	cmd[1] = 0x06; cmd[2] = 0x00;			/* steering 3: invalid */
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 3);
	cmd[1] = 0x08; cmd[2] = 0x00;			/* outside 3 bits */
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 3);
	cmd[1] = 0xFF; cmd[2] = 0xFF;			/* -1 */
	mqtt_utk_app_rx(CMD_TOPIC, cmd, 3);
	wifi_get_stats(&after);
	TEST_CHECK("S1-U28", wifi_command_poll(&c) == E_TMOUT &&
		   (UH)(after.commands_rejected - before.commands_rejected) == 3U,
		   "DRIVE with steering 3, arg 8 or arg -1 rejected and counted");

	TEST_CHECK("S1-U11", sizeof(WIFI_COMMAND) == 4U,
		   "WIFI_COMMAND queue message is 4 bytes (was 12)");

	/* ---- Change requirement: ranges and frame packing ------------- */

	ok = wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM,
				    WIFI_MAX_DISTANCE_MM) == E_OK &&
	     wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM,
				    WIFI_MAX_DISTANCE_MM + 1) == E_PAR &&
	     wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM, -1) == E_PAR &&
	     wifi_telemetry_publish(WIFI_TOPIC_STATE, WIFI_MAX_STATE + 1) == E_PAR &&
	     wifi_telemetry_publish(WIFI_TOPIC_OBSTACLE_CM_X10,
				    WIFI_MAX_OBSTACLE_CM_X10 + 1) == E_PAR &&
	     wifi_telemetry_publish(WIFI_TOPIC_OBSTACLE_STATUS,
				    WIFI_MAX_OBSTACLE_STATUS + 1) == E_PAR;
	TEST_CHECK("S1-U12", ok, "values outside their bit range are rejected");

	/* S1-U13 (71 bits) retired: distance is now Buddy 2's 14-bit mm. */
	TEST_CHECK("S1-U23", WIFI_FRAME_BITS == 79 && WIFI_FRAME_BYTES == 10,
		   "telemetry frame is 79 bits = 10 bytes");

	TEST_CHECK("S1-U14", frame_round_trip(WIFI_MAX_STATE, WIFI_MAX_DISTANCE_MM,
					     WIFI_MAX_HUMP_PEAK_MM,
					     WIFI_MAX_OBSTACLE_CM_X10,
					     WIFI_MAX_OBSTACLE_STATUS,
					     WIFI_MAX_BARCODE,
					     WIFI_MAX_FAULT & ~WIFI_FAULT_WIFI_LOSS),
		   "frame round trip, every field at its maximum");

	TEST_CHECK("S1-U15", frame_round_trip(0, 0, 0, 0, 0, 0, 0),
		   "frame round trip, every field at 0 (no bleed between fields)");

	TEST_CHECK("S1-U16", frame_round_trip(
			5, 0x2AA, 0x55, 0xAAA, 5, 0x15, 0x2AAA),
		   "frame round trip, alternating bit patterns");

	/* ---- Change requirement: shared fault bitmask ----------------- */

	cflg.flgatr = TA_TFIFO | TA_WMUL;
	flg = tk_cre_flg(&cflg);
	if (flg > 0) {
		drain_commands();
		er = wifi_attach_fault_flag(flg);
		cmd[0] = CMD_BYTE(WIFI_CMD_ESTOP, 2);
		mqtt_utk_app_rx(CMD_TOPIC, cmd, 1);
		(void)tk_ref_flg(flg, &rflg);
		TEST_CHECK("S1-U17", er == E_OK &&
			   (rflg.flgptn & WIFI_EVT_ESTOP_REQ) != 0 &&
			   wifi_command_poll(&c) == E_OK && c.id == WIFI_CMD_ESTOP,
			   "ESTOP sets the request bit at once and is still queued");

		/* Fill the controller queue (one extra to be sure it is full),
		   then ESTOP: the request bit is raised, the drop is counted,
		   and in the REST=server image POST /cmd answers 204, not 503. */
		drain_commands();
		(void)tk_clr_flg(flg, ~(UINT)WIFI_EVT_ESTOP_REQ);
		cmd[0] = CMD_BYTE(WIFI_CMD_STOP, 3);
		for (i = 0; i <= WIFI_RX_DEPTH; i++) {
			mqtt_utk_app_rx(CMD_TOPIC, cmd, 1);
		}
		wifi_get_stats(&before);
		cmd[0] = CMD_BYTE(WIFI_CMD_ESTOP, 4);
#if TM_REST_SERVER
		rr = rest_utk_app_cmd(cmd, 1, rbuf, (int)sizeof(rbuf));
		ok = (rr == 0);
#else
		mqtt_utk_app_rx(CMD_TOPIC, cmd, 1);
		ok = TRUE;
#endif
		wifi_get_stats(&after);
		(void)tk_ref_flg(flg, &rflg);
		TEST_CHECK("S1-U24", ok && (rflg.flgptn & WIFI_EVT_ESTOP_REQ) != 0 &&
			   (UH)(after.commands_dropped - before.commands_dropped) == 1U,
			   "ESTOP with a full controller queue: bit raised, accepted, drop counted");
		drain_commands();
		(void)tk_clr_flg(flg, ~(UINT)WIFI_EVT_ESTOP_REQ);

		/* Another subsystem's fault bit must reach the frame, and
		   WiFi must not disturb it.  Bit 0 is a stand-in. */
		(void)tk_set_flg(flg, 1U << 0);
		(void)wifi_telemetry_publish(WIFI_TOPIC_FAULT, 0);
		(void)wifi_build_frame(f, (INT)sizeof(f), TMO_FEVR);
		unpack(f, &o);
		(void)tk_ref_flg(flg, &rflg);
		TEST_CHECK("S1-U18", (o.fault & 1U) != 0 &&
			   (rflg.flgptn & 1U) != 0 &&
			   ((rflg.flgptn & WIFI_FAULT_WIFI_LOSS) != 0) ==
			   (wifi_get_state() != WIFI_LINK_CONNECTED),
			   "shared fault word reaches the frame; WiFi-loss bit matches the link");

		/* Knock the WiFi-loss bit to the wrong value, as a race in
		   wifi_attach_fault_flag could; wifi_task (100 ms period) must
		   put it right.  300 ms gives it three passes. */
		if (wifi_get_state() == WIFI_LINK_CONNECTED) {
			(void)tk_set_flg(flg, WIFI_FAULT_WIFI_LOSS);
		} else {
			(void)tk_clr_flg(flg, ~(UINT)WIFI_FAULT_WIFI_LOSS);
		}
		(void)tk_dly_tsk(300);
		(void)tk_ref_flg(flg, &rflg);
		TEST_CHECK("S1-U25", ((rflg.flgptn & WIFI_FAULT_WIFI_LOSS) != 0) ==
			   (wifi_get_state() != WIFI_LINK_CONNECTED),
			   "a wrong WiFi-loss bit is corrected by wifi_task");

		/* Detach with the loss bit set: WiFi removes its own bit and
		   leaves the other subsystem's bit 0 alone. */
		(void)tk_set_flg(flg, WIFI_FAULT_WIFI_LOSS | (1U << 0));
		er = wifi_attach_fault_flag(0);
		(void)tk_ref_flg(flg, &rflg);
		TEST_CHECK("S1-U26", er == E_OK &&
			   (rflg.flgptn & WIFI_FAULT_WIFI_LOSS) == 0 &&
			   (rflg.flgptn & 1U) != 0,
			   "detach clears WiFi's loss bit, keeps other bits");
		(void)tk_del_flg(flg);
	} else {
		TEST_CHECK("S1-U17", FALSE, "could not create a test event flag");
	}

	/* ---- REST transport (wifi-rest branch) ------------------------- */

#if TM_REST_SERVER
	{
		UB reply[16];
		int r1, r2, r3;

		drain_commands();
		cmd[0] = CMD_BYTE(WIFI_CMD_STOP, 11);
		cmd[1] = 0x05;
		cmd[2] = 0x00;
		r1 = rest_utk_app_cmd(cmd, 3, reply, (int)sizeof(reply));
		er = wifi_command_poll(&c);
		r2 = rest_utk_app_cmd(cmd, 2, reply, (int)sizeof(reply));	/* bad length */
		cmd[0] = CMD_BYTE(WIFI_CMD_PING, 1);
		r3 = rest_utk_app_cmd(cmd, 1, reply, (int)sizeof(reply));
		TEST_CHECK("S1-U19", r1 == 0 && er == E_OK && c.id == WIFI_CMD_STOP &&
			   c.seq == 11 && c.arg == 5 &&
			   r2 == -1 && r3 == WIFI_FRAME_BYTES,
			   "POST /cmd hook: STOP queued (204), bad length 400, PING returns a frame");

		TEST_CHECK("S1-U20", rest_utk_app_frame(reply, (int)sizeof(reply)) ==
			   WIFI_FRAME_BYTES,
			   "GET /telemetry hook returns one 10-byte frame");
	}
#endif

#if TM_REST_CLIENT
	/* Only the return codes: cyw43_utk_task may POST (and so take) a
	   queued command at any moment, so its contents are checked on the
	   two-board test (S1-I08) instead. */
	TEST_CHECK("S1-U21", wifi_command_send(WIFI_CMD_NONE, 0) == E_PAR &&
		   wifi_command_send(WIFI_CMD_COUNT, 0) == E_PAR &&
		   wifi_command_send(WIFI_CMD_PING, 0) == E_OK,
		   "wifi_command_send rejects bad ids, queues a valid one");

	TEST_CHECK("S1-U29", wifi_command_send(WIFI_CMD_DRIVE, 6) == E_PAR &&
		   wifi_command_send(WIFI_CMD_DRIVE, 8) == E_PAR &&
		   wifi_command_send(WIFI_CMD_DRIVE,
			WIFI_DRIVE_ARG(WIFI_DRIVE_MOVE_FORWARD,
				       WIFI_DRIVE_STEER_RIGHT)) == E_OK,
		   "wifi_command_send checks the DRIVE arg, queues a valid one");
#else
	TEST_CHECK("S1-U22", wifi_command_send(WIFI_CMD_STOP, 0) == E_NOSPT,
		   "wifi_command_send is refused outside the REST client image");
#endif

	TEST_SUMMARY("subsystem1");
}

#endif /* APP_TEST */
