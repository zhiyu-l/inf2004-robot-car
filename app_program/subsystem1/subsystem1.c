/*
 *	subsystem1.c
 *	Subsystem 1: WiFi, commands and telemetry (Buddy 1).
 *
 *	Data flow
 *	  any task --wifi_telemetry_publish()--> latest (packed, mtx_wifi_data)
 *	  wifi_task, every 1 s --wifi_build_frame()--> mbf_wifi_tx (WIFI_FRAME_BYTES)
 *	           --mqtt_utk_app_tx_take()----> MQTT  car22/telemetry
 *	  MQTT car22/cmd (binary) --mqtt_utk_app_rx()--> mbf_wifi_rx
 *	           --wifi_command_poll()-------> Vehicle Controller
 *
 *	Change requirement (Tribunal 1): minimum-bit data representation.
 *	  - Queue messages and shared values are bit-fields sized to their
 *	    valid range (subsystem1.h lists each range).
 *	  - MQTT payloads are compact binary.  They are packed with explicit
 *	    masks and shifts, not by copying a bit-field struct: the compiler
 *	    chooses bit-field layout, but the laptop needs a fixed wire format.
 *	  - Packed data shared between tasks (latest, frame_seq, stats) is only
 *	    read or written while holding mtx_wifi_data.  Writing one bit-field
 *	    rewrites the whole word around it, and with SMP=1 tasks run on both
 *	    cores, so disabling interrupts would not be enough.
 *	  - link_state is deliberately NOT packed with anything: it has one
 *	    writer (wifi_task) and a single-byte write is atomic.
 *
 *	REST (make NET=lwip REST=server|client, lib/.../rest_utk_server.c
 *	and rest_utk_client.c):
 *	  car (server):  POST /cmd --rest_utk_app_cmd()--> same path as MQTT
 *	                 GET /telemetry --rest_utk_app_frame()--> a fresh frame
 *	  controller (client):
 *	                 any task --wifi_command_send()--> mbf_cmd_out
 *	                 --rest_utk_app_cmd_take()--> POST /cmd to the car
 *	                 GET /telemetry --rest_utk_app_telemetry()--> console
 *
 *	The mqtt_utk_app_* and rest_utk_app_* hooks run in the kernel's
 *	cyw43_utk_task (task context, never an ISR).  They never wait on a
 *	message buffer (TMO_POL), and build frames with TMO_POL on the lock.
 *	Counter updates (STAT_INC) do wait for mtx_wifi_data, but every
 *	holder keeps it for only a few instructions and the mutex is
 *	TA_INHERIT, so that wait is short and bounded.
 *
 *	Record every pin, task, object and interface in TEAM.md.
 */

#include "subsystem1.h"

#if TM_WIFI_CYW43
#include "cyw43_utk.h"
#endif

/* Space one message takes inside a message buffer: the kernel stores a
   4-byte length header and rounds the body up to a multiple of 4
   (HEADERSZ and ROUNDSZ in kernel/tkernel/messagebuf.c). */
#define MBF_ROUND(sz)   (((sz) + sizeof(INT) - 1) & ~(sizeof(INT) - 1))
#define MBF_COST(msgsz) (sizeof(INT) + MBF_ROUND(msgsz))

#define WIFI_TEL_TOPIC  "car22/telemetry"
#define WIFI_CMD_TOPIC  "car22/cmd"	/* must match MQTT_CMD_TOPIC */

/* Command byte 0: id in bits 0-2, seq in bits 3-7. */
#define WIFI_CMD_ID_MASK   0x07U
#define WIFI_CMD_SEQ_SHIFT 3U
#define WIFI_CMD_SEQ_MASK  0x1FU

static const char * const state_name[] = {
	"INIT", "JOINING", "WAIT_IP", "CONNECTING",
	"CONNECTED", "RECOVERING", "RADIO_FAULT"
};

/* Largest valid value and wire width of each field, in WIFI_TOPIC order.
   The smallest value is 0 for all.  The frame packs fields in this order. */
static const UH field_max[WIFI_TOPIC_COUNT] = {
	WIFI_MAX_STATE,
	WIFI_MAX_DISTANCE_MM,
	WIFI_MAX_MOVE_MM,
	WIFI_MAX_BYPASS_MM,
	WIFI_MAX_OBSTACLE_CM_X10,
	WIFI_MAX_OBSTACLE_LIVE_CM_X10,
	WIFI_MAX_OBSTACLE_WIDTH_CM,
	WIFI_MAX_OBSTACLE_EDGES,
	WIFI_MAX_OBSTACLE_STATUS,
	WIFI_MAX_BYPASS_SIDE,
	WIFI_MAX_BYPASS_OFFSET_CM_X10,
	WIFI_MAX_BYPASS_RESULT,
	WIFI_MAX_HEADING_ERR_X10,
	WIFI_MAX_FAULT,
};
static const UB field_bits[WIFI_TOPIC_COUNT] = {
	WIFI_BITS_STATE,
	WIFI_BITS_DISTANCE_MM,
	WIFI_BITS_MOVE_MM,
	WIFI_BITS_BYPASS_MM,
	WIFI_BITS_OBSTACLE_CM_X10,
	WIFI_BITS_OBSTACLE_LIVE_CM_X10,
	WIFI_BITS_OBSTACLE_WIDTH_CM,
	WIFI_BITS_OBSTACLE_EDGES,
	WIFI_BITS_OBSTACLE_STATUS,
	WIFI_BITS_BYPASS_SIDE,
	WIFI_BITS_BYPASS_OFFSET_CM_X10,
	WIFI_BITS_BYPASS_RESULT,
	WIFI_BITS_HEADING_ERR_X10,
	WIFI_BITS_FAULT,
};

#define CYW43_LINK_UP_VALUE 3	/* CYW43_LINK_UP in cyw43.h */

extern int mqtt_utk_is_connected(void) __attribute__((weak));
extern int rest_utk_is_connected(void) __attribute__((weak));

/* REST error codes shared with rest_utk.h (kept in step by hand: this file
   must not include lwIP headers). */
#define REST_UTK_BAD   (-1)
#define REST_UTK_BUSY  (-2)

/* ------------------------------------------------------------------ *
 *  Kernel objects and shared state
 * ------------------------------------------------------------------ */

static ID mbf_wifi_tx;		/* wifi_task (and PING) -> MQTT, frames */
static ID mbf_wifi_rx;		/* MQTT/REST -> controller, WIFI_COMMAND */
static ID mtx_wifi_data;	/* guards latest, frame_seq, stats, cmd_seq */
/* Older car-mode reports = UNKNOWN (handheld DRIVE paused).  5 s rides out
 * one or two lost telemetry polls on a lossy link; the car itself still
 * refuses DRIVE unless it is in MANUAL, so this is a second, softer gate. */
#define WIFI_CAR_MODE_MAX_AGE_MS 5000U
#if TM_REST_CLIENT
/* Only the REST telemetry reply may grant MANUAL transmit permission.
 * Atomic 8/32-bit reads on RP2040; mode=0 is deliberately fail-closed. */
static volatile UB car_reported_mode = WIFI_CAR_MODE_UNKNOWN;
static volatile UW car_reported_at_ms;
static ID mbf_cmd_out;		/* any task -> REST client, packed cmds */
static UB cmd_seq;		/* next 5-bit command sequence number   */
#endif

/* Latest value of each field, packed to its range in 32-bit words.
   Fields are grouped so none straddles a word (a field that does not fit
   the rest of a word starts a new one, which would silently add a word).
   This is memory only; the wire order is fixed by wifi_build_frame(). */
static struct {
	UW distance_mm      : WIFI_BITS_DISTANCE_MM;
	UW move_mm          : WIFI_BITS_MOVE_MM;
	UW state            : WIFI_BITS_STATE;		/* = 31 bits */
	UW bypass_mm        : WIFI_BITS_BYPASS_MM;
	UW obstacle_cm_x10  : WIFI_BITS_OBSTACLE_CM_X10;
	UW obstacle_status  : WIFI_BITS_OBSTACLE_STATUS;
	UW bypass_result    : WIFI_BITS_BYPASS_RESULT;	/* = 32 bits */
	UW obstacle_live    : WIFI_BITS_OBSTACLE_LIVE_CM_X10;
	UW heading_err_x10  : WIFI_BITS_HEADING_ERR_X10;
	UW obstacle_width   : WIFI_BITS_OBSTACLE_WIDTH_CM;	/* = 31 bits */
	UW fault            : WIFI_BITS_FAULT;
	UW bypass_offset    : WIFI_BITS_BYPASS_OFFSET_CM_X10;
	UW bypass_side      : WIFI_BITS_BYPASS_SIDE;
	UW obstacle_edges   : WIFI_BITS_OBSTACLE_EDGES;	/* = 30 bits */
	UW present          : WIFI_TOPIC_COUNT;		/* = 14 bits */
} latest;

/* Build fails here if a field change pushes latest past five words. */
typedef char latest_must_be_five_words[(sizeof(latest) == 20) ? 1 : -1];

/* Caller holds mtx_wifi_data. */
static void latest_set(WIFI_TOPIC topic, UW v)
{
	switch (topic) {
	case WIFI_TOPIC_STATE:                latest.state = v;           break;
	case WIFI_TOPIC_DISTANCE_MM:          latest.distance_mm = v;     break;
	case WIFI_TOPIC_MOVE_MM:              latest.move_mm = v;         break;
	case WIFI_TOPIC_BYPASS_MM:            latest.bypass_mm = v;       break;
	case WIFI_TOPIC_OBSTACLE_CM_X10:      latest.obstacle_cm_x10 = v; break;
	case WIFI_TOPIC_OBSTACLE_LIVE_CM_X10: latest.obstacle_live = v;   break;
	case WIFI_TOPIC_OBSTACLE_WIDTH_CM:    latest.obstacle_width = v;  break;
	case WIFI_TOPIC_OBSTACLE_EDGES:       latest.obstacle_edges = v;  break;
	case WIFI_TOPIC_OBSTACLE_STATUS:      latest.obstacle_status = v; break;
	case WIFI_TOPIC_BYPASS_SIDE:          latest.bypass_side = v;     break;
	case WIFI_TOPIC_BYPASS_OFFSET_CM_X10: latest.bypass_offset = v;   break;
	case WIFI_TOPIC_BYPASS_RESULT:        latest.bypass_result = v;   break;
	case WIFI_TOPIC_HEADING_ERR_X10:      latest.heading_err_x10 = v; break;
	default:                              latest.fault = v;           break;
	}
}

/* Caller holds mtx_wifi_data. */
static UW latest_get(WIFI_TOPIC topic)
{
	switch (topic) {
	case WIFI_TOPIC_STATE:                return latest.state;
	case WIFI_TOPIC_DISTANCE_MM:          return latest.distance_mm;
	case WIFI_TOPIC_MOVE_MM:              return latest.move_mm;
	case WIFI_TOPIC_BYPASS_MM:            return latest.bypass_mm;
	case WIFI_TOPIC_OBSTACLE_CM_X10:      return latest.obstacle_cm_x10;
	case WIFI_TOPIC_OBSTACLE_LIVE_CM_X10: return latest.obstacle_live;
	case WIFI_TOPIC_OBSTACLE_WIDTH_CM:    return latest.obstacle_width;
	case WIFI_TOPIC_OBSTACLE_EDGES:       return latest.obstacle_edges;
	case WIFI_TOPIC_OBSTACLE_STATUS:      return latest.obstacle_status;
	case WIFI_TOPIC_BYPASS_SIDE:          return latest.bypass_side;
	case WIFI_TOPIC_BYPASS_OFFSET_CM_X10: return latest.bypass_offset;
	case WIFI_TOPIC_BYPASS_RESULT:        return latest.bypass_result;
	case WIFI_TOPIC_HEADING_ERR_X10:      return latest.heading_err_x10;
	default:                              return latest.fault;
	}
}

static UB frame_seq;
static WIFI_STATS stats;
static volatile WIFI_LINK_STATE link_state = WIFI_LINK_INIT;

/* Team's shared fault flag (wifi_attach_fault_flag), 0 = not attached.
   An ID is one word, so reading or writing it is atomic. */
static volatile ID flg_fault;

static ER data_lock(TMO tmo)  { return tk_loc_mtx(mtx_wifi_data, tmo); }
static void data_unlock(void) { (void)tk_unl_mtx(mtx_wifi_data); }

/* Bump a counter under the lock (a ++ is a read-modify-write). */
#define STAT_INC(field)						\
	do {							\
		if (data_lock(TMO_FEVR) == E_OK) {		\
			stats.field++;				\
			data_unlock();				\
		}						\
	} while (0)


/*
 * Validate the packed DRIVE argument.
 *
 * Bits 0-2: mode 0-6
 * Bits 3-6: throttle 0-15
 * Bit 7:    must be zero
 *
 * STOP must have zero throttle.
 * Moving modes must have nonzero throttle.
 */
static BOOL drive_arg_ok(H arg)
{
    UINT mode;
    UINT throttle;

    /* Only the lower seven bits may be used. */
    if (arg < 0 || (UH)arg > 0x7FU) {
        return FALSE;
    }

    mode = WIFI_DRIVE_MODE(arg);
    throttle = WIFI_DRIVE_THROTTLE(arg);

    /* Mode 7 is reserved. */
    if (mode > WIFI_DRIVE_MODE_REVERSE) {
        return FALSE;
    }

    /* STOP must have zero throttle. */
    if (mode == WIFI_DRIVE_MODE_STOP) {
        return (throttle == 0U) ? TRUE : FALSE;
    }

    /* Every moving mode needs nonzero throttle. */
    return (throttle > 0U) ? TRUE : FALSE;
}

/* SET_MODE argument: MANUAL, AUTO (disarmed) or arm AUTO, nothing else. */
static BOOL set_mode_arg_ok(H arg)
{
    return (arg == (H)WIFI_CONTROL_MODE_MANUAL ||
            arg == (H)WIFI_CONTROL_MODE_AUTO ||
            arg == (H)WIFI_CONTROL_AUTO_ARM) ? TRUE : FALSE;
}

/* A car-mode report is trusted for WIFI_CAR_MODE_MAX_AGE_MS; after that
   it reads UNKNOWN.  age_ms is (now - time of report), modulo 2^32.
   Pure helper, not in the header: wifi_car_reported_mode() and
   subsystem1_test.c call it. */
EXPORT UB wifi_car_mode_fresh(UB mode, UW age_ms)
{
    return (age_ms > WIFI_CAR_MODE_MAX_AGE_MS) ? (UB)WIFI_CAR_MODE_UNKNOWN
                                              : mode;
}


/* ------------------------------------------------------------------ *
 *  Public interface (subsystem1.h)
 * ------------------------------------------------------------------ */

EXPORT ER wifi_telemetry_publish(WIFI_TOPIC topic, INT value)
{
	UW v;
	ER er;

	if (topic >= WIFI_TOPIC_COUNT) {
		return E_PAR;
	}
	if (mtx_wifi_data <= 0) {
		return E_OBJ;
	}
	if (value < 0 || value > (INT)field_max[topic]) {
		STAT_INC(range_errors);
		return E_PAR;		/* would not fit its bits */
	}
	v = (UW)value;

	er = data_lock(TMO_FEVR);
	if (er < E_OK) {
		return er;
	}
	latest_set(topic, v);
	latest.present |= (UW)(1U << topic);
	stats.published++;
	data_unlock();

	return E_OK;
}

EXPORT ER wifi_command_poll(WIFI_COMMAND *cmd)
{
	INT sz;

	if (cmd == NULL) {
		return E_PAR;
	}
	if (mbf_wifi_rx <= 0) {
		return E_OBJ;
	}

	sz = tk_rcv_mbf(mbf_wifi_rx, cmd, TMO_POL);
	return (sz < E_OK) ? (ER)sz : E_OK;	/* E_TMOUT = no command */
}

EXPORT ER wifi_command_send(WIFI_CMD_ID id, H arg)
{
#if TM_REST_CLIENT
	UB  msg[3];
	INT len;
	ER  er;

	if (id == WIFI_CMD_NONE || id >= WIFI_CMD_COUNT) {
		return E_PAR;
	}
	if (id == WIFI_CMD_DRIVE && !drive_arg_ok(arg)) {
		return E_PAR;
	}
	if (id == WIFI_CMD_SET_MODE && !set_mode_arg_ok(arg)) {
		return E_PAR;
	}
	if (mbf_cmd_out <= 0) {
		return E_OBJ;
	}

	/* Same wire format as MQTT: 1 byte, or 3 with the argument. */
	len = 1;
	if (arg != 0) {
		msg[1] = (UB)((UH)arg & 0xFFU);
		msg[2] = (UB)((UH)arg >> 8);
		len = 3;
	}

	/* The lock is held across the send, which never waits (TMO_POL):
	   a sequence number is only used up if the command is queued, and
	   two tasks sending at once cannot queue out of order.  Never block
	   the caller on the network: full queue = E_TMOUT. */
	er = data_lock(TMO_FEVR);
	if (er < E_OK) {
		return er;
	}
	msg[0] = (UB)((id & WIFI_CMD_ID_MASK) |
		      ((cmd_seq & WIFI_CMD_SEQ_MASK) << WIFI_CMD_SEQ_SHIFT));
	er = tk_snd_mbf(mbf_cmd_out, msg, len, TMO_POL);
	if (er == E_OK) {
		cmd_seq = (UB)((cmd_seq + 1U) & WIFI_CMD_SEQ_MASK);
	}
	data_unlock();
	return er;
#else
	(void)id;
	(void)arg;
	return E_NOSPT;		/* only the REST=client build sends commands */
#endif
}

EXPORT WIFI_LINK_STATE wifi_get_state(void)
{
	return link_state;
}

EXPORT void wifi_get_stats(WIFI_STATS *out)
{
	static const WIFI_STATS zero = {0};

	if (out == NULL) {
		return;
	}
	if (data_lock(TMO_FEVR) == E_OK) {
		*out = stats;
		data_unlock();
	} else {
		*out = zero;		/* never hand back uninitialised counters */
	}
	out->state = link_state;
}

/* ------------------------------------------------------------------ *
 *  Shared fault flag
 *
 *  tk_set_flg ORs bits in; tk_clr_flg ANDs with its pattern, so clearing
 *  one bit is tk_clr_flg(id, ~bit).  Both are atomic in the kernel, which
 *  is the whole point: no read-modify-write of shared data in this file.
 * ------------------------------------------------------------------ */

/* TRUE if the bits were set: a flag is attached and tk_set_flg worked. */
static BOOL fault_flag_set(UINT bits)
{
	ID id = flg_fault;

	if (id <= 0) {
		return FALSE;
	}
	if (tk_set_flg(id, bits) != E_OK) {
		STAT_INC(flag_errors);
		return FALSE;
	}
	return TRUE;
}

static void fault_flag_clear(UINT bits)
{
	ID id = flg_fault;

	if (id > 0 && tk_clr_flg(id, ~bits) != E_OK) {
		STAT_INC(flag_errors);
	}
}

/* Bits 0-15 of the shared flag, or 0 if none is attached. */
static UW fault_flag_word(void)
{
	T_RFLG r;
	ID id = flg_fault;

	if (id <= 0) {
		return 0;
	}
	if (tk_ref_flg(id, &r) != E_OK) {
		STAT_INC(flag_errors);
		return 0;
	}
	return (UW)(r.flgptn & WIFI_FAULT_WORD_MASK);
}

/* Make the WiFi-loss bit match the link: set unless CONNECTED.
   wifi_task calls this on every pass (100 ms), so a bit left wrong, for
   example by wifi_attach_fault_flag() racing a link change, is put right
   within one pass.  It reads the flag first and only writes when the bit
   is wrong, so tasks waiting on the flag are not woken for nothing.
   WiFi is the only writer of this bit, so read-then-write is safe here;
   other tasks' bits are never touched (tk_set_flg / tk_clr_flg change
   only the bits named). */
static void fault_flag_sync_link(WIFI_LINK_STATE link)
{
	T_RFLG r;
	ID id = flg_fault;
	BOOL want, have;

	if (id <= 0) {
		return;
	}
	if (tk_ref_flg(id, &r) != E_OK) {
		STAT_INC(flag_errors);
		return;
	}
	want = (link != WIFI_LINK_CONNECTED) ? TRUE : FALSE;
	have = ((r.flgptn & WIFI_FAULT_WIFI_LOSS) != 0U) ? TRUE : FALSE;
	if (want == have) {
		return;
	}
	if (want) {
		(void)fault_flag_set(WIFI_FAULT_WIFI_LOSS);
	} else {
		fault_flag_clear(WIFI_FAULT_WIFI_LOSS);
	}
}

EXPORT ER wifi_attach_fault_flag(ID flgid)
{
	T_RFLG r;
	ID old;

	if (flgid < 0) {
		return E_ID;
	}
	if (flgid > 0 && tk_ref_flg(flgid, &r) != E_OK) {
		return E_NOEXS;		/* not a live event flag */
	}
	old = flg_fault;
	flg_fault = flgid;

	/* Take WiFi's loss bit off the flag it is leaving, so no stale
	   "WiFi lost" stays behind.  The ESTOP request bit is left alone:
	   it belongs to the Safety Monitor, which clears it.  The old flag
	   may already be deleted, so an error here is ignored. */
	if (old > 0 && old != flgid) {
		(void)tk_clr_flg(old, ~(UINT)WIFI_FAULT_WIFI_LOSS);
	}

	fault_flag_sync_link(link_state);	/* report the current link at once */
	return E_OK;
}

/* ------------------------------------------------------------------ *
 *  Telemetry frame (wire format in subsystem1.h)
 * ------------------------------------------------------------------ */

/* Append the low nbits of value at bit position *pos, LSB first. */
static void put_bits(UB *buf, UH *pos, UW value, UB nbits)
{
	UB i;

	for (i = 0; i < nbits; i++) {
		if (((value >> i) & 1U) != 0U) {
			buf[*pos >> 3] |= (UB)(1U << (*pos & 7U));
		}
		(*pos)++;
	}
}

/* Pack the latest values into one frame.  Returns WIFI_FRAME_BYTES, or an
   error (E_TMOUT if tmo is TMO_POL and the lock is busy).  Not in the
   header: only this file and subsystem1_test.c call it. */
EXPORT INT wifi_build_frame(UB *buf, INT buf_max, TMO tmo)
{
	UW value[WIFI_TOPIC_COUNT];
	UW present;
	WIFI_LINK_STATE link;
	UB seq;
	UH pos = 0;
	INT i;
	ER er;

	if (buf == NULL || buf_max < WIFI_FRAME_BYTES) {
		return E_PAR;
	}

	/* Copy out under the lock, pack outside it. */
	er = data_lock(tmo);
	if (er < E_OK) {
		return er;
	}
	for (i = 0; i < WIFI_TOPIC_COUNT; i++) {
		value[i] = latest_get((WIFI_TOPIC)i);
	}
	present  = latest.present;
	seq      = frame_seq++;
	data_unlock();

	/* Fault field = value published on WIFI_TOPIC_FAULT, plus the shared
	   fault flag's word (if attached), plus WiFi's own loss bit. */
	value[WIFI_TOPIC_FAULT] |= fault_flag_word();
	link = link_state;
	if (link != WIFI_LINK_CONNECTED) {
		value[WIFI_TOPIC_FAULT] |= WIFI_FAULT_WIFI_LOSS;
	}

	for (i = 0; i < WIFI_FRAME_BYTES; i++) {
		buf[i] = 0;
	}
	put_bits(buf, &pos, seq,      WIFI_BITS_SEQ);
	put_bits(buf, &pos, link,     WIFI_BITS_LINK);
	put_bits(buf, &pos, present,  WIFI_TOPIC_COUNT);
	for (i = 0; i < WIFI_TOPIC_COUNT; i++) {
		put_bits(buf, &pos, value[i], field_bits[i]);
	}

	return WIFI_FRAME_BYTES;
}

/* Queue one frame.  If the queue is full (broker unreachable), drop the
   OLDEST frame so the newest state is the one that survives. */
static void queue_frame(void)
{
	UB frame[WIFI_FRAME_BYTES];
	UB oldest[WIFI_FRAME_BYTES];
	INT len;

	len = wifi_build_frame(frame, (INT)sizeof(frame), TMO_FEVR);
	if (len < E_OK) {
		return;
	}
	if (tk_snd_mbf(mbf_wifi_tx, frame, len, TMO_POL) == E_TMOUT) {
		(void)tk_rcv_mbf(mbf_wifi_tx, oldest, TMO_POL);
		(void)tk_snd_mbf(mbf_wifi_tx, frame, len, TMO_POL);
		STAT_INC(dropped);
	}
}

/* ------------------------------------------------------------------ *
 *  Small string helpers (no libc dependency)
 * ------------------------------------------------------------------ */

static int append(char *dst, int len, int max, const char *src)
{
	while (*src != '\0' && len < max - 1) {
		dst[len++] = *src++;
	}
	dst[len] = '\0';
	return len;
}

static BOOL str_eq(const char *a, const char *b)
{
	while (*a != '\0' && *a == *b) {
		a++;
		b++;
	}
	return (*a == *b) ? TRUE : FALSE;
}

/* ------------------------------------------------------------------ *
 *  Hooks called by lib/liblwip/sysdepend/pico_rp2040/mqtt_utk.c
 * ------------------------------------------------------------------ */

/* Next telemetry frame to publish.  Returns payload length, 0 if none. */
int mqtt_utk_app_tx_take(char *topic, int topic_max, char *payload, int payload_max)
{
	INT sz;

	if (mbf_wifi_tx <= 0 || payload_max < WIFI_FRAME_BYTES ||
	    topic_max < (int)sizeof(WIFI_TEL_TOPIC)) {
		return 0;
	}

	sz = tk_rcv_mbf(mbf_wifi_tx, payload, TMO_POL);
	if (sz != WIFI_FRAME_BYTES) {
		return 0;
	}

	(void)append(topic, 0, topic_max, WIFI_TEL_TOPIC);
	return (int)sz;
}

void mqtt_utk_app_tx_done(int ok)
{
	if (ok) {
		STAT_INC(sent);
	} else {
		STAT_INC(send_failed);
	}
}

/* Decode one binary command (format in subsystem1.h) and hand it to the
 * Vehicle Controller.  Shared by MQTT and REST, so both transports accept
 * exactly the same bytes.  Returns:
 *   E_OK    queued (or PING: *ping is set and the caller answers it);
 *           also an ESTOP whose request bit was raised on the shared
 *           flag, even if the controller queue was full
 *   E_PAR   rejected: bad length or id, or a bad DRIVE arg (counted)
 *   E_QOVR  controller queue full (counted)
 * Nothing here prints: this is the e-stop path, and console output is
 * slow. */
static ER accept_command(const UB *data, int len, BOOL *ping)
{
	WIFI_COMMAND cmd = {0};
	BOOL estop_raised = FALSE;
	UB id;

	*ping = FALSE;

	/* Check the length BEFORE reading data[0]: an empty payload is
	   legal MQTT/HTTP and would otherwise read a stale byte. */
	if (data == NULL || (len != 1 && len != 3)) {
		STAT_INC(commands_rejected);
		return E_PAR;
	}
	id = (UB)(data[0] & WIFI_CMD_ID_MASK);
	if (id == WIFI_CMD_NONE || id >= WIFI_CMD_COUNT) {
		STAT_INC(commands_rejected);
		return E_PAR;
	}
	if (len == 3) {
		cmd.arg = (H)((UH)data[1] | ((UH)data[2] << 8));
	}
	if ((id == WIFI_CMD_DRIVE && !drive_arg_ok(cmd.arg)) ||
	    (id == WIFI_CMD_SET_MODE && !set_mode_arg_ok(cmd.arg))) {
		STAT_INC(commands_rejected);
		return E_PAR;
	}

	/* E-stop: raise the request bit first, before any locking or
	   queueing, so the Safety Monitor wakes as early as possible. */
	if (id == WIFI_CMD_ESTOP) {
		estop_raised = fault_flag_set(WIFI_EVT_ESTOP_REQ);
	}

	cmd.id  = id;
	cmd.seq = (UB)((data[0] >> WIFI_CMD_SEQ_SHIFT) & WIFI_CMD_SEQ_MASK);
	STAT_INC(commands_received);

	/* PING is answered by WiFi itself, so the link can be tested end to
	   end before any controller exists. */
	if (cmd.id == WIFI_CMD_PING) {
		*ping = TRUE;
		return E_OK;
	}

	if (tk_snd_mbf(mbf_wifi_rx, &cmd, sizeof(cmd), TMO_POL) != E_OK) {
		STAT_INC(commands_dropped);
		/* The car still stops if the request bit reached the Safety
		   Monitor, so do not tell the sender the ESTOP failed (REST
		   would answer 503 and the remote would report an error). */
		return estop_raised ? E_OK : E_QOVR;
	}
	return E_OK;
}

/* A complete MQTT message arrived (raw bytes, not a string).
 * Commands on WIFI_CMD_TOPIC use the binary format in subsystem1.h;
 * tools/wifi_mqtt_tool.py builds them. */
void mqtt_utk_app_rx(const char *topic, const UB *data, int len)
{
	UB frame[WIFI_FRAME_BYTES];
	BOOL ping;
	INT n;

	if (topic == NULL || data == NULL || !str_eq(topic, WIFI_CMD_TOPIC)) {
		return;			/* e.g. the heartbeat echo */
	}

	/* MQTT answers PING with an extra frame on car22/telemetry.
	   TMO_POL: never wait here. */
	if (accept_command(data, len, &ping) == E_OK && ping) {
		n = wifi_build_frame(frame, (INT)sizeof(frame), TMO_POL);
		if (n > 0) {
			(void)tk_snd_mbf(mbf_wifi_tx, frame, n, TMO_POL);
		}
	}
}

/* ------------------------------------------------------------------ *
 *  Hooks called by lib/liblwip/sysdepend/pico_rp2040/rest_utk_server.c
 *  (TM_REST_SERVER) and rest_utk_client.c (TM_REST_CLIENT)
 * ------------------------------------------------------------------ */

#if TM_REST_SERVER

static int uint_append(char *dst, int len, int max, UW v)
{
	char tmp[10];
	int  n = 0;

	do {
		tmp[n++] = (char)('0' + (v % 10U));
		v /= 10U;
	} while (v != 0U && n < (int)sizeof(tmp));
	while (n > 0 && len < max - 1) {
		dst[len++] = tmp[--n];
	}
	dst[len] = '\0';
	return len;
}

/* POST /cmd.  Returns the reply body length (0 = 204 No Content), or
   REST_UTK_BAD (400) / REST_UTK_BUSY (503).  PING replies with a frame. */
int rest_utk_app_cmd(const UB *data, int len, UB *reply, int reply_max)
{
	BOOL ping;
	ER er;
	INT n;

	er = accept_command(data, len, &ping);
	if (er == E_PAR) {
		return REST_UTK_BAD;
	}
	if (er != E_OK) {
		return REST_UTK_BUSY;
	}
	if (!ping) {
		return 0;
	}
	n = wifi_build_frame(reply, reply_max, TMO_POL);
	return (n > 0) ? (int)n : REST_UTK_BUSY;
}

/* GET /telemetry: a fresh frame with the latest values. */
int rest_utk_app_frame(UB *buf, int buf_max)
{
	INT n = wifi_build_frame(buf, buf_max, TMO_POL);

	if (n > 0) {
		STAT_INC(sent);
	}
	return (n > 0) ? (int)n : 0;
}

/* GET /: one line for a browser or curl. */
int rest_utk_app_status(char *buf, int buf_max)
{
	WIFI_STATS s;
	int n = 0;

	wifi_get_stats(&s);
	n = append(buf, n, buf_max, "car22 wifi ");
	n = append(buf, n, buf_max, state_name[s.state]);
	n = append(buf, n, buf_max, " cmds=");
	n = uint_append(buf, n, buf_max, s.commands_received);
	n = append(buf, n, buf_max, " rejected=");
	n = uint_append(buf, n, buf_max, s.commands_rejected);
	n = append(buf, n, buf_max, " frames=");
	n = uint_append(buf, n, buf_max, s.sent);
	n = append(buf, n, buf_max, "\n");
	return n;
}

#endif /* TM_REST_SERVER */

#if TM_REST_CLIENT

/* Next queued command to POST.  Returns its length, 0 if none. */
int rest_utk_app_cmd_take(UB *buf, int buf_max)
{
	UB  msg[3];
	INT sz;
	INT i;

	if (mbf_cmd_out <= 0 || buf_max < (int)sizeof(msg)) {
		return 0;
	}
	sz = tk_rcv_mbf(mbf_cmd_out, msg, TMO_POL);
	if (sz != 1 && sz != 3) {
		return 0;
	}
	for (i = 0; i < sz; i++) {
		buf[i] = msg[i];
	}
	return (int)sz;
}

/* 1 if cmd is a DRIVE: the handheld resends it every IMU sample, so the
   REST client lets a due GET /telemetry go first (the car's MANUAL/AUTO
   report must stay fresh, see wifi_car_manual_selected()). */
int rest_utk_app_cmd_is_stream(const UB *cmd, int len)
{
	return (cmd != NULL && len > 0 &&
		(cmd[0] & 0x07U) == WIFI_CMD_DRIVE) ? 1 : 0;
}

/* The car answered a POST /cmd (http_status > 0), or it was dropped
   after the retries (http_status < 0). */
void rest_utk_app_cmd_done(const UB *cmd, int len, int http_status)
{
	(void)cmd;
	(void)len;
	if (http_status >= 200 && http_status < 300) {
		STAT_INC(sent);
	} else {
		STAT_INC(send_failed);
	}
}

/* Read nbits at bit position *pos, LSB first (inverse of put_bits). */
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

/* A missing/old mode report cannot keep Pico #1 driving indefinitely. */
EXPORT UB wifi_car_reported_mode(void)
{
    SYSTIM now;
    if (wifi_get_state() != WIFI_LINK_CONNECTED ||
        tk_get_otm(&now) != E_OK)
        return WIFI_CAR_MODE_UNKNOWN;
    return wifi_car_mode_fresh(car_reported_mode,
                               (UW)(now.lo - car_reported_at_ms));
}

EXPORT BOOL wifi_car_manual_selected(void)
{
    SYSTIM now;
    if (wifi_get_state() != WIFI_LINK_CONNECTED) {
        car_reported_mode = WIFI_CAR_MODE_UNKNOWN;
        return FALSE;
    }
    if (tk_get_otm(&now) != E_OK ||
        wifi_car_mode_fresh(car_reported_mode,
                            (UW)(now.lo - car_reported_at_ms)) !=
        WIFI_CAR_MODE_MANUAL) {
        return FALSE;
    }
    return TRUE;
}

/* GET /telemetry answered: decode the car's frame and update ownership. */
void rest_utk_app_telemetry(const UB *frame, int len)
{
	UW link, present, state;
	UH pos = 0;

	if (frame == NULL || len != WIFI_FRAME_BYTES) {
        car_reported_mode = WIFI_CAR_MODE_UNKNOWN;
		tm_printf((UB*)"rest: telemetry has %d bytes, expected %d\n",
			  len, WIFI_FRAME_BYTES);
		return;
	}
	/* The remote only needs the owner: seq, link, present, then STATE is
	   the first field.  The dashboard decodes the rest of the frame. */
	(void)get_bits(frame, &pos, WIFI_BITS_SEQ);
	link     = get_bits(frame, &pos, WIFI_BITS_LINK);
	present  = get_bits(frame, &pos, WIFI_TOPIC_COUNT);
	state    = get_bits(frame, &pos, WIFI_BITS_STATE);

    /* State is valid only if the car included the STATE present bit.
     * Preserve every other field, and reject unknown states or link loss. */
    {
        UB next_mode = WIFI_CAR_MODE_UNKNOWN;
        SYSTIM now;
        if ((present & (1U << WIFI_TOPIC_STATE)) != 0U &&
            link == WIFI_LINK_CONNECTED &&
            (state == WIFI_CAR_MODE_MANUAL || state == WIFI_CAR_MODE_AUTO) &&
            tk_get_otm(&now) == E_OK) {
            next_mode = (UB)state;
            car_reported_at_ms = now.lo;
        }
        if (next_mode != car_reported_mode) {
            tm_printf((UB*)"[IMU MODE] car=%s; %s\n",
                      next_mode == WIFI_CAR_MODE_MANUAL ? "MANUAL" :
                      next_mode == WIFI_CAR_MODE_AUTO ? "AUTO" : "UNKNOWN",
                      next_mode == WIFI_CAR_MODE_MANUAL ? "DRIVE allowed" : "DRIVE paused");
        }
        car_reported_mode = next_mode;
    }


}

#else
/* Car builds never grant handheld DRIVE permission. */
EXPORT BOOL wifi_car_manual_selected(void) { return FALSE; }
EXPORT UB wifi_car_reported_mode(void) { return WIFI_CAR_MODE_UNKNOWN; }
#endif /* TM_REST_CLIENT */

/* ------------------------------------------------------------------ *
 *  WiFi task: tracks link state, queues frames, prints a report
 * ------------------------------------------------------------------ */

#define WIFI_TASK_PERIOD_MS 100
#define WIFI_REPORT_MS      10000

/* 1: publish a counting distance (0..WIFI_MAX_DISTANCE_MM, wraps) for testing the link
   without any other subsystem.  Now 0: real data flows, because the motion
   bench in app_main.c publishes Buddy 2's measured distance, and the demo
   counter would overwrite it.  Keep it 0 in test builds too: the unit tests
   run while wifi_task is running, and a demo value landing mid-test would
   break them. */
#define WIFI_DEMO_TELEMETRY 0

/* REST controller only: send a harmless PING to the car every
   WIFI_DEMO_CMD_MS, so the command path can be seen working before any
   real remote-control task calls wifi_command_send().  0 = off. */
#if TM_REST_CLIENT && !APP_TEST
#ifndef WIFI_DEMO_CMD_MS
#define WIFI_DEMO_CMD_MS 0
#endif
#else
#undef WIFI_DEMO_CMD_MS
#define WIFI_DEMO_CMD_MS 0
#endif

/* Frames are only queued for MQTT to publish.  A REST-only image serves
   frames on request instead, so queueing would just fill and drop. */
#if TM_REST && !TM_MQTT
#define WIFI_QUEUE_FRAMES 0
#else
#define WIFI_QUEUE_FRAMES 1
#endif

static WIFI_LINK_STATE read_link_state(void)
{
#if TM_WIFI_CYW43
	T_CYW43_UTK_STATUS st;

	cyw43_utk_get_status(&st);

	if (st.init_complete && !st.ready) {
		return WIFI_LINK_RADIO_FAULT;
	}
	if (!st.ready) {
		return WIFI_LINK_INIT;
	}
	if (st.link_status != CYW43_LINK_UP_VALUE) {
		return WIFI_LINK_JOINING;
	}
	if (st.ip_addr == 0) {
		return WIFI_LINK_WAIT_IP;
	}
	/* CONNECTED = at least one transport is working: MQTT holds a broker
	   connection, or REST is listening (car) / the car answers (controller). */
	if (mqtt_utk_is_connected != NULL && mqtt_utk_is_connected()) {
		return WIFI_LINK_CONNECTED;
	}
	if (rest_utk_is_connected != NULL && rest_utk_is_connected()) {
		return WIFI_LINK_CONNECTED;
	}
	return WIFI_LINK_CONNECTING;
#else
	return WIFI_LINK_INIT;		/* built with WIFI=none */
#endif
}

static void wifi_task(INT stacd, void *exinf)
{
	WIFI_LINK_STATE now;
	WIFI_STATS s;
	INT report_elapsed = 0;
	INT frame_elapsed = 0;
#if WIFI_DEMO_TELEMETRY
	INT demo_value = 0;
#endif
#if WIFI_DEMO_CMD_MS
	INT demo_cmd_elapsed = 0;
	ER  er;
#endif

	(void)stacd;
	(void)exinf;

	for (;;) {
		now = read_link_state();
		if (now != link_state) {
			if (link_state == WIFI_LINK_CONNECTED) {
				STAT_INC(reconnects);
			}
			tm_printf((UB*)"wifi: state %s -> %s\n",
				  state_name[link_state], state_name[now]);
			link_state = now;
		}
		/* Every pass, not only on a change: corrects the loss bit
		   if anything left it wrong (see fault_flag_sync_link). */
		fault_flag_sync_link(link_state);

		frame_elapsed += WIFI_TASK_PERIOD_MS;
		if (frame_elapsed >= WIFI_FRAME_PERIOD_MS) {
			frame_elapsed = 0;
#if WIFI_DEMO_TELEMETRY
			(void)wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM,
						     demo_value);
			demo_value = (demo_value + 1) % (WIFI_MAX_DISTANCE_MM + 1);
#endif
#if WIFI_QUEUE_FRAMES
			queue_frame();
#endif
		}

#if WIFI_DEMO_CMD_MS
		demo_cmd_elapsed += WIFI_TASK_PERIOD_MS;
		if (demo_cmd_elapsed >= WIFI_DEMO_CMD_MS) {
			demo_cmd_elapsed = 0;
			er = wifi_command_send(WIFI_CMD_PING, 0);
			if (er != E_OK) {
				tm_printf((UB*)"wifi: demo PING not queued, er=%d\n",
					  (int)er);
			}
		}
#endif

		report_elapsed += WIFI_TASK_PERIOD_MS;
		if (report_elapsed >= WIFI_REPORT_MS) {
			report_elapsed = 0;
			wifi_get_stats(&s);
			tm_printf((UB*)"wifi: %s published=%u range_err=%u sent=%u"
				  " dropped=%u failed=%u cmds=%u rejected=%u"
				  " cmd_dropped=%u reconnects=%u flag_err=%u\n",
				  state_name[s.state], (unsigned)s.published,
				  (unsigned)s.range_errors, (unsigned)s.sent,
				  (unsigned)s.dropped, (unsigned)s.send_failed,
				  (unsigned)s.commands_received,
				  (unsigned)s.commands_rejected,
				  (unsigned)s.commands_dropped,
				  (unsigned)s.reconnects,
				  (unsigned)s.flag_errors);
		}

		tk_dly_tsk(WIFI_TASK_PERIOD_MS);
	}
}

/* ------------------------------------------------------------------ *
 *  init / start (called from usermain)
 * ------------------------------------------------------------------ */

EXPORT ER subsystem1_init(void)
{
	T_CMBF cmbf = {0};
	T_CMTX cmtx = {0};

	cmbf.mbfatr = TA_TFIFO;
	cmbf.bufsz  = WIFI_FRAME_DEPTH * MBF_COST(WIFI_FRAME_BYTES);
	cmbf.maxmsz = WIFI_FRAME_BYTES;
	mbf_wifi_tx = tk_cre_mbf(&cmbf);
	if (mbf_wifi_tx < E_OK) {
		return mbf_wifi_tx;
	}

	cmbf.bufsz  = WIFI_RX_DEPTH * MBF_COST(sizeof(WIFI_COMMAND));
	cmbf.maxmsz = sizeof(WIFI_COMMAND);
	mbf_wifi_rx = tk_cre_mbf(&cmbf);
	if (mbf_wifi_rx < E_OK) {
		return mbf_wifi_rx;
	}

#if TM_REST_CLIENT
	cmbf.bufsz  = WIFI_TX_CMD_DEPTH * MBF_COST(3);
	cmbf.maxmsz = 3;			/* 1- or 3-byte command */
	mbf_cmd_out = tk_cre_mbf(&cmbf);
	if (mbf_cmd_out < E_OK) {
		return mbf_cmd_out;
	}
#endif

	cmtx.mtxatr = TA_INHERIT;
	mtx_wifi_data = tk_cre_mtx(&cmtx);
	return (mtx_wifi_data < E_OK) ? mtx_wifi_data : E_OK;
}

EXPORT ER subsystem1_start(void)
{
	ID task_id = app_start_task(wifi_task, WIFI_PRI_MAIN, 0, "wifi_task");
	return (task_id < E_OK) ? task_id : E_OK;
}
