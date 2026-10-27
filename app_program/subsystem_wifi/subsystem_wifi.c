/*
 *	subsystem_wifi.c
 *	WiFi, commands and telemetry (Buddy 1).
 *
 *	Data flow
 *	  any task --wifi_telemetry_publish()--> mbf_wifi_tx
 *	           --mqtt_utk_app_tx_take()----> MQTT  car22/telemetry/<topic>
 *	  MQTT car22/cmd --mqtt_utk_app_rx()---> mbf_wifi_rx
 *	           --wifi_command_poll()-------> Vehicle Controller
 *
 *	The mqtt_utk_app_* hooks run in the kernel's cyw43_utk_task (task
 *	context, never an ISR).  wifi_telemetry_publish() takes a mutex, so it
 *	must not be called from an interrupt handler either.
 *
 *	Record every pin, task, object and interface in TEAM.md.
 */

#include "subsystem_wifi.h"

#if TM_WIFI_CYW43
#include "cyw43_utk.h"
#endif

typedef struct {
	UB topic;
	UB reserved[3];
	INT value;
} WIFI_TX_RECORD;

/* Space one message takes inside a message buffer (header + body). */
#define MBF_COST(msgsz) (sizeof(INT) + (msgsz))

#define WIFI_TOPIC_PREFIX  "car22/telemetry/"
#define WIFI_CMD_TOPIC     "car22/cmd"	/* must match MQTT_CMD_TOPIC */

static const char * const topic_name[WIFI_TOPIC_COUNT] = {
	"state",
	"distance",
	"hump_peak",
	"obstacle",
	"barcode",
	"fault",
};

static const char * const state_name[] = {
	"INIT", "JOINING", "WAIT_IP", "CONNECTING",
	"CONNECTED", "RECOVERING", "RADIO_FAULT"
};

#define CYW43_LINK_UP_VALUE 3	/* CYW43_LINK_UP in cyw43.h */

extern int mqtt_utk_is_connected(void) __attribute__((weak));

/* ------------------------------------------------------------------ *
 *  Kernel objects and shared state
 * ------------------------------------------------------------------ */

static ID mbf_wifi_tx;		/* any task -> MQTT          */
static ID mbf_wifi_rx;		/* MQTT -> controller        */
static ID mtx_wifi_stats;	/* guards stats below        */

static WIFI_STATS stats;
static volatile WIFI_LINK_STATE link_state = WIFI_LINK_INIT;
static UW cmd_seq;

static void stats_lock(void)   { (void)tk_loc_mtx(mtx_wifi_stats, TMO_FEVR); }
static void stats_unlock(void) { (void)tk_unl_mtx(mtx_wifi_stats); }

/* ------------------------------------------------------------------ *
 *  Public interface (subsystem_wifi.h)
 * ------------------------------------------------------------------ */

EXPORT ER wifi_telemetry_publish(WIFI_TOPIC topic, INT value)
{
	WIFI_TX_RECORD rec = {0};
	ER er;

	if ((UINT)topic >= WIFI_TOPIC_COUNT) {
		return E_PAR;
	}
	if (mbf_wifi_tx <= 0) {
		return E_OBJ;
	}

	rec.topic = (UB)topic;
	rec.value = value;

	/* Never block a control task on the network: drop if full. */
	er = tk_snd_mbf(mbf_wifi_tx, &rec, sizeof(rec), TMO_POL);

	stats_lock();
	if (er == E_OK) {
		stats.published++;
	} else {
		stats.dropped++;
	}
	stats_unlock();

	return er;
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

EXPORT WIFI_LINK_STATE wifi_get_state(void)
{
	return link_state;
}

EXPORT void wifi_get_stats(WIFI_STATS *out)
{
	if (out == NULL) {
		return;
	}
	stats_lock();
	*out = stats;
	stats_unlock();
	out->state = link_state;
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

static char lower(char c)
{
	return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

/* Does the first word of s equal word (case-insensitive)?  On a match,
   *rest points just past the word. */
static BOOL word_is(const char *s, const char *word, const char **rest)
{
	while (*word != '\0') {
		if (lower(*s) != *word) {
			return FALSE;
		}
		s++;
		word++;
	}
	if (*s != '\0' && *s != ' ') {
		return FALSE;
	}
	*rest = s;
	return TRUE;
}

static INT parse_int(const char *s)
{
	INT v = 0;
	BOOL neg = FALSE;

	while (*s == ' ') {
		s++;
	}
	if (*s == '-') {
		neg = TRUE;
		s++;
	}
	while (*s >= '0' && *s <= '9') {
		v = v * 10 + (*s - '0');
		s++;
	}
	return neg ? -v : v;
}

/* ------------------------------------------------------------------ *
 *  Hooks called by lib/liblwip/sysdepend/pico_rp2040/mqtt_utk.c
 * ------------------------------------------------------------------ */

/* Next telemetry message to publish.  Returns payload length, 0 if none. */
int mqtt_utk_app_tx_take(char *topic, int topic_max, char *payload, int payload_max)
{
	WIFI_TX_RECORD rec;
	UB num[16];
	INT sz;
	int len;

	if (mbf_wifi_tx <= 0 || topic_max < 2 || payload_max < 2) {
		return 0;
	}

	sz = tk_rcv_mbf(mbf_wifi_tx, &rec, TMO_POL);
	if (sz != (INT)sizeof(rec) || rec.topic >= WIFI_TOPIC_COUNT) {
		return 0;
	}

	len = append(topic, 0, topic_max, WIFI_TOPIC_PREFIX);
	(void)append(topic, len, topic_max, topic_name[rec.topic]);

	(void)tm_sprintf(num, (const UB*)"%d", (int)rec.value);
	return append(payload, 0, payload_max, (const char*)num);
}

void mqtt_utk_app_tx_done(int ok)
{
	stats_lock();
	if (ok) {
		stats.sent++;
	} else {
		stats.send_failed++;
	}
	stats_unlock();
}

/* A complete MQTT message arrived.  Commands on WIFI_CMD_TOPIC are
 *   stop | start | estop | ping   [optional integer argument]
 * e.g.  mosquitto_pub -t car22/cmd -m "stop" */
void mqtt_utk_app_rx(const char *topic, const char *payload)
{
	WIFI_COMMAND cmd = {0};
	const char *rest = "";
	ER er;

	if (topic == NULL || payload == NULL || !str_eq(topic, WIFI_CMD_TOPIC)) {
		return;			/* e.g. the heartbeat echo */
	}

	if (word_is(payload, "estop", &rest)) {
		cmd.id = WIFI_CMD_ESTOP;
	} else if (word_is(payload, "stop", &rest)) {
		cmd.id = WIFI_CMD_STOP;
	} else if (word_is(payload, "start", &rest)) {
		cmd.id = WIFI_CMD_START;
	} else if (word_is(payload, "ping", &rest)) {
		cmd.id = WIFI_CMD_PING;
	} else {
		tm_printf((UB*)"wifi: unknown command \"%s\"\n", payload);
		return;
	}
	cmd.arg = parse_int(rest);

	stats_lock();
	stats.commands_received++;
	cmd.seq = ++cmd_seq;
	stats_unlock();

	/* PING is answered here, so the link can be tested end to end
	   before any controller exists. */
	if (cmd.id == WIFI_CMD_PING) {
		(void)wifi_telemetry_publish(WIFI_TOPIC_STATE, (INT)link_state);
		return;
	}

	er = tk_snd_mbf(mbf_wifi_rx, &cmd, sizeof(cmd), TMO_POL);
	tm_printf((UB*)"wifi: command %d arg=%d seq=%u %s\n", (int)cmd.id,
		  (int)cmd.arg, (unsigned)cmd.seq,
		  (er == E_OK) ? "queued" : "DROPPED (queue full)");
}

/* ------------------------------------------------------------------ *
 *  WiFi task: tracks link state, prints a periodic report
 * ------------------------------------------------------------------ */

#define WIFI_TASK_PERIOD_MS 100
#define WIFI_REPORT_MS      10000

/* 1: publish a counting "distance" every second, for testing the link
   without any other subsystem.  Set to 0 once real data flows. */
#define WIFI_DEMO_TELEMETRY 1
#define WIFI_DEMO_PERIOD_MS 1000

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
	if (mqtt_utk_is_connected != NULL && mqtt_utk_is_connected()) {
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
	INT elapsed = 0;
#if WIFI_DEMO_TELEMETRY
	INT demo_elapsed = 0;
	INT demo_value = 0;
#endif

	(void)stacd;
	(void)exinf;

	for (;;) {
		now = read_link_state();
		if (now != link_state) {
			if (link_state == WIFI_LINK_CONNECTED) {
				stats_lock();
				stats.reconnects++;
				stats_unlock();
			}
			tm_printf((UB*)"wifi: state %s -> %s\n",
				  state_name[link_state], state_name[now]);
			link_state = now;
		}

#if WIFI_DEMO_TELEMETRY
		demo_elapsed += WIFI_TASK_PERIOD_MS;
		if (demo_elapsed >= WIFI_DEMO_PERIOD_MS) {
			demo_elapsed = 0;
			(void)wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_CM, demo_value++);
		}
#endif

		elapsed += WIFI_TASK_PERIOD_MS;
		if (elapsed >= WIFI_REPORT_MS) {
			elapsed = 0;
			wifi_get_stats(&s);
			tm_printf((UB*)"wifi: %s published=%u sent=%u dropped=%u"
				  " failed=%u cmds=%u reconnects=%u\n",
				  state_name[s.state], (unsigned)s.published,
				  (unsigned)s.sent, (unsigned)s.dropped,
				  (unsigned)s.send_failed,
				  (unsigned)s.commands_received,
				  (unsigned)s.reconnects);
		}

		tk_dly_tsk(WIFI_TASK_PERIOD_MS);
	}
}

/* ------------------------------------------------------------------ *
 *  init / start (called from usermain)
 * ------------------------------------------------------------------ */

EXPORT ER subsystem_wifi_init(void)
{
	T_CMBF cmbf = {0};
	T_CMTX cmtx = {0};

	cmbf.mbfatr = TA_TFIFO;
	cmbf.bufsz  = WIFI_TX_DEPTH * MBF_COST(sizeof(WIFI_TX_RECORD));
	cmbf.maxmsz = sizeof(WIFI_TX_RECORD);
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

	cmtx.mtxatr = TA_INHERIT;
	mtx_wifi_stats = tk_cre_mtx(&cmtx);
	return (mtx_wifi_stats < E_OK) ? mtx_wifi_stats : E_OK;
}

EXPORT ER subsystem_wifi_start(void)
{
	ID task_id = app_start_task(wifi_task, WIFI_PRI_MAIN, 0, "wifi_task");
	return (task_id < E_OK) ? task_id : E_OK;
}
