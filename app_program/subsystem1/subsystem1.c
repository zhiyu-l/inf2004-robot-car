/*
 * Subsystem 1: WiFi, commands and telemetry (Buddy 1).
 * Integration edition: real motion distance replaces demo telemetry.
 * Public interfaces and 75-bit / 10-byte telemetry format are unchanged.
 * MQTT and REST hooks execute on the existing radio/lwIP service task.
 */
#include "subsystem1.h"
#if TM_WIFI_CYW43
#include "cyw43_utk.h"
#endif

#define MBF_ROUND(sz) (((sz) + sizeof(INT) - 1) & ~(sizeof(INT) - 1))
#define MBF_COST(msgsz) (sizeof(INT) + MBF_ROUND(msgsz))
#define WIFI_TEL_TOPIC "car22/telemetry"
#define WIFI_CMD_TOPIC "car22/cmd"
#define WIFI_CMD_ID_MASK 0x07U
#define WIFI_CMD_SEQ_SHIFT 3U
#define WIFI_CMD_SEQ_MASK 0x1FU
#define CYW43_LINK_UP_VALUE 3
#define REST_UTK_BAD (-1)
#define REST_UTK_BUSY (-2)

static const char * const state_name[] = {
    "INIT", "JOINING", "WAIT_IP", "CONNECTING",
    "CONNECTED", "RECOVERING", "RADIO_FAULT"
};
static const UH field_max[WIFI_TOPIC_COUNT] = {
    WIFI_MAX_STATE, WIFI_MAX_DISTANCE_MM, WIFI_MAX_HUMP_PEAK_MM,
    WIFI_MAX_OBSTACLE_CM_X10, WIFI_MAX_BARCODE, WIFI_MAX_FAULT
};
extern int mqtt_utk_is_connected(void) __attribute__((weak));
extern int rest_utk_is_connected(void) __attribute__((weak));

static ID mbf_wifi_tx;
static ID mbf_wifi_rx;
static ID mtx_wifi_data;
#if TM_REST_CLIENT
static ID mbf_cmd_out;
static UB cmd_seq;
#endif

/* In-memory packing only. Wire layout is defined by wifi_build_frame(). */
static struct {
    UW state : WIFI_BITS_STATE;
    UW hump_peak_mm : WIFI_BITS_HUMP_PEAK_MM;
    UW barcode : WIFI_BITS_BARCODE;
    UW fault : WIFI_BITS_FAULT;
    UW distance_mm : WIFI_BITS_DISTANCE_MM;
    UW obstacle_cm_x10 : WIFI_BITS_OBSTACLE_CM_X10;
    UW present : WIFI_TOPIC_COUNT;
} latest;
typedef char latest_must_be_two_words[(sizeof(latest) == 8) ? 1 : -1];
static UB frame_seq;
static WIFI_STATS stats;
static volatile WIFI_LINK_STATE link_state = WIFI_LINK_INIT;
static volatile ID flg_fault;

static ER data_lock(TMO tmo) { return tk_loc_mtx(mtx_wifi_data, tmo); }
static void data_unlock(void) { (void)tk_unl_mtx(mtx_wifi_data); }
#define STAT_INC(field) do { \
    if (data_lock(TMO_FEVR) == E_OK) { \
        stats.field++; \
        data_unlock(); \
    } \
} while (0)

static BOOL drive_arg_ok(H arg)
{
    return ((arg & ~(H)0x7) == 0 &&
            WIFI_DRIVE_STEER(arg) <= WIFI_DRIVE_STEER_RIGHT) ? TRUE : FALSE;
}

EXPORT ER wifi_telemetry_publish(WIFI_TOPIC topic, INT value)
{
    UW v;
    ER er;
    if (topic >= WIFI_TOPIC_COUNT) return E_PAR;
    if (mtx_wifi_data <= 0) return E_OBJ;
    if (value < 0 || value > (INT)field_max[topic]) {
        STAT_INC(range_errors);
        return E_PAR;
    }
    v = (UW)value;
    er = data_lock(TMO_FEVR);
    if (er < E_OK) return er;
    switch (topic) {
    case WIFI_TOPIC_STATE: latest.state = v; break;
    case WIFI_TOPIC_DISTANCE_MM: latest.distance_mm = v; break;
    case WIFI_TOPIC_HUMP_PEAK_MM: latest.hump_peak_mm = v; break;
    case WIFI_TOPIC_OBSTACLE_CM_X10: latest.obstacle_cm_x10 = v; break;
    case WIFI_TOPIC_BARCODE: latest.barcode = v; break;
    default: latest.fault = v; break;
    }
    latest.present |= (UW)(1U << topic);
    stats.published++;
    data_unlock();
    return E_OK;
}

EXPORT ER wifi_command_poll(WIFI_COMMAND *cmd)
{
    INT sz;
    if (cmd == NULL) return E_PAR;
    if (mbf_wifi_rx <= 0) return E_OBJ;
    sz = tk_rcv_mbf(mbf_wifi_rx, cmd, TMO_POL);
    return (sz < E_OK) ? (ER)sz : E_OK;
}

EXPORT ER wifi_command_send(WIFI_CMD_ID id, H arg)
{
#if TM_REST_CLIENT
    UB msg[3];
    INT len;
    ER er;
    if (id == WIFI_CMD_NONE || id >= WIFI_CMD_COUNT) return E_PAR;
    if (id == WIFI_CMD_DRIVE && !drive_arg_ok(arg)) return E_PAR;
    if (mbf_cmd_out <= 0) return E_OBJ;
    len = 1;
    if (arg != 0) {
        msg[1] = (UB)((UH)arg & 0xFFU);
        msg[2] = (UB)((UH)arg >> 8);
        len = 3;
    }
    er = data_lock(TMO_FEVR);
    if (er < E_OK) return er;
    msg[0] = (UB)((id & WIFI_CMD_ID_MASK) |
                 ((cmd_seq & WIFI_CMD_SEQ_MASK) << WIFI_CMD_SEQ_SHIFT));
    er = tk_snd_mbf(mbf_cmd_out, msg, len, TMO_POL);
    if (er == E_OK) cmd_seq = (UB)((cmd_seq + 1U) & WIFI_CMD_SEQ_MASK);
    data_unlock();
    return er;
#else
    (void)id;
    (void)arg;
    return E_NOSPT;
#endif
}

EXPORT WIFI_LINK_STATE wifi_get_state(void) { return link_state; }

EXPORT void wifi_get_stats(WIFI_STATS *out)
{
    static const WIFI_STATS zero = {0};
    if (out == NULL) return;
    if (data_lock(TMO_FEVR) == E_OK) {
        *out = stats;
        data_unlock();
    } else {
        *out = zero;
    }
    out->state = link_state;
}

static BOOL fault_flag_set(UINT bits)
{
    ID id = flg_fault;
    if (id <= 0) return FALSE;
    if (tk_set_flg(id, bits) != E_OK) {
        STAT_INC(flag_errors);
        return FALSE;
    }
    return TRUE;
}

static void fault_flag_clear(UINT bits)
{
    ID id = flg_fault;
    if (id > 0 && tk_clr_flg(id, ~bits) != E_OK) STAT_INC(flag_errors);
}

static UW fault_flag_word(void)
{
    T_RFLG r;
    ID id = flg_fault;
    if (id <= 0) return 0;
    if (tk_ref_flg(id, &r) != E_OK) {
        STAT_INC(flag_errors);
        return 0;
    }
    return (UW)(r.flgptn & WIFI_FAULT_WORD_MASK);
}

static void fault_flag_sync_link(WIFI_LINK_STATE link)
{
    T_RFLG r;
    ID id = flg_fault;
    BOOL want, have;
    if (id <= 0) return;
    if (tk_ref_flg(id, &r) != E_OK) {
        STAT_INC(flag_errors);
        return;
    }
    want = (link != WIFI_LINK_CONNECTED) ? TRUE : FALSE;
    have = ((r.flgptn & WIFI_FAULT_WIFI_LOSS) != 0U) ? TRUE : FALSE;
    if (want == have) return;
    if (want) (void)fault_flag_set(WIFI_FAULT_WIFI_LOSS);
    else fault_flag_clear(WIFI_FAULT_WIFI_LOSS);
}

EXPORT ER wifi_attach_fault_flag(ID flgid)
{
    T_RFLG r;
    ID old;
    if (flgid < 0) return E_ID;
    if (flgid > 0 && tk_ref_flg(flgid, &r) != E_OK) return E_NOEXS;
    old = flg_fault;
    flg_fault = flgid;
    if (old > 0 && old != flgid)
        (void)tk_clr_flg(old, ~(UINT)WIFI_FAULT_WIFI_LOSS);
    fault_flag_sync_link(link_state);
    return E_OK;
}

static void put_bits(UB *buf, UH *pos, UW value, UB nbits)
{
    UB i;
    for (i = 0; i < nbits; i++) {
        if (((value >> i) & 1U) != 0U)
            buf[*pos >> 3] |= (UB)(1U << (*pos & 7U));
        (*pos)++;
    }
}

EXPORT INT wifi_build_frame(UB *buf, INT buf_max, TMO tmo)
{
    UW state, distance, hump, obstacle, barcode, fault, present;
    WIFI_LINK_STATE link;
    UB seq;
    UH pos = 0;
    INT i;
    ER er;
    if (buf == NULL || buf_max < WIFI_FRAME_BYTES) return E_PAR;
    er = data_lock(tmo);
    if (er < E_OK) return er;
    state = latest.state;
    distance = latest.distance_mm;
    hump = latest.hump_peak_mm;
    obstacle = latest.obstacle_cm_x10;
    barcode = latest.barcode;
    fault = latest.fault;
    present = latest.present;
    seq = frame_seq++;
    data_unlock();
    fault |= fault_flag_word();
    link = link_state;
    if (link != WIFI_LINK_CONNECTED) fault |= WIFI_FAULT_WIFI_LOSS;
    for (i = 0; i < WIFI_FRAME_BYTES; i++) buf[i] = 0;
    put_bits(buf, &pos, seq, WIFI_BITS_SEQ);
    put_bits(buf, &pos, link, WIFI_BITS_LINK);
    put_bits(buf, &pos, present, WIFI_TOPIC_COUNT);
    put_bits(buf, &pos, state, WIFI_BITS_STATE);
    put_bits(buf, &pos, distance, WIFI_BITS_DISTANCE_MM);
    put_bits(buf, &pos, hump, WIFI_BITS_HUMP_PEAK_MM);
    put_bits(buf, &pos, obstacle, WIFI_BITS_OBSTACLE_CM_X10);
    put_bits(buf, &pos, barcode, WIFI_BITS_BARCODE);
    put_bits(buf, &pos, fault, WIFI_BITS_FAULT);
    return WIFI_FRAME_BYTES;
}

static void queue_frame(void)
{
    UB frame[WIFI_FRAME_BYTES];
    UB oldest[WIFI_FRAME_BYTES];
    INT len = wifi_build_frame(frame, (INT)sizeof(frame), TMO_FEVR);
    if (len < E_OK) return;
    if (tk_snd_mbf(mbf_wifi_tx, frame, len, TMO_POL) == E_TMOUT) {
        (void)tk_rcv_mbf(mbf_wifi_tx, oldest, TMO_POL);
        (void)tk_snd_mbf(mbf_wifi_tx, frame, len, TMO_POL);
        STAT_INC(dropped);
    }
}

static int append(char *dst, int len, int max, const char *src)
{
    while (*src != '\0' && len < max - 1) dst[len++] = *src++;
    dst[len] = '\0';
    return len;
}
static BOOL str_eq(const char *a, const char *b)
{
    while (*a != '\0' && *a == *b) { a++; b++; }
    return (*a == *b) ? TRUE : FALSE;
}

int mqtt_utk_app_tx_take(char *topic, int topic_max, char *payload, int payload_max)
{
    INT sz;
    if (mbf_wifi_tx <= 0 || payload_max < WIFI_FRAME_BYTES ||
        topic_max < (int)sizeof(WIFI_TEL_TOPIC)) return 0;
    sz = tk_rcv_mbf(mbf_wifi_tx, payload, TMO_POL);
    if (sz != WIFI_FRAME_BYTES) return 0;
    (void)append(topic, 0, topic_max, WIFI_TEL_TOPIC);
    return (int)sz;
}
void mqtt_utk_app_tx_done(int ok)
{
    if (ok) STAT_INC(sent);
    else STAT_INC(send_failed);
}

/* Preserve existing command handling. This file queues commands; it does
 * not itself operate motors or implement a complete safety monitor.
 */
static ER accept_command(const UB *data, int len, BOOL *ping)
{
    WIFI_COMMAND cmd = {0};
    BOOL estop_raised = FALSE;
    UB id;
    *ping = FALSE;
    if (data == NULL || (len != 1 && len != 3)) {
        STAT_INC(commands_rejected);
        return E_PAR;
    }
    id = (UB)(data[0] & WIFI_CMD_ID_MASK);
    if (id == WIFI_CMD_NONE || id >= WIFI_CMD_COUNT) {
        STAT_INC(commands_rejected);
        return E_PAR;
    }
    if (len == 3) cmd.arg = (H)((UH)data[1] | ((UH)data[2] << 8));
    if (id == WIFI_CMD_DRIVE && !drive_arg_ok(cmd.arg)) {
        STAT_INC(commands_rejected);
        return E_PAR;
    }
    if (id == WIFI_CMD_ESTOP) estop_raised = fault_flag_set(WIFI_EVT_ESTOP_REQ);
    cmd.id = id;
    cmd.seq = (UB)((data[0] >> WIFI_CMD_SEQ_SHIFT) & WIFI_CMD_SEQ_MASK);
    STAT_INC(commands_received);
    if (cmd.id == WIFI_CMD_PING) {
        *ping = TRUE;
        return E_OK;
    }
    if (tk_snd_mbf(mbf_wifi_rx, &cmd, sizeof(cmd), TMO_POL) != E_OK) {
        STAT_INC(commands_dropped);
        return estop_raised ? E_OK : E_QOVR;
    }
    return E_OK;
}

void mqtt_utk_app_rx(const char *topic, const UB *data, int len)
{
    UB frame[WIFI_FRAME_BYTES];
    BOOL ping;
    INT n;
    if (topic == NULL || data == NULL || !str_eq(topic, WIFI_CMD_TOPIC)) return;
    if (accept_command(data, len, &ping) == E_OK && ping) {
        n = wifi_build_frame(frame, (INT)sizeof(frame), TMO_POL);
        if (n > 0) (void)tk_snd_mbf(mbf_wifi_tx, frame, n, TMO_POL);
    }
}

#if TM_REST_SERVER
static int uint_append(char *dst, int len, int max, UW v)
{
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    } while (v != 0U && n < (int)sizeof(tmp));
    while (n > 0 && len < max - 1) dst[len++] = tmp[--n];
    dst[len] = '\0';
    return len;
}
int rest_utk_app_cmd(const UB *data, int len, UB *reply, int reply_max)
{
    BOOL ping;
    ER er;
    INT n;
    er = accept_command(data, len, &ping);
    if (er == E_PAR) return REST_UTK_BAD;
    if (er != E_OK) return REST_UTK_BUSY;
    if (!ping) return 0;
    n = wifi_build_frame(reply, reply_max, TMO_POL);
    return (n > 0) ? (int)n : REST_UTK_BUSY;
}
int rest_utk_app_frame(UB *buf, int buf_max)
{
    INT n = wifi_build_frame(buf, buf_max, TMO_POL);
    if (n > 0) STAT_INC(sent);
    return (n > 0) ? (int)n : 0;
}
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
#endif

#if TM_REST_CLIENT
int rest_utk_app_cmd_take(UB *buf, int buf_max)
{
    UB msg[3];
    INT sz;
    INT i;
    if (mbf_cmd_out <= 0 || buf_max < (int)sizeof(msg)) return 0;
    sz = tk_rcv_mbf(mbf_cmd_out, msg, TMO_POL);
    if (sz != 1 && sz != 3) return 0;
    for (i = 0; i < sz; i++) buf[i] = msg[i];
    return (int)sz;
}
void rest_utk_app_cmd_done(const UB *cmd, int len, int http_status)
{
    (void)cmd;
    (void)len;
    if (http_status >= 200 && http_status < 300) STAT_INC(sent);
    else STAT_INC(send_failed);
}
static UW get_bits(const UB *buf, UH *pos, UB nbits)
{
    UW v = 0;
    UB i;
    for (i = 0; i < nbits; i++) {
        if ((buf[*pos >> 3] >> (*pos & 7U)) & 1U) v |= (UW)1U << i;
        (*pos)++;
    }
    return v;
}
void rest_utk_app_telemetry(const UB *frame, int len)
{
    UW seq, link, present, state, distance, hump, obstacle, barcode, fault;
    UH pos = 0;
    if (frame == NULL || len != WIFI_FRAME_BYTES) {
        tm_printf((UB *)"rest: telemetry has %d bytes, expected %d\n", len, WIFI_FRAME_BYTES);
        return;
    }
    seq = get_bits(frame, &pos, WIFI_BITS_SEQ);
    link = get_bits(frame, &pos, WIFI_BITS_LINK);
    present = get_bits(frame, &pos, WIFI_TOPIC_COUNT);
    state = get_bits(frame, &pos, WIFI_BITS_STATE);
    distance = get_bits(frame, &pos, WIFI_BITS_DISTANCE_MM);
    hump = get_bits(frame, &pos, WIFI_BITS_HUMP_PEAK_MM);
    obstacle = get_bits(frame, &pos, WIFI_BITS_OBSTACLE_CM_X10);
    barcode = get_bits(frame, &pos, WIFI_BITS_BARCODE);
    fault = get_bits(frame, &pos, WIFI_BITS_FAULT);
    tm_printf((UB *)"rest: TX GET /telemetry -> car replied 200:"
              " seq=%u link=%s present=0x%02x state=%u"
              " dist=%umm hump=%umm obst=%u.%ucm barcode=%u fault=0x%04x\n",
              (unsigned)seq, (link <= WIFI_LINK_RADIO_FAULT) ? state_name[link] : "?",
              (unsigned)present, (unsigned)state, (unsigned)distance,
              (unsigned)hump, (unsigned)(obstacle / 10U), (unsigned)(obstacle % 10U),
              (unsigned)barcode, (unsigned)fault);
}
#endif

#define WIFI_TASK_PERIOD_MS 100
#define WIFI_REPORT_MS 10000

/* Real distance comes from the motion owner. Never overwrite it. */
#define WIFI_DEMO_TELEMETRY 0

#if TM_REST_CLIENT && !APP_TEST
#ifndef WIFI_DEMO_CMD_MS
#define WIFI_DEMO_CMD_MS 5000
#endif
#else
#undef WIFI_DEMO_CMD_MS
#define WIFI_DEMO_CMD_MS 0
#endif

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
    if (st.init_complete && !st.ready) return WIFI_LINK_RADIO_FAULT;
    if (!st.ready) return WIFI_LINK_INIT;
    if (st.link_status != CYW43_LINK_UP_VALUE) return WIFI_LINK_JOINING;
    if (st.ip_addr == 0) return WIFI_LINK_WAIT_IP;
    if (mqtt_utk_is_connected != NULL && mqtt_utk_is_connected())
        return WIFI_LINK_CONNECTED;
    if (rest_utk_is_connected != NULL && rest_utk_is_connected())
        return WIFI_LINK_CONNECTED;
    return WIFI_LINK_CONNECTING;
#else
    return WIFI_LINK_INIT;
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
    ER er;
#endif
    (void)stacd;
    (void)exinf;
    for (;;) {
        now = read_link_state();
        if (now != link_state) {
            if (link_state == WIFI_LINK_CONNECTED) STAT_INC(reconnects);
            tm_printf((UB *)"wifi: state %s -> %s\n", state_name[link_state], state_name[now]);
            link_state = now;
        }
        fault_flag_sync_link(link_state);
        frame_elapsed += WIFI_TASK_PERIOD_MS;
        if (frame_elapsed >= WIFI_FRAME_PERIOD_MS) {
            frame_elapsed = 0;
#if WIFI_DEMO_TELEMETRY
            (void)wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM, demo_value);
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
            if (er != E_OK) tm_printf((UB *)"wifi: demo PING not queued, er=%d\n", (int)er);
        }
#endif
        report_elapsed += WIFI_TASK_PERIOD_MS;
        if (report_elapsed >= WIFI_REPORT_MS) {
            report_elapsed = 0;
            wifi_get_stats(&s);
            tm_printf((UB *)"wifi: %s published=%u range_err=%u sent=%u"
                      " dropped=%u failed=%u cmds=%u rejected=%u"
                      " cmd_dropped=%u reconnects=%u flag_err=%u\n",
                      state_name[s.state], (unsigned)s.published, (unsigned)s.range_errors,
                      (unsigned)s.sent, (unsigned)s.dropped, (unsigned)s.send_failed,
                      (unsigned)s.commands_received, (unsigned)s.commands_rejected,
                      (unsigned)s.commands_dropped, (unsigned)s.reconnects, (unsigned)s.flag_errors);
        }
        tk_dly_tsk(WIFI_TASK_PERIOD_MS);
    }
}

EXPORT ER subsystem1_init(void)
{
    T_CMBF cmbf = {0};
    T_CMTX cmtx = {0};
    cmbf.mbfatr = TA_TFIFO;
    cmbf.bufsz = WIFI_FRAME_DEPTH * MBF_COST(WIFI_FRAME_BYTES);
    cmbf.maxmsz = WIFI_FRAME_BYTES;
    mbf_wifi_tx = tk_cre_mbf(&cmbf);
    if (mbf_wifi_tx < E_OK) return mbf_wifi_tx;
    cmbf.bufsz = WIFI_RX_DEPTH * MBF_COST(sizeof(WIFI_COMMAND));
    cmbf.maxmsz = sizeof(WIFI_COMMAND);
    mbf_wifi_rx = tk_cre_mbf(&cmbf);
    if (mbf_wifi_rx < E_OK) return mbf_wifi_rx;
#if TM_REST_CLIENT
    cmbf.bufsz = WIFI_TX_CMD_DEPTH * MBF_COST(3);
    cmbf.maxmsz = 3;
    mbf_cmd_out = tk_cre_mbf(&cmbf);
    if (mbf_cmd_out < E_OK) return mbf_cmd_out;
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