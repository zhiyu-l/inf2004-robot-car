/*
 *	rest_utk.c
 *	REST (HTTP/1.1) server or client for micro T-Kernel (RP2040, NO_SYS=1)
 *
 *	See rest_utk.h for the endpoints.  Built only with REST=server or
 *	REST=client (build_make/pico_rp2040.mk), never both in one image.
 *
 *	Threading: like mqtt_utk.c, every function here runs on cyw43_utk_task,
 *	the single owner of the radio and lwIP (docs/RELEASE.md safety rule 6).
 *	lwIP calls the tcp_* callbacks from cyw43_poll() / sys_check_timeouts()
 *	on that task, and rest_utk_start() is called from its poll loop.  No
 *	other task or core ever touches a pcb, so nothing here needs a lock.
 *
 *	Raw TCP pattern taken from Andrew's standalone tests on wifi-http-test
 *	(standalone_tests/wifi_test.c = server, robot_receiver.c = client),
 *	moved onto the kernel's service task and hardened:
 *	  - requests/responses may arrive split over several pbufs: they are
 *	    collected until the headers and Content-Length bytes are all in
 *	  - every pcb has an error callback, a timeout, and is detached before
 *	    tcp_abort() (which would otherwise call back into freed state)
 *	  - received data is always tcp_recved() before tcp_close(), or lwIP
 *	    answers the close with RST and the reply is lost
 *	  - bodies are the compact binary payloads of subsystem 1, not text
 *
 *	Like mqtt_utk.c, this file includes no tk/tkernel.h and no pico-sdk
 *	header: tm/tmonitor.h is the only kernel header, and it is
 *	namespace-safe next to lwIP (LWIP_NO_CTYPE_H in lwipopts.h).
 */

#include "lwip/tcp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/timeouts.h"
#include "lwip/sys.h"
#include "wifi_secrets.h"
#include "rest_utk.h"
#include <tm/tmonitor.h>

#if !TM_REST_SERVER && !TM_REST_CLIENT
#error "rest_utk.c needs -DTM_REST_SERVER=1 or -DTM_REST_CLIENT=1 (make REST=server|client)"
#endif

/* 1: print one line per request (default while testing).  0: errors only.
 * Override in config/wifi_secrets.h. */
#ifndef REST_VERBOSE
#define REST_VERBOSE 1
#endif

/* ------------------------------------------------------------------ *
 *  Small string helpers (this port has no snprintf)
 * ------------------------------------------------------------------ */

static int str_append(char *dst, int len, int max, const char *src)
{
	while (*src != '\0' && len < max - 1) {
		dst[len++] = *src++;
	}
	dst[len] = '\0';
	return len;
}

static int uint_append(char *dst, int len, int max, unsigned int v)
{
	char tmp[11];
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

static char lower(char c)
{
	return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

/* Index just past the blank line ending the headers, or -1 if not yet in. */
static int header_end(const char *buf, int len)
{
	int i;

	for (i = 0; i + 3 < len; i++) {
		if (buf[i] == '\r' && buf[i + 1] == '\n' &&
		    buf[i + 2] == '\r' && buf[i + 3] == '\n') {
			return i + 4;
		}
	}
	return -1;
}

/* Value of header 'name' (lower case, no colon) as a number, or -1 if the
 * header is absent.  Only looks inside buf[0 .. hdr_end). */
static int header_uint(const char *buf, int hdr_end, const char *name)
{
	int i, j, v;

	for (i = 0; i < hdr_end; i++) {
		if (i != 0 && buf[i - 1] != '\n') {
			continue;		/* only at the start of a line */
		}
		for (j = 0; name[j] != '\0' && i + j < hdr_end; j++) {
			if (lower(buf[i + j]) != name[j]) {
				break;
			}
		}
		if (name[j] != '\0' || i + j >= hdr_end || buf[i + j] != ':') {
			continue;
		}
		j++;
		while (i + j < hdr_end && buf[i + j] == ' ') {
			j++;
		}
		if (i + j >= hdr_end || buf[i + j] < '0' || buf[i + j] > '9') {
			return -1;
		}
		v = 0;
		while (i + j < hdr_end && buf[i + j] >= '0' && buf[i + j] <= '9' &&
		       v < 100000) {
			v = v * 10 + (buf[i + j] - '0');
			j++;
		}
		return v;
	}
	return -1;
}

/* Remove every callback, so a later tcp_abort() cannot call back into
 * state this file has already reset. */
static void pcb_detach(struct tcp_pcb *pcb)
{
	tcp_arg(pcb, NULL);
	tcp_recv(pcb, NULL);
	tcp_sent(pcb, NULL);
	tcp_err(pcb, NULL);
	tcp_poll(pcb, NULL, 0);
}

/* Graceful close, falling back to abort.  Returns ERR_ABRT if the pcb was
 * aborted: a tcp callback must then return ERR_ABRT itself. */
static err_t pcb_close(struct tcp_pcb *pcb)
{
	pcb_detach(pcb);
	if (tcp_close(pcb) != ERR_OK) {
		tcp_abort(pcb);
		return ERR_ABRT;
	}
	return ERR_OK;
}

/* ================================================================== *
 *  SERVER  (car)
 * ================================================================== */
#if TM_REST_SERVER

/* Hooks provided by app_program/subsystem1/subsystem1.c.  Weak, so an image
 * without that subsystem still links; each is checked for NULL. */
extern int rest_utk_app_cmd(const UB *data, int len,
			    UB *reply, int reply_max) __attribute__((weak));
extern int rest_utk_app_frame(UB *buf, int buf_max) __attribute__((weak));
extern int rest_utk_app_status(char *buf, int buf_max) __attribute__((weak));

#define SRV_CONN_MAX       3	/* requests served at the same time      */
#define SRV_REQ_MAX      384	/* headers + body of one request         */
#define SRV_BODY_MAX      16	/* largest body accepted (cmd is 1 or 3) */
#define SRV_REPLY_MAX     96	/* largest reply body (status line)      */
#define SRV_POLL_INTERVAL  2	/* tcp_poll period, x 500 ms             */
#define SRV_POLL_LIMIT     3	/* ~3 s without a full request -> close  */
#define SRV_RETRY_MS    3000	/* listen setup retry                    */

typedef struct {
	struct tcp_pcb *pcb;	/* NULL = slot free */
	u16_t		len;
	u8_t		polls;
	char		buf[SRV_REQ_MAX + 1];
} srv_conn_t;

static srv_conn_t	srv_conns[SRV_CONN_MAX];
static struct tcp_pcb	*srv_listener;
static u32_t		srv_next_try;

static void srv_free(srv_conn_t *c)
{
	c->pcb = NULL;
	c->len = 0;
	c->polls = 0;
}

static err_t srv_close(srv_conn_t *c)
{
	struct tcp_pcb *pcb = c->pcb;

	srv_free(c);
	return (pcb != NULL) ? pcb_close(pcb) : ERR_OK;
}

static const char *reason_of(int code)
{
	switch (code) {
	case 200: return "OK";
	case 204: return "No Content";
	case 400: return "Bad Request";
	case 404: return "Not Found";
	case 405: return "Method Not Allowed";
	case 408: return "Request Timeout";
	case 413: return "Payload Too Large";
	case 503: return "Service Unavailable";
	default:  return "Error";
	}
}

/* Queue the whole reply, then close (FIN goes out after the data). */
static err_t srv_reply(srv_conn_t *c, int code, const char *ctype,
		       const void *body, int blen)
{
	char	hdr[160];
	int	n = 0;
	err_t	err;

	n = str_append(hdr, n, sizeof(hdr), "HTTP/1.1 ");
	n = uint_append(hdr, n, sizeof(hdr), (unsigned int)code);
	n = str_append(hdr, n, sizeof(hdr), " ");
	n = str_append(hdr, n, sizeof(hdr), reason_of(code));
	n = str_append(hdr, n, sizeof(hdr), "\r\n");
	if (code != 204) {		/* 204 must not carry a length */
		if (blen > 0) {
			n = str_append(hdr, n, sizeof(hdr), "Content-Type: ");
			n = str_append(hdr, n, sizeof(hdr), ctype);
			n = str_append(hdr, n, sizeof(hdr), "\r\n");
		}
		n = str_append(hdr, n, sizeof(hdr), "Content-Length: ");
		n = uint_append(hdr, n, sizeof(hdr), (unsigned int)blen);
		n = str_append(hdr, n, sizeof(hdr), "\r\n");
	}
	n = str_append(hdr, n, sizeof(hdr), "Connection: close\r\n\r\n");

	err = tcp_write(c->pcb, hdr, (u16_t)n,
			TCP_WRITE_FLAG_COPY | ((blen > 0) ? TCP_WRITE_FLAG_MORE : 0));
	if (err == ERR_OK && blen > 0) {
		err = tcp_write(c->pcb, body, (u16_t)blen, TCP_WRITE_FLAG_COPY);
	}
	if (err == ERR_OK) {
		(void)tcp_output(c->pcb);
	} else {
		tm_printf((UB*)"rest: reply %d not sent, err=%d\n", code, (int)err);
	}
	return srv_close(c);
}

static int str_is(const char *a, int alen, const char *b)
{
	int i;

	for (i = 0; i < alen; i++) {
		if (b[i] == '\0' || a[i] != b[i]) {
			return 0;
		}
	}
	return (b[alen] == '\0') ? 1 : 0;
}

/* A full request is in c->buf: route it and reply. */
static err_t srv_route(srv_conn_t *c, int hdr_end, int clen)
{
	const char	*m = c->buf;
	const char	*path;
	int		mlen = 0, plen = 0;
	UB		reply[SRV_REPLY_MAX];
	int		code, rlen = 0;
	const char	*ctype = "application/octet-stream";

	while (mlen < hdr_end && m[mlen] != ' ') {
		mlen++;
	}
	path = m + mlen + 1;
	while (mlen + 1 + plen < hdr_end && path[plen] != ' ' &&
	       path[plen] != '?' && path[plen] != '\r') {
		plen++;
	}

	if (str_is(path, plen, "/cmd")) {
		if (!str_is(m, mlen, "POST")) {
			code = 405;
		} else if (rest_utk_app_cmd == NULL) {
			code = 503;
		} else {
			rlen = rest_utk_app_cmd((const UB *)&c->buf[hdr_end], clen,
						reply, (int)sizeof(reply));
			code = (rlen == REST_UTK_BAD)  ? 400 :
			       (rlen == REST_UTK_BUSY) ? 503 :
			       (rlen > 0)              ? 200 : 204;
			if (rlen < 0) {
				rlen = 0;
			}
		}
	} else if (str_is(path, plen, "/telemetry")) {
		if (!str_is(m, mlen, "GET")) {
			code = 405;
		} else {
			rlen = (rest_utk_app_frame != NULL) ?
			       rest_utk_app_frame(reply, (int)sizeof(reply)) : 0;
			code = (rlen > 0) ? 200 : 503;
			if (rlen < 0) {
				rlen = 0;
			}
		}
	} else if (str_is(path, plen, "/")) {
		if (!str_is(m, mlen, "GET")) {
			code = 405;
		} else {
			ctype = "text/plain";
			rlen = (rest_utk_app_status != NULL) ?
			       rest_utk_app_status((char *)reply, (int)sizeof(reply)) : 0;
			if (rlen <= 0) {
				rlen = str_append((char *)reply, 0, (int)sizeof(reply),
						  "rest server up\n");
			}
			code = 200;
		}
	} else {
		code = 404;
	}

#if REST_VERBOSE
	{
		char line[48];
		int  n = 0, i;

		for (i = 0; i < mlen && n < 10; i++) {
			line[n++] = m[i];
		}
		line[n++] = ' ';
		for (i = 0; i < plen && n < (int)sizeof(line) - 1; i++) {
			line[n++] = path[i];
		}
		line[n] = '\0';
		tm_printf((UB*)"rest: %s (%d B) -> %d\n", line, clen, code);
	}
#endif
	return srv_reply(c, code, ctype, reply, rlen);
}

/* Reply as soon as the request is complete; otherwise wait for more. */
static err_t srv_try(srv_conn_t *c, int overflow)
{
	int hdr_end, clen;

	hdr_end = header_end(c->buf, c->len);
	if (hdr_end < 0) {
		if (overflow || c->len >= SRV_REQ_MAX) {
			return srv_reply(c, 413, "", NULL, 0);
		}
		return ERR_OK;			/* headers not all in yet */
	}

	clen = header_uint(c->buf, hdr_end, "content-length");
	if (clen < 0) {
		clen = 0;			/* no body (e.g. a GET) */
	}
	if (clen > SRV_BODY_MAX || hdr_end + clen > SRV_REQ_MAX) {
		return srv_reply(c, 413, "", NULL, 0);
	}
	if (c->len < hdr_end + clen) {
		return ERR_OK;			/* body not all in yet */
	}
	return srv_route(c, hdr_end, clen);
}

static err_t srv_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
	srv_conn_t	*c = (srv_conn_t *)arg;
	u16_t		room, take;
	int		overflow;

	if (p == NULL) {			/* client closed its side */
		if (c != NULL) {
			return srv_close(c);
		}
		return pcb_close(pcb);
	}
	if (err != ERR_OK) {
		pbuf_free(p);
		return err;
	}

	tcp_recved(pcb, p->tot_len);		/* always, or close turns into RST */
	if (c == NULL || c->pcb != pcb) {
		pbuf_free(p);
		return ERR_OK;
	}

	room = (u16_t)(SRV_REQ_MAX - c->len);
	take = (p->tot_len < room) ? p->tot_len : room;
	overflow = (p->tot_len > room);
	c->len = (u16_t)(c->len + pbuf_copy_partial(p, &c->buf[c->len], take, 0));
	c->buf[c->len] = '\0';
	pbuf_free(p);
	c->polls = 0;

	return srv_try(c, overflow);
}

/* lwIP has already freed the pcb when this runs. */
static void srv_err(void *arg, err_t err)
{
	srv_conn_t *c = (srv_conn_t *)arg;

	if (c != NULL) {
		srv_free(c);
	}
	tm_printf((UB*)"rest: connection error %d\n", (int)err);
}

/* Drops a client that connects but never finishes its request. */
static err_t srv_poll(void *arg, struct tcp_pcb *pcb)
{
	srv_conn_t *c = (srv_conn_t *)arg;

	if (c == NULL) {
		return pcb_close(pcb);
	}
	if (++c->polls >= SRV_POLL_LIMIT) {
		return srv_reply(c, 408, "", NULL, 0);
	}
	return ERR_OK;
}

static err_t srv_accept(void *arg, struct tcp_pcb *pcb, err_t err)
{
	int i;

	(void)arg;
	if (err != ERR_OK || pcb == NULL) {
		return ERR_VAL;
	}

	for (i = 0; i < SRV_CONN_MAX; i++) {
		if (srv_conns[i].pcb == NULL) {
			break;
		}
	}
	if (i == SRV_CONN_MAX) {
		tm_printf((UB*)"rest: busy, refused a connection\n");
		tcp_abort(pcb);
		return ERR_ABRT;
	}

	srv_free(&srv_conns[i]);
	srv_conns[i].pcb = pcb;
	tcp_arg(pcb, &srv_conns[i]);
	tcp_recv(pcb, srv_recv);
	tcp_err(pcb, srv_err);
	tcp_poll(pcb, srv_poll, SRV_POLL_INTERVAL);
	return ERR_OK;
}

void rest_utk_start(void)
{
	struct tcp_pcb	*pcb;
	err_t		err;

	if (srv_listener != NULL) {
		return;
	}
	/* Called on every 2 ms poll: after a failure, wait before retrying
	 * so the console is not flooded. */
	if (srv_next_try != 0 && (s32_t)(sys_now() - srv_next_try) < 0) {
		return;
	}
	srv_next_try = sys_now() + SRV_RETRY_MS;
	if (srv_next_try == 0) {
		srv_next_try = 1;
	}

	pcb = tcp_new();
	if (pcb == NULL) {
		tm_printf((UB*)"rest: tcp_new() failed, retrying\n");
		return;
	}
	err = tcp_bind(pcb, IP_ADDR_ANY, REST_PORT);
	if (err != ERR_OK) {
		tm_printf((UB*)"rest: bind to port %d failed, err=%d\n",
			  REST_PORT, (int)err);
		(void)tcp_close(pcb);
		return;
	}
	srv_listener = tcp_listen_with_backlog(pcb, SRV_CONN_MAX);
	if (srv_listener == NULL) {
		tm_printf((UB*)"rest: tcp_listen() failed, retrying\n");
		(void)tcp_close(pcb);
		return;
	}
	tcp_accept(srv_listener, srv_accept);

	tm_printf((UB*)"rest: server listening on http://%s:%d\n",
		  (netif_default != NULL) ?
		  ip4addr_ntoa(netif_ip4_addr(netif_default)) : "?",
		  REST_PORT);
}

int rest_utk_is_connected(void)
{
	return (srv_listener != NULL) ? 1 : 0;
}

#endif /* TM_REST_SERVER */

/* ================================================================== *
 *  CLIENT  (controller)
 * ================================================================== */
#if TM_REST_CLIENT

#ifndef REST_SERVER_IP
#error "REST=client needs REST_SERVER_IP in config/wifi_secrets.h (the IP the server Pico prints)"
#endif

/* How often to GET /telemetry.  Override in config/wifi_secrets.h. */
#ifndef REST_TELEMETRY_MS
#define REST_TELEMETRY_MS 1000
#endif

/* Hooks provided by app_program/subsystem1/subsystem1.c (weak). */
extern int  rest_utk_app_cmd_take(UB *buf, int buf_max) __attribute__((weak));
extern void rest_utk_app_cmd_done(const UB *cmd, int len,
				  int http_status) __attribute__((weak));
extern void rest_utk_app_telemetry(const UB *frame, int len) __attribute__((weak));

#define CLI_TICK_MS        100
#define CLI_TIMEOUT_TICKS   30	/* 3 s for a whole request       */
#define CLI_CMD_TRIES        3	/* then the command is dropped   */
#define CLI_DOWN_AFTER       2	/* failed requests -> "unreachable" */
#define CLI_CMD_MAX          8
#define CLI_RESP_MAX       256

enum { REQ_CMD, REQ_TEL };

static struct {
	struct tcp_pcb	*pcb;		/* non-NULL while a request is open */
	ip_addr_t	server;
	u8_t		started;
	u8_t		busy;
	u8_t		kind;		/* REQ_CMD / REQ_TEL                 */
	u8_t		tries;		/* failed attempts of the held cmd   */
	u8_t		fails;		/* consecutive failed requests       */
	u8_t		connected;
	u16_t		ticks;		/* age of the open request           */
	u16_t		tel_elapsed;
	u8_t		cmd[CLI_CMD_MAX];
	u8_t		cmd_len;	/* 0 = no command held               */
	u16_t		resp_len;
	char		resp[CLI_RESP_MAX + 1];
} cli;

static int link_ok(void)
{
	return (netif_default != NULL && netif_is_up(netif_default) &&
		netif_is_link_up(netif_default) &&
		!ip4_addr_isany_val(*netif_ip4_addr(netif_default))) ? 1 : 0;
}

/* End of one request.  status = HTTP status, or -1 if it failed.  The pcb
 * has already been closed or freed. */
static void cli_finish(int status, const UB *body, int blen)
{
	cli.pcb = NULL;
	cli.busy = 0;

	if (status > 0) {
		cli.fails = 0;
		if (!cli.connected) {
			cli.connected = 1;
			tm_printf((UB*)"rest: server " REST_SERVER_IP " reachable\n");
		}
	} else if (cli.fails < 255) {
		cli.fails++;
		if (cli.connected && cli.fails >= CLI_DOWN_AFTER) {
			cli.connected = 0;
			tm_printf((UB*)"rest: server " REST_SERVER_IP " unreachable\n");
		}
	}

	if (cli.kind == REQ_CMD) {
		if (status > 0 || ++cli.tries >= CLI_CMD_TRIES) {
#if REST_VERBOSE
			tm_printf((UB*)"rest: POST /cmd id=%d seq=%d -> %d%s\n",
				  (int)(cli.cmd[0] & 0x07U), (int)(cli.cmd[0] >> 3),
				  status, (status > 0) ? "" : " (dropped)");
#endif
			if (rest_utk_app_cmd_done != NULL) {
				rest_utk_app_cmd_done(cli.cmd, cli.cmd_len, status);
			}
			cli.cmd_len = 0;
			cli.tries = 0;
		}
		/* else: keep it, the next tick retries */
	} else if (status == 200 && blen > 0) {
		if (rest_utk_app_telemetry != NULL) {
			rest_utk_app_telemetry(body, blen);
		}
	} else if (status > 0) {
		tm_printf((UB*)"rest: GET /telemetry -> %d\n", status);
	}
}

static void cli_abort(void)
{
	struct tcp_pcb *pcb = cli.pcb;

	cli.pcb = NULL;
	if (pcb != NULL) {
		pcb_detach(pcb);
		tcp_abort(pcb);
	}
}

/* Parse what arrived and finish.  Call after the pcb is closed. */
static void cli_complete(void)
{
	int status = -1, hdr_end, clen, blen = 0;
	const UB *body = NULL;

	cli.resp[cli.resp_len] = '\0';
	hdr_end = header_end(cli.resp, cli.resp_len);
	/* "HTTP/1.1 200 ..." */
	if (hdr_end > 12 && cli.resp[0] == 'H' && cli.resp[8] == ' ' &&
	    cli.resp[9] >= '1' && cli.resp[9] <= '5') {
		status = (cli.resp[9] - '0') * 100 + (cli.resp[10] - '0') * 10 +
			 (cli.resp[11] - '0');
		clen = header_uint(cli.resp, hdr_end, "content-length");
		blen = cli.resp_len - hdr_end;
		if (clen >= 0 && clen < blen) {
			blen = clen;
		}
		if (clen > blen) {
			blen = 0;		/* body cut short: don't use it */
		}
		body = (const UB *)&cli.resp[hdr_end];
	} else {
		tm_printf((UB*)"rest: bad reply (%d B)\n", (int)cli.resp_len);
	}
	cli_finish(status, body, blen);
}

/* 1 once headers and (if given) Content-Length bytes are all in. */
static int cli_resp_complete(void)
{
	int hdr_end = header_end(cli.resp, cli.resp_len);
	int clen;

	if (hdr_end < 0) {
		return 0;
	}
	if (cli.resp[9] == '2' && cli.resp[10] == '0' && cli.resp[11] == '4') {
		return 1;			/* 204: never has a body */
	}
	clen = header_uint(cli.resp, hdr_end, "content-length");
	return (clen >= 0 && cli.resp_len >= hdr_end + clen) ? 1 : 0;
}

static err_t cli_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
	u16_t room, take;
	err_t r;

	(void)arg;
	if (pcb != cli.pcb) {			/* stale: not ours any more */
		if (p != NULL) {
			tcp_recved(pcb, p->tot_len);
			pbuf_free(p);
		}
		return ERR_OK;
	}
	if (p == NULL) {			/* server closed: reply is complete */
		cli.pcb = NULL;
		r = pcb_close(pcb);
		cli_complete();
		return r;
	}
	if (err != ERR_OK) {
		pbuf_free(p);
		return err;
	}

	tcp_recved(pcb, p->tot_len);
	room = (u16_t)(CLI_RESP_MAX - cli.resp_len);
	take = (p->tot_len < room) ? p->tot_len : room;
	cli.resp_len = (u16_t)(cli.resp_len +
			       pbuf_copy_partial(p, &cli.resp[cli.resp_len], take, 0));
	pbuf_free(p);

	if (cli_resp_complete() || cli.resp_len >= CLI_RESP_MAX) {
		cli.pcb = NULL;
		r = pcb_close(pcb);
		cli_complete();
		return r;
	}
	return ERR_OK;
}

/* lwIP has already freed the pcb when this runs. */
static void cli_err(void *arg, err_t err)
{
	(void)arg;
	if (cli.fails == 0 || REST_VERBOSE) {
		tm_printf((UB*)"rest: request to " REST_SERVER_IP " failed, err=%d\n",
			  (int)err);
	}
	cli.pcb = NULL;
	cli_finish(-1, NULL, 0);
}

static err_t cli_connected(void *arg, struct tcp_pcb *pcb, err_t err)
{
	char	req[200];
	int	n = 0;
	err_t	e;

	(void)arg;
	if (err != ERR_OK || pcb != cli.pcb) {
		return err;		/* lwIP reports failures through cli_err */
	}

	if (cli.kind == REQ_CMD) {
		n = str_append(req, n, sizeof(req), "POST /cmd HTTP/1.1\r\n"
			       "Host: " REST_SERVER_IP "\r\n"
			       "Content-Type: application/octet-stream\r\n"
			       "Content-Length: ");
		n = uint_append(req, n, sizeof(req), cli.cmd_len);
		n = str_append(req, n, sizeof(req), "\r\nConnection: close\r\n\r\n");
	} else {
		n = str_append(req, n, sizeof(req), "GET /telemetry HTTP/1.1\r\n"
			       "Host: " REST_SERVER_IP "\r\n"
			       "Connection: close\r\n\r\n");
	}

	e = tcp_write(pcb, req, (u16_t)n,
		      TCP_WRITE_FLAG_COPY |
		      ((cli.kind == REQ_CMD) ? TCP_WRITE_FLAG_MORE : 0));
	if (e == ERR_OK && cli.kind == REQ_CMD) {
		e = tcp_write(pcb, cli.cmd, cli.cmd_len, TCP_WRITE_FLAG_COPY);
	}
	if (e == ERR_OK) {
		e = tcp_output(pcb);
	}
	if (e != ERR_OK) {
		tm_printf((UB*)"rest: send failed, err=%d\n", (int)e);
		cli_abort();
		cli_finish(-1, NULL, 0);
		return ERR_ABRT;
	}
	return ERR_OK;
}

static void cli_start_request(u8_t kind)
{
	struct tcp_pcb	*pcb;
	err_t		err;

	cli.kind = kind;
	cli.busy = 1;
	cli.ticks = 0;
	cli.resp_len = 0;

	pcb = tcp_new();
	if (pcb == NULL) {
		tm_printf((UB*)"rest: tcp_new() failed\n");
		cli_finish(-1, NULL, 0);
		return;
	}
	cli.pcb = pcb;
	tcp_arg(pcb, NULL);
	tcp_err(pcb, cli_err);
	tcp_recv(pcb, cli_recv);

	err = tcp_connect(pcb, &cli.server, REST_PORT, cli_connected);
	if (err != ERR_OK) {
		tm_printf((UB*)"rest: tcp_connect() failed, err=%d\n", (int)err);
		cli_abort();
		cli_finish(-1, NULL, 0);
	}
}

static void cli_tick(void *arg)
{
	(void)arg;

	if (cli.busy) {
		if (++cli.ticks >= CLI_TIMEOUT_TICKS) {
			if (cli.fails == 0 || REST_VERBOSE) {
				tm_printf((UB*)"rest: request to " REST_SERVER_IP
					  " timed out\n");
			}
			cli_abort();
			cli_finish(-1, NULL, 0);
		}
	}

	if (cli.tel_elapsed < REST_TELEMETRY_MS) {
		cli.tel_elapsed = (u16_t)(cli.tel_elapsed + CLI_TICK_MS);
	}

	if (!cli.busy && link_ok()) {
		/* Commands first: a STOP must not wait behind telemetry. */
		if (cli.cmd_len == 0 && rest_utk_app_cmd_take != NULL) {
			int n = rest_utk_app_cmd_take(cli.cmd, (int)sizeof(cli.cmd));
			cli.cmd_len = (n > 0) ? (u8_t)n : 0;
		}
		if (cli.cmd_len > 0) {
			cli_start_request(REQ_CMD);
		} else if (cli.tel_elapsed >= REST_TELEMETRY_MS) {
			cli.tel_elapsed = 0;
			cli_start_request(REQ_TEL);
		}
	}

	sys_timeout(CLI_TICK_MS, cli_tick, NULL);
}

void rest_utk_start(void)
{
	if (cli.started) {
		return;
	}
	cli.started = 1;

	if (!ip4addr_aton(REST_SERVER_IP, ip_2_ip4(&cli.server))) {
		tm_printf((UB*)"rest: bad REST_SERVER_IP \"" REST_SERVER_IP "\"\n");
		return;			/* stays stopped until reflashed */
	}
	IP_SET_TYPE(&cli.server, IPADDR_TYPE_V4);

	tm_printf((UB*)"rest: client -> http://" REST_SERVER_IP ":%d\n", REST_PORT);
	sys_timeout(CLI_TICK_MS, cli_tick, NULL);
}

int rest_utk_is_connected(void)
{
	return cli.connected ? 1 : 0;
}

#endif /* TM_REST_CLIENT */
