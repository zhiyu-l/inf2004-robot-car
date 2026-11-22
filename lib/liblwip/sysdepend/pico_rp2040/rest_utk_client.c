/*
 *	rest_utk_client.c
 *	REST (HTTP/1.1) client for micro T-Kernel (RP2040, NO_SYS=1): the
 *	controller.
 *
 *	Built only with make NET=lwip REST=client.  Talks to the car on
 *	REST_PORT.  The car's address comes from its discovery beacon
 *	(REST_DISC in rest_utk.h): the first beacon sets it, and a beacon from
 *	a new address moves the client there.  REST_SERVER_IP in
 *	config/wifi_secrets.h is optional, a starting guess until the first
 *	beacon (and the only address if REST_DISC is 0).  Every 100 ms tick:
 *	  - a command queued by wifi_command_send() goes first, as POST /cmd
 *	    (3 tries, then dropped)
 *	  - otherwise, every REST_TELEMETRY_MS, GET /telemetry
 *	One request at a time, 1 s timeout each (CLI_TIMEOUT_TICKS).
 *
 *	Threading: every function here runs on cyw43_utk_task,
 *	the single owner of the radio and lwIP (docs/RELEASE.md safety rule 6).
 *	lwIP calls the tcp_* callbacks from cyw43_poll() / sys_check_timeouts()
 *	on that task, and rest_utk_start() is called from its poll loop.  No
 *	other task or core ever touches a pcb, so nothing here needs a lock.
 *
 *	Raw TCP pattern taken from Andrew's standalone tests on wifi-http-test
 *	(standalone_tests/robot_receiver.c), moved onto the kernel's service task and
 *	hardened:
 *	  - responses may arrive split over several pbufs: they are collected
 *	    until the headers and Content-Length bytes are all in
 *	  - every pcb has an error callback, a timeout, and is detached before
 *	    tcp_abort() (which would otherwise call back into freed state)
 *	  - received data is always tcp_recved() before tcp_close(), or lwIP
 *	    answers the close with RST and the reply is lost
 *	  - bodies are the compact binary payloads of subsystem 1, not text
 *
 *	Shared helpers (header parsing, safe close) are in rest_utk_internal.h.
 */

#include "rest_utk_internal.h"
#if REST_DISC
#include "lwip/udp.h"
#endif

#if !REST_DISC && !defined(REST_SERVER_IP)
#error "REST=client with REST_DISC 0 needs REST_SERVER_IP in config/wifi_secrets.h (the IP the server Pico prints)"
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
extern int  rest_utk_app_cmd_is_stream(const UB *cmd, int len) __attribute__((weak));

#define CLI_TICK_MS        100
/* 1 s for a whole request.  Was 3 s, which equals lwIP's TCP SYN
 * retransmit time: one lost SYN made the retransmitted SYN reach the car
 * just as the client gave up, so every lost packet cost a 3 s stall and
 * paused IMU DRIVE.  Normal replies take ~0.1-0.3 s; on timeout the next
 * tick opens a fresh connection (new SYN) instead of waiting. */
#define CLI_TIMEOUT_TICKS   10
#define CLI_CMD_TRIES        3	/* then the command is dropped (~3 s) */
#define CLI_DOWN_AFTER       4	/* failed requests (~4 s) -> "unreachable" */
#define CLI_CMD_MAX          8
#define CLI_RESP_MAX       256

enum { REQ_CMD, REQ_TEL };

/* WIFI_CMD_* ids (app_program/subsystem1/subsystem1.h), for the log. */
static const char *const cmd_name[8] = {
	"NONE", "STOP", "START", "PING", "ESTOP", "DRIVE", "SET_MODE", "id7"
};

static struct {
	struct tcp_pcb	*pcb;		/* non-NULL while a request is open */
	ip_addr_t	server;
	u8_t		started;
	u8_t		known;		/* 1 once server holds a car address */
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

/* The car's address as text, for log lines and the Host header.
 * ipaddr_ntoa() reuses one static buffer: fine, as only this task calls
 * it, but use the result before calling it again. */
#define CAR_IP() ipaddr_ntoa(&cli.server)

/* 1 if the held command is part of a continuous stream (DRIVE), which
 * may give way to a due telemetry poll.  Subsystem 1 owns the ids. */
static int cmd_is_stream(void)
{
	return (rest_utk_app_cmd_is_stream != NULL &&
		rest_utk_app_cmd_is_stream(cli.cmd, cli.cmd_len)) ? 1 : 0;
}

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
			tm_printf((UB*)"rest: server %s reachable\n", CAR_IP());
		}
	} else if (cli.fails < 255) {
		cli.fails++;
		if (cli.connected && cli.fails >= CLI_DOWN_AFTER) {
			cli.connected = 0;
			tm_printf((UB*)"rest: server %s unreachable\n", CAR_IP());
		}
	}

	if (cli.kind == REQ_CMD) {
		if (status > 0 || ++cli.tries >= CLI_CMD_TRIES) {
#if REST_VERBOSE
			/* TX = this board sent the request; the reply code is
			   what the car answered. */
			if (status > 0) {
				tm_printf((UB*)"rest: TX POST /cmd %s seq=%d -> car replied %d\n",
					  cmd_name[cli.cmd[0] & 0x07U],
					  (int)(cli.cmd[0] >> 3), status);
			} else {
				tm_printf((UB*)"rest: TX POST /cmd %s seq=%d -> no reply"
					  " after %d tries, dropped\n",
					  cmd_name[cli.cmd[0] & 0x07U],
					  (int)(cli.cmd[0] >> 3), CLI_CMD_TRIES);
			}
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
		tm_printf((UB*)"rest: TX GET /telemetry -> car replied %d\n", status);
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
		tm_printf((UB*)"rest: RX bad reply from car (%d B)\n", (int)cli.resp_len);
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
		tm_printf((UB*)"rest: TX request to %s failed, err=%d\n",
			  CAR_IP(), (int)err);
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
			       "Host: ");
		n = str_append(req, n, sizeof(req), CAR_IP());
		n = str_append(req, n, sizeof(req), "\r\n"
			       "Content-Type: application/octet-stream\r\n"
			       "Content-Length: ");
		n = uint_append(req, n, sizeof(req), cli.cmd_len);
		n = str_append(req, n, sizeof(req), "\r\nConnection: close\r\n\r\n");
	} else {
		n = str_append(req, n, sizeof(req), "GET /telemetry HTTP/1.1\r\n"
			       "Host: ");
		n = str_append(req, n, sizeof(req), CAR_IP());
		n = str_append(req, n, sizeof(req), "\r\n"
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
		tm_printf((UB*)"rest: TX send failed, err=%d\n", (int)e);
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

#if REST_DISC
static struct udp_pcb *disc_pcb;
static u8_t            disc_warned;

/* lwIP calls this from cyw43_poll() on cyw43_utk_task (same task as
 * everything else here, so no lock) for every packet to REST_DISC_PORT. */
static void cli_beacon(void *arg, struct udp_pcb *pcb, struct pbuf *p,
		       const ip_addr_t *addr, u16_t port)
{
	u8_t id = 0;

	(void)arg;
	(void)pcb;
	(void)port;
	if (p == NULL) {
		return;
	}
	/* Ours = exactly 1 byte, equal to REST_DISC_ID.  Anything else on
	 * this port is someone else's traffic: ignore it. */
	if (p->tot_len == 1U) {
		(void)pbuf_copy_partial(p, &id, 1, 0);
	}
	pbuf_free(p);
	if (id != (u8_t)REST_DISC_ID || addr == NULL || !IP_IS_V4(addr)) {
		return;
	}
	if (cli.known && ip_addr_cmp(addr, &cli.server)) {
		return;			/* same car, same address: nothing to do */
	}

	ip_addr_copy(cli.server, *addr);
	cli.known = 1;
	tm_printf((UB*)"rest: found car at %s (beacon)\n", CAR_IP());

	/* A request still open to the old address would only time out
	 * after 3 s.  Drop it without counting a failed try: a held command
	 * is kept and goes to the new address on the next tick. */
	if (cli.busy) {
		cli_abort();
		cli.busy = 0;
	}
	cli.connected = 0;	/* "reachable" is printed again for the new IP */
	cli.fails = 0;
}

/* Open the beacon listener.  Retried from cli_tick until it works. */
static void cli_disc_listen(void)
{
	struct udp_pcb *pcb = udp_new();

	if (pcb != NULL && udp_bind(pcb, IP_ADDR_ANY, REST_DISC_PORT) == ERR_OK) {
		udp_recv(pcb, cli_beacon, NULL);
		disc_pcb = pcb;
		tm_printf((UB*)"rest: listening for car beacon on UDP %d\n",
			  REST_DISC_PORT);
		return;
	}
	if (pcb != NULL) {
		udp_remove(pcb);
	}
	if (!disc_warned) {
		disc_warned = 1;
		tm_printf((UB*)"rest: beacon listener failed, retrying\n");
	}
}
#endif

static void cli_tick(void *arg)
{
	(void)arg;

#if REST_DISC
	if (disc_pcb == NULL) {
		cli_disc_listen();
	}
#endif

	if (cli.busy) {
		if (++cli.ticks >= CLI_TIMEOUT_TICKS) {
			if (cli.fails == 0 || REST_VERBOSE) {
				tm_printf((UB*)"rest: TX request to %s timed out,"
					  " no reply\n", CAR_IP());
			}
			cli_abort();
			cli_finish(-1, NULL, 0);
		}
	}

	if (cli.tel_elapsed < REST_TELEMETRY_MS) {
		cli.tel_elapsed = (u16_t)(cli.tel_elapsed + CLI_TICK_MS);
	}

	if (!cli.busy && cli.known && link_ok()) {
		/* Commands first: a STOP must not wait behind telemetry. */
		if (cli.cmd_len == 0 && rest_utk_app_cmd_take != NULL) {
			int n = rest_utk_app_cmd_take(cli.cmd, (int)sizeof(cli.cmd));
			cli.cmd_len = (n > 0) ? (u8_t)n : 0;
		}
        /* Reserve periodic telemetry slots for ownership updates even
         * during a continuous IMU DRIVE stream. Control commands first. */
        if (cli.cmd_len > 0 &&
            (!cmd_is_stream() ||
             cli.tel_elapsed < REST_TELEMETRY_MS)) {
            cli_start_request(REQ_CMD);
        } else if (cli.tel_elapsed >= REST_TELEMETRY_MS) {
            cli.tel_elapsed = 0;
            cli_start_request(REQ_TEL);
        } else if (cli.cmd_len > 0) {
            cli_start_request(REQ_CMD);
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

#ifdef REST_SERVER_IP
	/* Optional starting guess.  With REST_DISC on, the first beacon
	 * replaces it if the car is somewhere else. */
	if (ip4addr_aton(REST_SERVER_IP, ip_2_ip4(&cli.server))) {
		IP_SET_TYPE(&cli.server, IPADDR_TYPE_V4);
		cli.known = 1;
		tm_printf((UB*)"rest: client -> http://%s:%d\n", CAR_IP(), REST_PORT);
	} else {
		tm_printf((UB*)"rest: bad REST_SERVER_IP \"" REST_SERVER_IP "\"\n");
#if !REST_DISC
		return;			/* stays stopped until reflashed */
#endif
	}
#endif
#if REST_DISC
	if (!cli.known) {
		tm_printf((UB*)"rest: client waiting for the car's beacon\n");
	}
	cli_disc_listen();
#endif
	sys_timeout(CLI_TICK_MS, cli_tick, NULL);
}

int rest_utk_is_connected(void)
{
	return cli.connected ? 1 : 0;
}
