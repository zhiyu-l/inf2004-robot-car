/*
 *	rest_utk_server.c
 *	REST (HTTP/1.1) server for micro T-Kernel (RP2040, NO_SYS=1): the car.
 *
 *	Built only with make NET=lwip REST=server.  Listens on REST_PORT and
 *	serves the endpoints listed in rest_utk.h:
 *	  POST /cmd        -> rest_utk_app_cmd()    (subsystem 1)
 *	  GET  /telemetry  -> rest_utk_app_frame()
 *	  GET  /           -> rest_utk_app_status()
 *
 *	Threading: like mqtt_utk.c, every function here runs on cyw43_utk_task,
 *	the single owner of the radio and lwIP (docs/RELEASE.md safety rule 6).
 *	lwIP calls the tcp_* callbacks from cyw43_poll() / sys_check_timeouts()
 *	on that task, and rest_utk_start() is called from its poll loop.  No
 *	other task or core ever touches a pcb, so nothing here needs a lock.
 *
 *	Raw TCP pattern taken from Andrew's standalone tests on wifi-http-test
 *	(standalone_tests/wifi_test.c), moved onto the kernel's service task and
 *	hardened:
 *	  - requests may arrive split over several pbufs: they are collected
 *	    until the headers and Content-Length bytes are all in
 *	  - every pcb has an error callback, a timeout, and is detached before
 *	    tcp_abort() (which would otherwise call back into freed state)
 *	  - received data is always tcp_recved() before tcp_close(), or lwIP
 *	    answers the close with RST and the reply is lost
 *	  - bodies are the compact binary payloads of subsystem 1, not text
 *
 *	Shared helpers (header parsing, safe close) are in rest_utk_internal.h.
 *
 *	Discovery beacon (REST_DISC, rest_utk.h): once the listener is up,
 *	every REST_DISC_MS the car broadcasts one byte, REST_DISC_ID, to UDP
 *	REST_DISC_PORT on its subnet.  The remote reads the sender address off
 *	that packet, so it never needs the car's IP compiled in.
 */

#include "rest_utk_internal.h"
#if REST_DISC
#include "lwip/udp.h"
#endif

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
		tm_printf((UB*)"rest: reply %d could not be sent, err=%d\n", code, (int)err);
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
		/* RX = this board received the request; the reply code is
		   what it answered. */
		tm_printf((UB*)"rest: RX %s from %s (%d B body) -> replied %d\n",
			  line, ipaddr_ntoa(&c->pcb->remote_ip), clen, code);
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
	tm_printf((UB*)"rest: RX connection error %d\n", (int)err);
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
		tm_printf((UB*)"rest: RX refused a connection (busy)\n");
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

#if REST_DISC
static struct udp_pcb	*beacon_pcb;
static u32_t		beacon_last_ms;
static u8_t		beacon_running;		/* beacon_last_ms is valid  */
static u8_t		beacon_announced;	/* "beacon ..." line printed */
static u8_t		beacon_warned;		/* "failed" line printed     */

/* Send the 1-byte beacon if REST_DISC_MS has passed.  Called on every
 * poll (every 2 ms), so most calls just compare two numbers and return. */
static void srv_beacon(void)
{
	u32_t		now = sys_now();
	u32_t		ip, mask;
	ip_addr_t	dest;
	struct pbuf	*p;
	u8_t		id = REST_DISC_ID;

	if (beacon_running &&
	    (u32_t)(now - beacon_last_ms) < (u32_t)REST_DISC_MS) {
		return;
	}
	if (netif_default == NULL) {
		return;
	}
	ip   = ip4_addr_get_u32(netif_ip4_addr(netif_default));
	mask = ip4_addr_get_u32(netif_ip4_netmask(netif_default));
	if (ip == 0U) {
		return;				/* no DHCP address yet */
	}
	beacon_last_ms = now;
	beacon_running = 1;

	if (beacon_pcb == NULL) {
		beacon_pcb = udp_new();
		if (beacon_pcb == NULL) {
			return;			/* try again next period */
		}
		ip_set_option(beacon_pcb, SOF_BROADCAST);
	}

	/* Subnet broadcast, e.g. 10.140.224.165 / 255.255.255.0 ->
	 * 10.140.224.255: every device on the hotspot receives it. */
	ip_addr_set_ip4_u32(&dest, (mask == 0U) ? IPADDR_BROADCAST
						: ((ip & mask) | ~mask));

	p = pbuf_alloc(PBUF_TRANSPORT, 1, PBUF_RAM);
	if (p == NULL) {
		return;
	}
	(void)pbuf_take(p, &id, 1);
	if (udp_sendto(beacon_pcb, p, &dest, REST_DISC_PORT) != ERR_OK) {
		if (!beacon_warned) {	/* say it once, not every second */
			beacon_warned = 1;
			tm_printf((UB*)"rest: beacon send failed\n");
		}
	} else if (!beacon_announced) {
		beacon_announced = 1;
		tm_printf((UB*)"rest: beacon id=%d to %s:%d every %d ms\n",
			  REST_DISC_ID, ipaddr_ntoa(&dest), REST_DISC_PORT,
			  REST_DISC_MS);
	}
	pbuf_free(p);
}
#endif

void rest_utk_start(void)
{
	struct tcp_pcb	*pcb;
	err_t		err;

	if (srv_listener != NULL) {
#if REST_DISC
		srv_beacon();	/* only advertise a server that is listening */
#endif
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
