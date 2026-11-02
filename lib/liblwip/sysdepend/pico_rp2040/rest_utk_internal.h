/*
 *	rest_utk_internal.h
 *	Helpers shared by rest_utk_server.c and rest_utk_client.c.  Not for
 *	use outside lib/liblwip/sysdepend/pico_rp2040/: application code goes
 *	through subsystem 1 (rest_utk.h describes the endpoints).
 *
 *	Like mqtt_utk.c, the REST files include no tk/tkernel.h and no pico-sdk
 *	header: tm/tmonitor.h is the only kernel header, and it is
 *	namespace-safe next to lwIP (LWIP_NO_CTYPE_H in lwipopts.h).
 *	Everything here is static inline, so each file gets its own copy and
 *	unused helpers cost nothing.
 */

#ifndef REST_UTK_INTERNAL_H
#define REST_UTK_INTERNAL_H

#include "lwip/tcp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/timeouts.h"
#include "lwip/sys.h"
#include "wifi_secrets.h"
#include "rest_utk.h"
#include <tm/tmonitor.h>

/* 1: print one line per request (default while testing).  0: errors only.
 * Override in config/wifi_secrets.h. */
#ifndef REST_VERBOSE
#define REST_VERBOSE 1
#endif

/* ------------------------------------------------------------------ *
 *  Small string helpers (this port has no snprintf)
 * ------------------------------------------------------------------ */

static inline int str_append(char *dst, int len, int max, const char *src)
{
	while (*src != '\0' && len < max - 1) {
		dst[len++] = *src++;
	}
	dst[len] = '\0';
	return len;
}

static inline int uint_append(char *dst, int len, int max, unsigned int v)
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

static inline char lower(char c)
{
	return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

/* Index just past the blank line ending the headers, or -1 if not yet in. */
static inline int header_end(const char *buf, int len)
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
static inline int header_uint(const char *buf, int hdr_end, const char *name)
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
static inline void pcb_detach(struct tcp_pcb *pcb)
{
	tcp_arg(pcb, NULL);
	tcp_recv(pcb, NULL);
	tcp_sent(pcb, NULL);
	tcp_err(pcb, NULL);
	tcp_poll(pcb, NULL, 0);
}

/* Graceful close, falling back to abort.  Returns ERR_ABRT if the pcb was
 * aborted: a tcp callback must then return ERR_ABRT itself. */
static inline err_t pcb_close(struct tcp_pcb *pcb)
{
	pcb_detach(pcb);
	if (tcp_close(pcb) != ERR_OK) {
		tcp_abort(pcb);
		return ERR_ABRT;
	}
	return ERR_OK;
}

#endif /* REST_UTK_INTERNAL_H */
