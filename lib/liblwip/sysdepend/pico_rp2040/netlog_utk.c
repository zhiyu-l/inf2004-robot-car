/*
 *	netlog_utk.c
 *	Wireless console, part 2 of 2: empty the console ring into UDP packets.
 *
 *	Part 1 (lib/libtm/sysdepend/pico_rp2040/netlog_ring.c) keeps a copy of
 *	every console byte.  This file runs on cyw43_utk_task, the only task
 *	allowed to touch lwIP, and every NETLOG_PERIOD_MS sends whatever has
 *	piled up.  Packet format and settings: netlog_utk.h.
 *
 *	RULE: nothing in this file may print.  Anything it printed would go
 *	into the ring, be sent, and (on an error) print again: a feedback loop.
 *	Failures are counted into the "bytes-lost" header field instead.
 *
 *	Like mqtt_utk.c and rest_utk_*.c, this is an lwIP file: tm/tmonitor.h
 *	is the only kernel header it may include (see rest_utk_internal.h).
 */

#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/sys.h"
#include "wifi_secrets.h"
#include "netlog_utk.h"
#include <tm/tmonitor.h>

#ifndef NETLOG_NAME
#if TM_REST_SERVER
#define NETLOG_NAME "car"
#elif TM_REST_CLIENT
#define NETLOG_NAME "remote"
#else
#define NETLOG_NAME "pico"
#endif
#endif

/* How often to send.  50 ms keeps lines feeling live without a packet per
 * tm_printf call. */
#ifndef NETLOG_PERIOD_MS
#define NETLOG_PERIOD_MS 50
#endif

/* Console bytes per packet.  Well under one 1500-byte WiFi frame, so a
 * packet is never split into IP fragments. */
#define NETLOG_CHUNK 1024

/* At most this many packets per call: after boot the ring may hold a few
 * KB, and sending it all at once would hold up cyw43_poll() (and with it
 * REST commands) for longer than it should. */
#define NETLOG_MAX_PACKETS_PER_POLL 4

/* netlog_ring.c (kernel side). */
extern int tm_netlog_take(unsigned char *buf, int max, unsigned int *lost);

static struct udp_pcb *pcb;
static ip_addr_t       dest;
static u32_t           last_send_ms;
static u32_t           packet_seq;
static u32_t           send_lost;	/* bytes lwIP could not send */
static unsigned char   data[NETLOG_CHUNK];

/* Small string helpers: this port has no snprintf. */
static int put_str(char *dst, int len, int max, const char *src)
{
	while (*src != '\0' && len < max - 1) {
		dst[len++] = *src++;
	}
	dst[len] = '\0';
	return len;
}

static int put_uint(char *dst, int len, int max, u32_t v)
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

/* Where packets go: NETLOG_HOST_IP if set, else this subnet's broadcast
 * address, e.g. 192.168.43.57 with mask 255.255.255.0 -> 192.168.43.255.
 * Worked out on every send, because the IP only exists after DHCP and
 * can change if WiFi rejoins. */
static int pick_destination(void)
{
#ifdef NETLOG_HOST_IP
	return ipaddr_aton(NETLOG_HOST_IP, &dest) ? 1 : 0;
#else
	u32_t ip, mask;

	if (netif_default == NULL) {
		return 0;
	}
	ip   = ip4_addr_get_u32(netif_ip4_addr(netif_default));
	mask = ip4_addr_get_u32(netif_ip4_netmask(netif_default));
	if (ip == 0U) {
		return 0;			/* no DHCP address yet */
	}
	if (mask == 0U) {
		ip_addr_set_ip4_u32(&dest, IPADDR_BROADCAST);
	} else {
		ip_addr_set_ip4_u32(&dest, (ip & mask) | ~mask);
	}
	return 1;
#endif
}

void netlog_utk_poll(void)
{
	char         hdr[48];
	struct pbuf *p;
	unsigned int ring_lost;
	u32_t        now = sys_now();
	int          hlen, n, i;

	if ((u32_t)(now - last_send_ms) < (u32_t)NETLOG_PERIOD_MS) {
		return;
	}
	last_send_ms = now;

	if (pcb == NULL) {
		pcb = udp_new();
		if (pcb == NULL) {
			return;			/* try again next period */
		}
		ip_set_option(pcb, SOF_BROADCAST);
	}
	if (!pick_destination()) {
		return;
	}

	for (i = 0; i < NETLOG_MAX_PACKETS_PER_POLL; i++) {
		n = tm_netlog_take(data, (int)sizeof(data), &ring_lost);
		if (n <= 0) {
			break;			/* nothing new */
		}

		hlen = put_str(hdr, 0, (int)sizeof(hdr), "NL1 ");
		hlen = put_str(hdr, hlen, (int)sizeof(hdr), NETLOG_NAME);
		hlen = put_str(hdr, hlen, (int)sizeof(hdr), " ");
		hlen = put_uint(hdr, hlen, (int)sizeof(hdr), packet_seq);
		hlen = put_str(hdr, hlen, (int)sizeof(hdr), " ");
		hlen = put_uint(hdr, hlen, (int)sizeof(hdr),
				(u32_t)ring_lost + send_lost);
		hlen = put_str(hdr, hlen, (int)sizeof(hdr), "\n");

		p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)(hlen + n), PBUF_RAM);
		if (p == NULL) {
			send_lost += (u32_t)n;	/* lwIP out of memory */
			break;
		}
		(void)pbuf_take(p, hdr, (u16_t)hlen);
		(void)pbuf_take_at(p, data, (u16_t)n, (u16_t)hlen);

		/* The sequence number is used up even if the send fails, so
		 * the listener sees a gap exactly where bytes went missing. */
		packet_seq++;
		if (udp_sendto(pcb, p, &dest, NETLOG_PORT) != ERR_OK) {
			send_lost += (u32_t)n;
		}
		pbuf_free(p);
	}
}
