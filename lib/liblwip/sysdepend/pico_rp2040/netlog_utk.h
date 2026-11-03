/*
 *	netlog_utk.h
 *	Wireless console for micro T-Kernel (RP2040, NO_SYS=1): sends a copy of
 *	everything the console prints to the laptop as UDP packets, so the car
 *	and the remote can be read without a USB cable.
 *
 *	  make NET=lwip ...            NETLOG=1 is the default with lwIP
 *	  make NET=lwip NETLOG=0 ...   turn it off
 *	  python tools/netlog_listen.py      on the laptop, same WiFi
 *
 *	Settings (all optional, in config/wifi_secrets.h):
 *	  NETLOG_HOST_IP  "a.b.c.d"  send only to this laptop.  Leave it
 *	                             undefined to broadcast to the whole
 *	                             subnet: then the laptop's IP never has to
 *	                             be known, and any laptop on the hotspot
 *	                             can listen.
 *	  NETLOG_PORT     5140       UDP port the listener binds
 *	  NETLOG_NAME     "car"      label on each line.  Default: "car" for
 *	                             REST=server, "remote" for REST=client
 *
 *	Packet format (one UDP datagram, plain ASCII):
 *	  "NL1 <name> <packet-seq> <bytes-lost>\n" then raw console bytes.
 *	  packet-seq counts up from 0 at boot: a gap means packets were lost
 *	  on the air, a jump back to 0 means the Pico restarted.
 *	  bytes-lost is a running total of console bytes that never made it
 *	  (ring overwrote them, or lwIP had no memory to send them).
 *	A packet may end in the middle of a line; the listener joins them.
 */

#ifndef NETLOG_UTK_H
#define NETLOG_UTK_H

#ifndef NETLOG_PORT
#define NETLOG_PORT 5140
#endif

/* Call from cyw43_utk_task() on every loop while the link is
 * CYW43_LINK_UP (see cyw43_utk.c).  Cheap when there is nothing to send. */
void netlog_utk_poll(void);

#endif /* NETLOG_UTK_H */
