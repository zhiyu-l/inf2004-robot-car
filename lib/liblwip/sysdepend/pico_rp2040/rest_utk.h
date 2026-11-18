/*
 *	rest_utk.h
 *	REST (HTTP/1.1) server or client for micro T-Kernel (RP2040, NO_SYS=1)
 *
 *	One role per image, picked at build time:
 *	  make NET=lwip REST=server   car:        rest_utk_server.c,
 *	                                          listens on REST_PORT
 *	  make NET=lwip REST=client   controller: rest_utk_client.c,
 *	                                          finds the car by its beacon
 *	Both files implement the two functions below, so callers do not care
 *	which role was built.
 *
 *	Car discovery (so nobody has to type the car's IP):
 *	  The car broadcasts a 1-byte UDP "beacon" (REST_DISC_ID) to the whole
 *	  hotspot every REST_DISC_MS on REST_DISC_PORT.  The remote listens on
 *	  that port and talks to whichever address the beacon came from, and
 *	  follows the car if the hotspot hands it a new IP.  REST_SERVER_IP is
 *	  now optional: if set, the remote uses it until the first beacon.
 *	  REST_DISC 0 turns discovery off on both sides (fixed IP only).
 *
 *	Like mqtt_utk.c, everything here runs on cyw43_utk_task, the single
 *	owner of the radio and lwIP.  Application tasks never call this file;
 *	they go through subsystem 1 (wifi_command_poll, wifi_command_send,
 *	wifi_telemetry_publish), which supplies the rest_utk_app_* hooks.
 *
 *	Endpoints (server).  Bodies are the same compact binary payloads the
 *	MQTT path uses (app_program/subsystem1/subsystem1.h):
 *	  POST /cmd        body = 1- or 3-byte command
 *	                   204 queued, 200 + frame for PING,
 *	                   400 bad command, 503 controller queue full
 *	  GET  /telemetry  200 + 10-byte telemetry frame
 *	  GET  /           200 + one line of plain-text status
 *	Anything else: 404 (unknown path) or 405 (wrong method).
 */

#ifndef REST_UTK_H
#define REST_UTK_H

/* Port the server listens on and the client connects to.  Override in
 * config/wifi_secrets.h. */
#ifndef REST_PORT
#define REST_PORT 8080
#endif

/* Car discovery.  All overridable in config/wifi_secrets.h. */
#ifndef REST_DISC
#define REST_DISC 1		/* 1 = beacon on, 0 = fixed REST_SERVER_IP  */
#endif
#ifndef REST_DISC_PORT
#define REST_DISC_PORT 5141	/* UDP port of the beacon (NETLOG is 5140)  */
#endif
#ifndef REST_DISC_MS
#define REST_DISC_MS 1000	/* car sends one beacon this often          */
#endif
#ifndef REST_DISC_ID
#define REST_DISC_ID 22		/* the whole beacon: 1 byte, our team number */
#endif

/* Return codes of rest_utk_app_cmd() below 0. */
#define REST_UTK_BAD   (-1)	/* command rejected      -> 400 */
#define REST_UTK_BUSY  (-2)	/* could not queue it    -> 503 */

/*
 * Call from cyw43_utk_task() whenever the link is CYW43_LINK_UP (see
 * cyw43_utk.c).  Safe to call on every poll: setup happens only once.
 *   server: opens the listening socket on REST_PORT; once listening,
 *           each call also sends the discovery beacon when it is due
 *   client: starts listening for the beacon, and the 100 ms tick that sends queued commands and polls
 *           GET /telemetry every REST_TELEMETRY_MS
 */
void rest_utk_start(void);

/* server: 1 while listening.  client: 1 while the server is answering
 * (the last request got a reply).  Read by subsystem 1 for its link state. */
int rest_utk_is_connected(void);

#endif /* REST_UTK_H */
