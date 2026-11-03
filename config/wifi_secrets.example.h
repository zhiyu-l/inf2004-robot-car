/*
 *	wifi_secrets.example.h
 *
 *	Copy this file to wifi_secrets.h (same directory) and fill in your own
 *	network's credentials. wifi_secrets.h is listed in .gitignore -- it
 *	will never be committed, so it's safe to put your real password there.
 *
 *	Only used when built with NET=lwip (see build_make/pico_rp2040.mk and
 *	lib/libwifi/sysdepend/pico_rp2040/cyw43_utk.c).
 */

#ifndef WIFI_SECRETS_H
#define WIFI_SECRETS_H

#define WIFI_SSID     "your-network-name"
#define WIFI_PASSWORD "your-network-password"

/* Only used when built with MQTT=1 (also requires NET=lwip). */
#define MQTT_BROKER_IP   "192.168.1.10"
#define MQTT_BROKER_PORT 1883
#define MQTT_CLIENT_ID   "mtk3smp-pico"
#define MQTT_TOPIC       "mtk3smp-pico/heartbeat"

/* Only used when built with REST=server or REST=client (also requires
 * NET=lwip).  REST_SERVER_IP is the car's address: flash the REST=server
 * image first, read "wifi: link up, ip=..." on its console, put that IP
 * here, then build the REST=client image.  A DHCP reservation on the
 * router keeps it from changing. */
#define REST_SERVER_IP   "192.168.1.20"
#define REST_PORT        8080

/* Wireless console (NETLOG=1, on by default with NET=lwip): everything the
 * Pico prints is also sent over WiFi; read it on the laptop with
 *   python tools/netlog_listen.py
 * By default it is broadcast to the whole hotspot, so nothing needs
 * setting.  Uncomment to send only to one laptop, or to change the port. */
/* #define NETLOG_HOST_IP   "192.168.1.30" */
/* #define NETLOG_PORT      5140 */

#endif /* WIFI_SECRETS_H */

#define NETLOG_HOST_IP "xxx.xxx.xxx.xxx"