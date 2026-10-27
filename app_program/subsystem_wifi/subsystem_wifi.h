/*
 *	subsystem_wifi.h
 *	WiFi, commands and telemetry (Buddy 1).  Student ID: 2501129
 *
 *	Put here only what OTHER subsystems may use (object IDs, message
 *	formats, priorities); keep everything else LOCAL in the .c files.
 */

#ifndef SUBSYSTEM_WIFI_H
#define SUBSYSTEM_WIFI_H

#include "../app.h"

/* WiFi is the least important task in the car: lowest band, below every
   other subsystem (TEAM.md section 4 lists bands 12-21). */
#define WIFI_PRI_MAIN 22

#define WIFI_TX_DEPTH 16

#define WIFI_RX_DEPTH 8

//Type of telemetry value
typedef enum {
   WIFI_TOPIC_STATE = 0,
   WIFI_TOPIC_DISTANCE_CM,
   WIFI_TOPIC_HUMP_PEAK,
   WIFI_TOPIC_OBSTACLE_CM,
   WIFI_TOPIC_BARCODE,
   WIFI_TOPIC_FAULT,
   WIFI_TOPIC_COUNT
} WIFI_TOPIC;

typedef enum {
   WIFI_CMD_NONE = 0,
   WIFI_CMD_STOP,
   WIFI_CMD_START,
   WIFI_CMD_PING,
   WIFI_CMD_ESTOP
} WIFI_CMD_ID;

typedef struct {
   WIFI_CMD_ID id;
   INT arg;
   UW seq;
} WIFI_COMMAND;

typedef enum {
   WIFI_LINK_INIT = 0,
   WIFI_LINK_JOINING,
   WIFI_LINK_WAIT_IP,
   WIFI_LINK_CONNECTING,
   WIFI_LINK_CONNECTED,
   WIFI_LINK_RECOVERING,
   WIFI_LINK_RADIO_FAULT
} WIFI_LINK_STATE;

typedef struct {
   WIFI_LINK_STATE state;
   UW published;
   UW dropped;
   UW sent;
   UW send_failed;
   UW commands_received;
   UW reconnects;
} WIFI_STATS;

IMPORT ER wifi_telemetry_publish(WIFI_TOPIC topic, INT value);

IMPORT ER wifi_command_poll(WIFI_COMMAND *cmd);

IMPORT WIFI_LINK_STATE wifi_get_state(void);

IMPORT void wifi_get_stats(WIFI_STATS *out);

#endif /* SUBSYSTEM_WIFI_H */
