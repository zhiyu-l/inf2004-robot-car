/*
 *	subsystem1.h
 *	Subsystem 1: WiFi, commands and telemetry (Buddy 1).  Student ID: 2501129
 *
 *	Put here only what OTHER subsystems may use (object IDs, message
 *	formats, priorities); keep everything else LOCAL in the .c files.
 *
 *	Change requirement (Tribunal 1): minimum-bit data representation.
 *	Every field below is stored in exactly the bits its valid range needs.
 *	Ranges marked PROVISIONAL are Buddy 1's placeholders until the owning
 *	buddy confirms them; change the WIFI_BITS_ / WIFI_MAX_ pair together.
 */

#ifndef SUBSYSTEM1_H
#define SUBSYSTEM1_H

#include "../app.h"

/* WiFi is the least important task in the car: lowest band, below every
   other subsystem (TEAM.md section 4 lists bands 12-21). */
#define WIFI_PRI_MAIN 22

#define WIFI_FRAME_DEPTH     4	/* telemetry frames held while offline */
#define WIFI_RX_DEPTH        8	/* commands waiting for the controller  */
#define WIFI_TX_CMD_DEPTH    8	/* REST client: commands waiting to send */
#define WIFI_FRAME_PERIOD_MS 1000

/* ------------------------------------------------------------------ *
 *  Telemetry fields                         one bit each in "present"
 *  Hump peak was removed (20 Nov): the IMU does not detect humps.
 * ------------------------------------------------------------------ */
typedef UB WIFI_TOPIC;
enum {
   WIFI_TOPIC_STATE = 0,	/* car's motor owner (WIFI_CAR_MODE_*)    */
   WIFI_TOPIC_DISTANCE_MM,	/* session distance: START to STOP, mm    */
   WIFI_TOPIC_MOVE_MM,		/* distance of the current/last move, mm  */
   WIFI_TOPIC_BYPASS_MM,	/* distance of the current/last bypass, mm*/
   WIFI_TOPIC_OBSTACLE_CM_X10,	/* obstacle range at detection, 0.1 cm    */
   WIFI_TOPIC_OBSTACLE_LIVE_CM_X10, /* latest live ultrasonic range, 0.1 cm */
   WIFI_TOPIC_OBSTACLE_WIDTH_CM,/* obstacle width from the dense sweep, cm */
   WIFI_TOPIC_OBSTACLE_EDGES,	/* WIFI_EDGE_* bits: which width edges seen */
   WIFI_TOPIC_OBSTACLE_STATUS,	/* Buddy 5 bypass phase (S5_TELEMETRY_*)  */
   WIFI_TOPIC_BYPASS_SIDE,	/* WIFI_SIDE_*                             */
   WIFI_TOPIC_BYPASS_OFFSET_CM_X10, /* planned sideways offset, 0.1 cm     */
   WIFI_TOPIC_BYPASS_RESULT,	/* WIFI_BYPASS_*                           */
   WIFI_TOPIC_HEADING_ERR_X10,	/* compass error, 0.1 deg + WIFI_HEADING_BIAS */
   WIFI_TOPIC_FAULT,		/* system fault bitmask                    */
   WIFI_TOPIC_COUNT
};

/* Valid range of each field is 0..WIFI_MAX_x; values outside it are
   rejected by wifi_telemetry_publish() with E_PAR. */
#define WIFI_BITS_STATE            3	/* PROVISIONAL (team): <= 8 states   */
#define WIFI_MAX_STATE             7

/* Existing 3-bit telemetry STATE: car's current motor owner.
 * 0 = unknown/no owner, 1 = MANUAL selected, 2 = AUTO selected. */
#define WIFI_CAR_MODE_UNKNOWN       0U
#define WIFI_CAR_MODE_MANUAL        1U
#define WIFI_CAR_MODE_AUTO          2U
#define WIFI_BITS_DISTANCE_MM     14	/* odometer, saturates at 16.383 m   */
#define WIFI_MAX_DISTANCE_MM       16383
#define WIFI_BITS_MOVE_MM         14
#define WIFI_MAX_MOVE_MM           16383
#define WIFI_BITS_BYPASS_MM       14
#define WIFI_MAX_BYPASS_MM         16383
#define WIFI_BITS_OBSTACLE_CM_X10 12	/* Buddy 5 s5_scan_sample_t: 0..4000 */
#define WIFI_MAX_OBSTACLE_CM_X10   4000
#define WIFI_BITS_OBSTACLE_LIVE_CM_X10 12
#define WIFI_MAX_OBSTACLE_LIVE_CM_X10  4000
#define WIFI_BITS_OBSTACLE_WIDTH_CM 8	/* 0..255 cm; 0 = not measured       */
#define WIFI_MAX_OBSTACLE_WIDTH_CM  255
#define WIFI_BITS_OBSTACLE_EDGES   2
#define WIFI_MAX_OBSTACLE_EDGES    3
#define WIFI_EDGE_LEFT             1U	/* width is complete only with BOTH  */
#define WIFI_EDGE_RIGHT            2U	/* edges; otherwise it is a minimum  */
#define WIFI_BITS_OBSTACLE_STATUS  3	/* Buddy 5 status: 0..7              */
#define WIFI_MAX_OBSTACLE_STATUS   7
#define WIFI_BITS_BYPASS_SIDE      2
#define WIFI_MAX_BYPASS_SIDE       2
#define WIFI_SIDE_NONE             0U
#define WIFI_SIDE_LEFT             1U
#define WIFI_SIDE_RIGHT            2U
#define WIFI_BITS_BYPASS_OFFSET_CM_X10 10	/* 0..102.3 cm                 */
#define WIFI_MAX_BYPASS_OFFSET_CM_X10  1023
#define WIFI_BITS_BYPASS_RESULT    3
#define WIFI_MAX_BYPASS_RESULT     7
#define WIFI_BYPASS_NONE           0U	/* no bypass yet this boot           */
#define WIFI_BYPASS_RUNNING        1U
#define WIFI_BYPASS_COMPLETE       2U
#define WIFI_BYPASS_STALL          3U	/* a wheel stopped (encoder inactivity) */
#define WIFI_BYPASS_HEADING        4U	/* compass could not confirm heading */
#define WIFI_BYPASS_NO_PLAN        5U	/* scan gave no verified plan        */
#define WIFI_BYPASS_CANCELLED      6U	/* STOP / ESTOP / mode change / link */
#define WIFI_BYPASS_OTHER          7U	/* motion fault, time limit, other   */
#define WIFI_BITS_HEADING_ERR_X10 11	/* signed, sent as value + bias      */
#define WIFI_MAX_HEADING_ERR_X10   2047
#define WIFI_HEADING_BIAS          1024	/* sent 1024 = 0.0 deg; +-102.3 deg  */
#define WIFI_BITS_FAULT           16	/* PROVISIONAL (team): fault word    */
#define WIFI_MAX_FAULT             0xFFFF

/* Buddy 1's bit in the system fault word.  PROVISIONAL bit number until
   the team agrees one shared fault bitmask. */
#define WIFI_FAULT_WIFI_LOSS       (1U << 15)

/* Bits 0-15 of the shared fault flag are the 16-bit system fault word
   carried in every telemetry frame.  Bit 16 is not a fault but a request:
   WiFi sets it the moment an ESTOP command arrives; the Safety Monitor
   waits on it and clears it (TWF_BITCLR).  PROVISIONAL bit number. */
#define WIFI_FAULT_WORD_MASK       0xFFFFU
#define WIFI_EVT_ESTOP_REQ         (1U << 16)

/* ------------------------------------------------------------------ *
 *  Telemetry payload: MQTT topic car22/telemetry, or REST GET /telemetry
 *
 *  WIFI_FRAME_BYTES bytes, packed LSB-first with masks and shifts:
 *  bit n of the frame is bit (n % 8) of byte (n / 8).  Fields follow the
 *  WIFI_TOPIC order after the header:
 *    bits   0-  7  seq                 frame counter, wraps at 255
 *    bits   8- 10  link                WIFI_LINK_STATE
 *    bits  11- 24  present             1 bit per WIFI_TOPIC: value received
 *    bits  25- 27  state
 *    bits  28- 41  distance_mm         session (START..STOP)
 *    bits  42- 55  move_mm
 *    bits  56- 69  bypass_mm
 *    bits  70- 81  obstacle_cm_x10     at detection
 *    bits  82- 93  obstacle_live_cm_x10
 *    bits  94-101  obstacle_width_cm
 *    bits 102-103  obstacle_edges
 *    bits 104-106  obstacle_status     (Buddy 5 phase)
 *    bits 107-108  bypass_side
 *    bits 109-118  bypass_offset_cm_x10
 *    bits 119-121  bypass_result
 *    bits 122-132  heading_err_x10     (+ WIFI_HEADING_BIAS)
 *    bits 133-148  fault               (WIFI_FAULT_WIFI_LOSS set while offline)
 *  149 bits -> 19 bytes.  tools/wifi_mqtt_tool.py decodes it: change both
 *  together, and reflash BOTH Picos (the remote checks the length).
 * ------------------------------------------------------------------ */
#define WIFI_BITS_SEQ    8
#define WIFI_BITS_LINK   3
#define WIFI_FIELD_BITS  (WIFI_BITS_STATE + WIFI_BITS_DISTANCE_MM + \
			  WIFI_BITS_MOVE_MM + WIFI_BITS_BYPASS_MM + \
			  WIFI_BITS_OBSTACLE_CM_X10 + WIFI_BITS_OBSTACLE_LIVE_CM_X10 + \
			  WIFI_BITS_OBSTACLE_WIDTH_CM + WIFI_BITS_OBSTACLE_EDGES + \
			  WIFI_BITS_OBSTACLE_STATUS + WIFI_BITS_BYPASS_SIDE + \
			  WIFI_BITS_BYPASS_OFFSET_CM_X10 + WIFI_BITS_BYPASS_RESULT + \
			  WIFI_BITS_HEADING_ERR_X10 + WIFI_BITS_FAULT)
#define WIFI_FRAME_BITS  (WIFI_BITS_SEQ + WIFI_BITS_LINK + WIFI_TOPIC_COUNT + \
			  WIFI_FIELD_BITS)
#define WIFI_FRAME_BYTES ((WIFI_FRAME_BITS + 7) / 8)	/* 149 bits -> 19 */

/* ------------------------------------------------------------------ *
 *  Commands (MQTT car22/cmd, or REST POST /cmd)        3 bits (<= 8)
 *
 *  Payload / body: byte 0 = id (bits 0-2) | seq (bits 3-7);
 *  optional bytes 1-2 = signed 16-bit argument, little-endian.
 *  Any other length, or id NONE / out of range, is rejected.
 *  DRIVE also rejects a bad argument: mode 7, bit 7 set, STOP with a
 *  throttle, or a moving mode with throttle 0 (see WIFI_DRIVE_ARG).
 *  SET_MODE rejects any argument other than 0, 1 or 2.
 * ------------------------------------------------------------------ */
typedef UB WIFI_CMD_ID;
enum {
   WIFI_CMD_NONE = 0,
   WIFI_CMD_STOP,
   WIFI_CMD_START,
   WIFI_CMD_PING,		/* answered by WiFi itself: sends a frame */
   WIFI_CMD_ESTOP,
   WIFI_CMD_DRIVE,		/* tilt remote: mode + throttle in arg     */
   WIFI_CMD_SET_MODE,     /* 6: arg 0=MANUAL, 1=AUTO, 2=arm selected AUTO */
   WIFI_CMD_COUNT         /* id 7 remains free */
};


/* WIFI_CMD_SET_MODE argument (one 16-bit argument in existing REST framing):
 * Request only. The car stops and reports its new owner in the telemetry
 * STATE field (WIFI_CAR_MODE_*).  Selecting AUTO (arg 1) always leaves it
 * disarmed.  Arg 2 is a separate, explicit arm request accepted ONLY while
 * AUTO owns the stopped car; once armed, AUTO drives the motors.
 */
#define WIFI_CONTROL_MODE_MANUAL 0U
#define WIFI_CONTROL_MODE_AUTO   1U
#define WIFI_CONTROL_AUTO_ARM    2U

/*
 * WIFI_CMD_DRIVE argument:
 *
 * Bits 0-2: movement mode (0-6)
 * Bits 3-6: throttle level (0-15)
 * Bit 7:    reserved, must be zero
 *
 * Reverse is straight only.
 */

/* Legacy move/steer values from the old 3-bit DRIVE format.  Not used by
 * the current firmware; kept only so old code still compiles. */
#define WIFI_DRIVE_MOVE_STOP        0U
#define WIFI_DRIVE_MOVE_FORWARD     1U
#define WIFI_DRIVE_MOVE_REVERSE     2U

#define WIFI_DRIVE_STEER_STRAIGHT   0U
#define WIFI_DRIVE_STEER_LEFT       1U
#define WIFI_DRIVE_STEER_RIGHT      2U

/* Complete movement modes */
#define WIFI_DRIVE_MODE_STOP          0U
#define WIFI_DRIVE_MODE_FORWARD       1U
#define WIFI_DRIVE_MODE_SPIN_LEFT     2U
#define WIFI_DRIVE_MODE_FORWARD_LEFT  3U
#define WIFI_DRIVE_MODE_SPIN_RIGHT    4U
#define WIFI_DRIVE_MODE_FORWARD_RIGHT 5U
#define WIFI_DRIVE_MODE_REVERSE       6U

/* Bit positions and masks */
#define WIFI_DRIVE_MODE_MASK          0x07U
#define WIFI_DRIVE_THROTTLE_MASK      0x0FU
#define WIFI_DRIVE_THROTTLE_SHIFT     3U

/* Pack movement mode and throttle */
#define WIFI_DRIVE_ARG(mode, throttle) \
    ((H)(((mode) & WIFI_DRIVE_MODE_MASK) | \
    (((throttle) & WIFI_DRIVE_THROTTLE_MASK) << \
    WIFI_DRIVE_THROTTLE_SHIFT)))

/* Extract movement mode */
#define WIFI_DRIVE_MODE(arg) \
    ((UB)((arg) & WIFI_DRIVE_MODE_MASK))

/* Extract throttle level */
#define WIFI_DRIVE_THROTTLE(arg) \
    ((UB)(((arg) >> WIFI_DRIVE_THROTTLE_SHIFT) & \
    WIFI_DRIVE_THROTTLE_MASK))

typedef struct {
   UB id  : 3;		/* WIFI_CMD_ID                          */
   UB seq : 5;		/* sender's sequence number, wraps at 31 */
   H  arg;		/* optional argument, 0 if none          */
} WIFI_COMMAND;		/* 4 bytes (was 12)                      */

/* ------------------------------------------------------------------ *
 *  Link state                                          3 bits (7 states)
 * ------------------------------------------------------------------ */
typedef UB WIFI_LINK_STATE;
enum {
   WIFI_LINK_INIT = 0,
   WIFI_LINK_JOINING,
   WIFI_LINK_WAIT_IP,
   WIFI_LINK_CONNECTING,
   WIFI_LINK_CONNECTED,
   WIFI_LINK_RECOVERING,
   WIFI_LINK_RADIO_FAULT
};

/* Diagnostic counters.  16 bits each: they wrap (after 65535), but the
   difference between two snapshots stays correct modulo 65536. */
typedef struct {
   UH published;		/* telemetry values accepted              */
   UH range_errors;		/* telemetry values rejected (out of range) */
   UH dropped;			/* frames discarded, queue full (offline) */
   UH sent;			/* frames sent: MQTT publish, REST reply  */
   UH send_failed;
   UH commands_received;
   UH commands_rejected;	/* bad length or id                       */
   UH commands_dropped;		/* controller queue full                  */
   UH flag_errors;		/* fault flag set/clear/read failed       */
   UH reconnects;
   UB state : 3;		/* WIFI_LINK_STATE                        */
} WIFI_STATS;

/* Store the latest value of one field; sent in the next 1 s frame.
   Never waits on the network.  Task context only (takes a mutex). */
IMPORT ER wifi_telemetry_publish(WIFI_TOPIC topic, INT value);

/* Next command for the Vehicle Controller; E_TMOUT if none.  Commands
   arrive over MQTT (car22/cmd) or REST (POST /cmd), same format. */
IMPORT ER wifi_command_poll(WIFI_COMMAND *cmd);

/* Remote-control side (REST=client image only): queue a command for the
   car.  WiFi adds the sequence number and POSTs it to the car's /cmd.
   Never waits on the network.  Task context only (takes a mutex).
   Returns E_OK, E_PAR (bad id, or a bad DRIVE / SET_MODE arg),
   E_TMOUT (WIFI_TX_CMD_DEPTH commands
   already waiting; no sequence number is used up), or E_NOSPT in any
   image that is not a REST client. */
IMPORT ER wifi_command_send(WIFI_CMD_ID id, H arg);

IMPORT WIFI_LINK_STATE wifi_get_state(void);

/* Pico #1 only: TRUE when a recent /telemetry response from the car
 * explicitly reports MANUAL ownership.  All other cases pause DRIVE. */
IMPORT BOOL wifi_car_manual_selected(void);
/* Latest fresh car-owned mode; UNKNOWN if link/telemetry is stale. */
IMPORT UB wifi_car_reported_mode(void);

/* Connect WiFi to the team's shared fault bitmask, a micro T-Kernel event
   flag created by its owner (team decision pending).  Call once after
   creating it; 0 detaches.  From then on WiFi:
     - sets WIFI_FAULT_WIFI_LOSS while the link is not CONNECTED (no
       MQTT broker and no REST peer), clears it when the link is back,
       and re-checks it every 100 ms;
     - sets WIFI_EVT_ESTOP_REQ as soon as an ESTOP command arrives
       (the command is still queued for the Vehicle Controller as well;
       if that queue is full the ESTOP is still reported as accepted,
       because the request bit is already set);
     - on detach (0) or switching flags, clears WIFI_FAULT_WIFI_LOSS on
       the old flag (WIFI_EVT_ESTOP_REQ is left for the Safety Monitor);
     - copies bits 0-15 of the flag into each frame's fault field.
   An event flag is used because tk_set_flg / tk_clr_flg change single
   bits atomically, even with tasks on both cores (SMP=1): a plain
   "faults |= bit" on a shared variable could lose another task's bit.
   Until a flag is attached, WiFi still reports its own loss bit in the
   frame. */
IMPORT ER wifi_attach_fault_flag(ID flgid);

IMPORT void wifi_get_stats(WIFI_STATS *out);

#endif /* SUBSYSTEM1_H */
