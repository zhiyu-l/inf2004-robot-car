#ifndef CONTROLLER_HTTP_H
#define CONTROLLER_HTTP_H

typedef enum {
    MOVE_STOP = 0,
    MOVE_FORWARD
} MOVE_CMD;

typedef enum {
    STEER_STRAIGHT = 0,
    STEER_LEFT,
    STEER_RIGHT
} STEER_CMD;

typedef struct {
    MOVE_CMD movement;
    STEER_CMD steering;
} CONTROLLER_COMMAND;

void controller_http_set_command(CONTROLLER_COMMAND command);

#endif