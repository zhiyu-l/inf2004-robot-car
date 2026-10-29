#include "controller_http.h"

#include <stdint.h>

static CONTROLLER_COMMAND latest_command = {
    .movement = MOVE_STOP,
    .steering = STEER_STRAIGHT
};

void controller_http_set_command(CONTROLLER_COMMAND command)
{
    latest_command = command;
}