#include "controller_http.h"

// Latest packed command.
// STOP + STRAIGHT = 00000000
static uint8_t latest_command = 0;

void controller_http_set_command(CONTROLLER_COMMAND command)
{
    // Keep only the 3 valid command bits
    latest_command = command & 0x07u;
}

CONTROLLER_COMMAND controller_http_get_command(void)
{
    return latest_command;
}
