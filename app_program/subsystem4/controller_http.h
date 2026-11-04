#ifndef CONTROLLER_HTTP_H
#define CONTROLLER_HTTP_H

#include <stdint.h>

// Movement uses 1 bit
#define MOVE_STOP       0u
#define MOVE_FORWARD    1u

// Steering uses 2 bits
#define STEER_STRAIGHT  0u
#define STEER_LEFT      1u
#define STEER_RIGHT     2u

// Bit positions and masks
#define MOVE_MASK       0x01u
#define STEER_MASK      0x06u
#define STEER_SHIFT     1u

// One byte stores the complete command.
// Only 3 bits contain application information.
typedef uint8_t CONTROLLER_COMMAND;

// Pack movement and steering into one byte
static inline CONTROLLER_COMMAND pack_command(
    uint8_t movement,
    uint8_t steering)
{
    return (uint8_t)(
        (movement & MOVE_MASK) |
        ((steering & 0x03u) << STEER_SHIFT)
    );
}

// Extract movement
static inline uint8_t unpack_movement(
    CONTROLLER_COMMAND command)
{
    return command & MOVE_MASK;
}

// Extract steering
static inline uint8_t unpack_steering(
    CONTROLLER_COMMAND command)
{
    return (command & STEER_MASK) >> STEER_SHIFT;
}

// Temporary command storage interface
void controller_http_set_command(CONTROLLER_COMMAND command);
CONTROLLER_COMMAND controller_http_get_command(void);

#endif
