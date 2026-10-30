#if defined(TM_WIFI_CYW43)
#include <hardware/pio.h>
#include <hardware/pio_instructions.h>

/* The RP2040 system clock is 125 MHz, so this gives 1 us PIO cycles. */
#define S5_PIO_CLOCK_DIVIDER (125U)

enum
{
    S5_ECHO_WAIT_LOW = 0,
    S5_ECHO_WAIT_HIGH,
    S5_ECHO_INIT_COUNTER,
    S5_ECHO_CHECK_HIGH,
    S5_ECHO_CAPTURE_LOW,
    S5_ECHO_COUNT_HIGH,
    S5_ECHO_COPY_COUNT,
    S5_ECHO_PUSH_COUNT,
    S5_ECHO_RESTART,
    S5_ECHO_CAPTURE_LENGTH
};

static uint16_t g_s5_echo_capture_instructions[S5_ECHO_CAPTURE_LENGTH];
static pio_program_t g_s5_echo_capture_program = {
    .instructions = g_s5_echo_capture_instructions,
    .length = S5_ECHO_CAPTURE_LENGTH,
    .origin = -1,
    .pio_version = PICO_PIO_VERSION,
};

static PIO g_s5_echo_pio;
static uint g_s5_echo_sm;
static uint g_s5_echo_offset;
static pio_sm_config g_s5_echo_config;

int s5_ultrasonic_pio_init(unsigned int echo_pin)
{
    g_s5_echo_capture_instructions[S5_ECHO_WAIT_LOW] =
        pio_encode_wait_gpio(false, echo_pin);
    g_s5_echo_capture_instructions[S5_ECHO_WAIT_HIGH] =
        pio_encode_wait_gpio(true, echo_pin);
    g_s5_echo_capture_instructions[S5_ECHO_INIT_COUNTER] =
        pio_encode_mov_not(pio_x, pio_null);
    g_s5_echo_capture_instructions[S5_ECHO_CHECK_HIGH] =
        pio_encode_jmp_pin(S5_ECHO_COUNT_HIGH);
    g_s5_echo_capture_instructions[S5_ECHO_CAPTURE_LOW] =
        pio_encode_jmp(S5_ECHO_COPY_COUNT);
    g_s5_echo_capture_instructions[S5_ECHO_COUNT_HIGH] =
        pio_encode_jmp_x_dec(S5_ECHO_CHECK_HIGH);
    g_s5_echo_capture_instructions[S5_ECHO_COPY_COUNT] =
        pio_encode_mov(pio_isr, pio_x);
    g_s5_echo_capture_instructions[S5_ECHO_PUSH_COUNT] =
        pio_encode_push(false, true);
    g_s5_echo_capture_instructions[S5_ECHO_RESTART] =
        pio_encode_jmp(S5_ECHO_WAIT_LOW);

    if (!pio_claim_free_sm_and_add_program_for_gpio_range(
            &g_s5_echo_capture_program,
            &g_s5_echo_pio,
            &g_s5_echo_sm,
            &g_s5_echo_offset,
            echo_pin,
            1U,
            false))
    {
        return 0;
    }

    g_s5_echo_config = pio_get_default_sm_config();
    sm_config_set_in_pins(&g_s5_echo_config, echo_pin);
    sm_config_set_jmp_pin(&g_s5_echo_config, echo_pin);
    sm_config_set_wrap(&g_s5_echo_config,
                       g_s5_echo_offset,
                       g_s5_echo_offset + S5_ECHO_CAPTURE_LENGTH - 1U);
    sm_config_set_clkdiv_int_frac8(
        &g_s5_echo_config,
        S5_PIO_CLOCK_DIVIDER,
        0U
    );

    if (pio_sm_init(g_s5_echo_pio,
                    g_s5_echo_sm,
                    g_s5_echo_offset,
                    &g_s5_echo_config) != PICO_OK)
    {
        pio_remove_program_and_unclaim_sm(&g_s5_echo_capture_program,
                                          g_s5_echo_pio,
                                          g_s5_echo_sm,
                                          g_s5_echo_offset);
        return 0;
    }

    gpio_set_function(echo_pin,
                      PIO_FUNCSEL_NUM(g_s5_echo_pio, echo_pin));
    return 1;
}

int s5_ultrasonic_pio_start(void)
{
    if (pio_sm_init(g_s5_echo_pio,
                    g_s5_echo_sm,
                    g_s5_echo_offset,
                    &g_s5_echo_config) != PICO_OK)
    {
        return 0;
    }

    pio_sm_set_enabled(g_s5_echo_pio, g_s5_echo_sm, true);
    return 1;
}

int s5_ultrasonic_pio_read(uint32_t *captured_count)
{
    if (captured_count == 0 ||
        pio_sm_is_rx_fifo_empty(g_s5_echo_pio, g_s5_echo_sm))
    {
        return 0;
    }

    *captured_count = pio_sm_get(g_s5_echo_pio, g_s5_echo_sm);
    return 1;
}

void s5_ultrasonic_pio_stop(void)
{
    pio_sm_set_enabled(g_s5_echo_pio, g_s5_echo_sm, false);
}

#endif
