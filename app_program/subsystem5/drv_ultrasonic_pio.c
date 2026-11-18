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

/* Handheld Maker Pi Pico RGB status indicator (GP28). */
/* Maker Pi Pico rev 1.2: single WS2812 RGB LED, data on GP28.
 * PIO runs the 800kHz waveform independently of Wi-Fi/IMU tasks.
 * Colour is based on the CAR's fresh telemetry, not inferred from tilt.
 * No claim about ARMED state: ownership telemetry only exposes MANUAL/AUTO.
 */
#define HANDHELD_LED_PIN 28U
static PIO handheld_led_pio;
static uint handheld_led_sm;
static uint handheld_led_offset;
static bool handheld_led_ready;
static uint32_t handheld_led_last = 0xffffffffU;
static uint16_t handheld_led_code[4];
static pio_program_t handheld_led_program = {
    .instructions = handheld_led_code,
    .length = 4,
    .origin = -1,
    .pio_version = PICO_PIO_VERSION,
};

int handheld_led_init(void)
{
    pio_sm_config cfg;
    /* 10 PIO clocks per data bit: 3 high/low setup + 7 continuation. */
    handheld_led_code[0] = pio_encode_out(pio_x, 1) | (2U << 8);
    handheld_led_code[1] = pio_encode_jmp_not_x(3) | (1U << 12) | (1U << 8);
    handheld_led_code[2] = pio_encode_jmp(0) | (1U << 12) | (4U << 8);
    handheld_led_code[3] = pio_encode_nop() | (4U << 8);
    if (!pio_claim_free_sm_and_add_program_for_gpio_range(
            &handheld_led_program, &handheld_led_pio, &handheld_led_sm,
            &handheld_led_offset, HANDHELD_LED_PIN, 1U, false)) {
        return 0;
    }
    cfg = pio_get_default_sm_config();
    sm_config_set_wrap(&cfg, handheld_led_offset,
                       handheld_led_offset + 3U);
    sm_config_set_sideset(&cfg, 1U, false, false);
    sm_config_set_sideset_pins(&cfg, HANDHELD_LED_PIN);
    sm_config_set_out_shift(&cfg, false, true, 24U);
    sm_config_set_fifo_join(&cfg, PIO_FIFO_JOIN_TX);
    /* RP2040 project clock: 125 MHz; 8 MHz PIO for WS2812. */
    sm_config_set_clkdiv(&cfg, 15.625f);
    pio_gpio_init(handheld_led_pio, HANDHELD_LED_PIN);
    pio_sm_set_consecutive_pindirs(handheld_led_pio, handheld_led_sm,
                                   HANDHELD_LED_PIN, 1U, true);
    if (pio_sm_init(handheld_led_pio, handheld_led_sm,
                    handheld_led_offset, &cfg) != PICO_OK) {
        pio_remove_program_and_unclaim_sm(&handheld_led_program,
                handheld_led_pio, handheld_led_sm, handheld_led_offset);
        return 0;
    }
    pio_sm_set_enabled(handheld_led_pio, handheld_led_sm, true);
    handheld_led_ready = true;
    return 1;
}

static void handheld_led_set(uint8_t red, uint8_t green, uint8_t blue)
{
    uint32_t grb = ((uint32_t)green << 16) |
                   ((uint32_t)red << 8) | blue;
    if (!handheld_led_ready || grb == handheld_led_last ||
        pio_sm_is_tx_fifo_full(handheld_led_pio, handheld_led_sm))
        return;
    pio_sm_put(handheld_led_pio, handheld_led_sm, grb << 8);
    handheld_led_last = grb;
}

/* Car owner values from the telemetry STATE field.  Must equal
 * WIFI_CAR_MODE_MANUAL / WIFI_CAR_MODE_AUTO in subsystem1.h (this file
 * cannot include it; imu.c checks they match at compile time). */
#define HANDHELD_LED_CAR_MANUAL 1U
#define HANDHELD_LED_CAR_AUTO   2U

void handheld_led_status(unsigned int car_mode, unsigned int blink_cycle)
{
    if (car_mode == HANDHELD_LED_CAR_MANUAL)
        handheld_led_set(0U, 22U, 0U);      /* green: MANUAL */
    else if (car_mode == HANDHELD_LED_CAR_AUTO)
        handheld_led_set(0U, 0U, 22U);
    else if ((blink_cycle % 6U) < 3U)
        handheld_led_set(22U, 0U, 0U);
    else
        handheld_led_set(0U, 0U, 0U);
}

#endif
