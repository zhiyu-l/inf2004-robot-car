#include <stdio.h>
#include <stdbool.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "lwip/tcp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"

#define WIFI_SSID "WIFI_NAME"
#define WIFI_PASSWORD "WIFI_PASS"

// Replace with the IP printed by your robot Pico
#define ROBOT_IP "IP-ADDRESS"
#define ROBOT_PORT 8080

static volatile bool request_finished = false;
static volatile bool request_success = false;

/* Called if the TCP connection encounters an error */
static void error_callback(void *arg, err_t err)
{
    (void)arg;
    printf("[CONTROLLER] TCP error: %d\n", err);
    request_finished = true;
}

/* Called when the robot sends an HTTP response */
static err_t receive_callback(
    void *arg,
    struct tcp_pcb *pcb,
    struct pbuf *p,
    err_t err)
{
    (void)arg;

    if (p == NULL)
    {
        request_finished = true;
        tcp_close(pcb);
        return ERR_OK;
    }

    if (err != ERR_OK)
    {
        pbuf_free(p);
        return err;
    }

    char response[128];

    u16_t length = pbuf_copy_partial(
        p, response, sizeof(response) - 1, 0
    );

    response[length] = '\0';

    printf("[CONTROLLER] Response:\n%s\n", response);

    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);

    request_success = true;
    request_finished = true;

    tcp_close(pcb);

    return ERR_OK;
}

/* Called when Pico W #1 connects to Pico W #2 */
static err_t connected_callback(
    void *arg,
    struct tcp_pcb *pcb,
    err_t err)
{
    (void)arg;

    if (err != ERR_OK)
    {
        request_finished = true;
        return err;
    }

    printf("[CONTROLLER] Connected to robot!\n");

    const char request[] =
        "GET /control?move=FORWARD HTTP/1.1\r\n"
        "Host: robot\r\n"
        "Connection: close\r\n"
        "\r\n";

    tcp_recv(pcb, receive_callback);

    err_t result = tcp_write(
        pcb, request, sizeof(request) - 1,
        TCP_WRITE_FLAG_COPY
    );

    if (result != ERR_OK)
    {
        printf("Failed to send HTTP request\n");
        request_finished = true;
        tcp_abort(pcb);
        return ERR_ABRT;
    }

    err_t output_result = tcp_output(pcb);

    printf("[CONTROLLER] tcp_output result: %d\n", output_result);

    if (output_result != ERR_OK)
    {
        request_finished = true;
        tcp_abort(pcb);
        return ERR_ABRT;
    }

    printf("[CONTROLLER] Sent FORWARD command\n");

    return ERR_OK;
}

int main(void)
{
    stdio_init_all();
    sleep_ms(5000);

    printf("[CONTROLLER] Starting...\n");

    if (cyw43_arch_init_with_country(
            CYW43_COUNTRY_SINGAPORE) != 0)
    {
        printf("Wi-Fi initialisation failed\n");
        return 1;
    }

    cyw43_arch_enable_sta_mode();

    int result = cyw43_arch_wifi_connect_timeout_ms(
        WIFI_SSID,
        WIFI_PASSWORD,
        CYW43_AUTH_WPA2_AES_PSK,
        30000
    );

    if (result != 0)
    {
        printf("Wi-Fi connection failed: %d\n", result);
        return 1;
    }

    printf("[CONTROLLER] Wi-Fi connected!\n");

    ip_addr_t robot_address;

    if (!ipaddr_aton(ROBOT_IP, &robot_address))
    {
        printf("Invalid robot IP address\n");
        return 1;
    }

    cyw43_arch_lwip_begin();

    struct tcp_pcb *client = tcp_new();

    if (client == NULL)
    {
        cyw43_arch_lwip_end();
        printf("Cannot create TCP client\n");
        return 1;
    }

    tcp_err(client, error_callback);

    err_t connection_result = tcp_connect(
        client,
        &robot_address,
        ROBOT_PORT,
        connected_callback
    );

    if (connection_result != ERR_OK)
    {
        tcp_abort(client);
        cyw43_arch_lwip_end();
        printf("TCP connection failed: %d\n",
               connection_result);
        return 1;
    }

    cyw43_arch_lwip_end();

    absolute_time_t deadline = make_timeout_time_ms(15000);

    while (!request_finished &&
           !time_reached(deadline))
    {
        sleep_ms(10);
    }

    if (request_success)
    {
        printf("[CONTROLLER] HTTP test successful!\n");
    }
    else
    {
        printf("[CONTROLLER] No successful HTTP response\n");
        // The outstanding connection needs cleanup before
        // implementing repeated requests or retries.
    }

    while (true)
    {
        sleep_ms(1000);
    }
}