#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "lwip/tcp.h"
#include "lwip/pbuf.h"
#include "lwip/netif.h"

#define WIFI_SSID "WIFI_NAME"
#define WIFI_PASSWORD "WIFI_PASS"
#define SERVER_PORT   8080

static volatile bool request_received = false;
static char last_request[128];

/* Called when the HTTP client sends data */
static err_t receive_callback(
    void *arg,
    struct tcp_pcb *client,
    struct pbuf *p,
    err_t err)
{
    (void)arg;

    if (p == NULL)
    {
        tcp_close(client);
        return ERR_OK;
    }

    if (err != ERR_OK)
    {
        pbuf_free(p);
        return err;
    }

    char request[128] = {0};

    u16_t length = pbuf_copy_partial(
        p, request, sizeof(request) - 1, 0
    );

    request[length] = '\0';

    /* Save the request for the main loop */
    if (!request_received)
    {
        memcpy(last_request, request, length + 1);
        request_received = true;
    }

    tcp_recved(client, p->tot_len);
    pbuf_free(p);

    const char response[] =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/plain\r\n"
        "Content-Length: 2\r\n"
        "Connection: close\r\n"
        "\r\n"
        "OK";

    if (tcp_write(client, response,
                  sizeof(response) - 1,
                  TCP_WRITE_FLAG_COPY) == ERR_OK)
    {
        tcp_output(client);
    }

    tcp_close(client);
    return ERR_OK;
}

/* Called when someone connects to the Pico */
static err_t accept_callback(
    void *arg,
    struct tcp_pcb *new_client,
    err_t err)
{
    (void)arg;

    if (err != ERR_OK || new_client == NULL)
    {
        return ERR_VAL;
    }

    tcp_recv(new_client, receive_callback);
    return ERR_OK;
}

int main(void)
{
    stdio_init_all();
    sleep_ms(3000);

    printf("[ROBOT] Starting HTTP receiver...\n");

    if (cyw43_arch_init_with_country(
            CYW43_COUNTRY_SINGAPORE) != 0)
    {
        printf("Wi-Fi initialisation failed\n");
        return 1;
    }

    cyw43_arch_enable_sta_mode();

    printf("Connecting to Wi-Fi...\n");

    int result = cyw43_arch_wifi_connect_timeout_ms(
        WIFI_SSID,
        WIFI_PASSWORD,
        CYW43_AUTH_WPA2_AES_PSK,
        30000
    );

    if (result != 0)
    {
        printf("Connection failed: %d\n", result);
        return 1;
    }

    printf("Wi-Fi connected!\n");

    /* Print the IP address assigned by the router */
    printf("Robot IP: %s\n",
           ip4addr_ntoa(netif_ip4_addr(netif_default)));

    cyw43_arch_lwip_begin();

    struct tcp_pcb *server = tcp_new();

    if (server == NULL)
    {
        cyw43_arch_lwip_end();
        printf("Cannot create TCP server\n");
        return 1;
    }

    if (tcp_bind(server, IP_ADDR_ANY, SERVER_PORT) != ERR_OK)
    {
        tcp_close(server);
        cyw43_arch_lwip_end();
        printf("Cannot bind TCP port\n");
        return 1;
    }

    struct tcp_pcb *listener = tcp_listen(server);

    if (listener == NULL)
    {
        cyw43_arch_lwip_end();
        printf("Cannot start listening\n");
        return 1;
    }

    tcp_accept(listener, accept_callback);

    cyw43_arch_lwip_end();

    printf("[ROBOT] HTTP server running on port 8080\n");

    while (true)
    {
        if (request_received)
        {
            printf("[ROBOT] Received:\n%s\n", last_request);
            request_received = false;
        }

        sleep_ms(100);
    }
}