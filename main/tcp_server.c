/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
 *
 *   Copyright 2019 Wolfgang Christl
 *
 *   Licensed under the Apache License, Version 2.0 (the "License");
 *   you may not use this file except in compliance with the License.
 *   You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 *   Unless required by applicable law or agreed to in writing, software
 *   distributed under the License is distributed on an "AS IS" BASIS,
 *   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *   See the License for the specific language governing permissions and
 *   limitations under the License.
 *
 */

#include "esp_event.h"
#include "esp_log.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "tcp_server.h"

#define TCP_TAG "TCP_SERVER_SETUP"

int open_tcp_server(int port) {
    char addr_str[128];

    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(port);
    int addr_family = AF_INET;
    int ip_protocol = IPPROTO_IP;
    inet_ntoa_r(dest_addr.sin_addr, addr_str, sizeof(addr_str) - 1);

    int listen_sock = socket(addr_family, SOCK_STREAM, ip_protocol);
    if (listen_sock < 0) {
        ESP_LOGE(TCP_TAG, "Unable to create socket: %s", esp_err_to_name(errno));
        return ESP_FAIL;
    }
    int err = bind(listen_sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err != 0) {
        ESP_LOGE(TCP_TAG, "Socket unable to bind: %s", esp_err_to_name(errno));
        return ESP_FAIL;
    }
    err = listen(listen_sock, 1);
    if (err != 0) {
        ESP_LOGE(TCP_TAG, "Error occurred during listen: %s", esp_err_to_name(errno));
        return ESP_FAIL;
    }
    ESP_LOGI(TCP_TAG, "Opened TCP server on port %d", port);
    return listen_sock;
}

/**
 * Configure a newly accepted TCP client: non-blocking with keepalive. Without keepalive a peer that lost its Wi-Fi link
 * would occupy its socket until all retransmissions failed, or forever if there is nothing to send.
 *
 * @param client_socket Socket of the accepted client
 */
void db_tcp_prepare_client(const int client_socket) {
    const int enable = 1;
    const int idle = DB_TCP_KEEPALIVE_IDLE_S;
    const int interval = DB_TCP_KEEPALIVE_INTERVAL_S;
    const int count = DB_TCP_KEEPALIVE_COUNT;
    fcntl(client_socket, F_SETFL, O_NONBLOCK);
    if (setsockopt(client_socket, SOL_SOCKET, SO_KEEPALIVE, &enable, sizeof(enable)) != 0 ||
        setsockopt(client_socket, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle)) != 0 ||
        setsockopt(client_socket, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval)) != 0 ||
        setsockopt(client_socket, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count)) != 0) {
        ESP_LOGW(TCP_TAG, "Failed to enable keepalive for TCP client: errno %d", errno);
    }
}

/**
 * Close a TCP client that no longer answers. The connection is reset instead of closed gracefully (requires
 * CONFIG_LWIP_SO_LINGER). A graceful close would keep the connection in memory for minutes, waiting for a peer that is gone.
 *
 * @param client_socket Socket of the client
 */
void db_tcp_abort_client(const int client_socket) {
    const struct linger reset = {.l_onoff = 1, .l_linger = 0};
    if (setsockopt(client_socket, SOL_SOCKET, SO_LINGER, &reset, sizeof(reset)) != 0) {
        ESP_LOGW(TCP_TAG, "Failed to configure reset of TCP client: errno %d", errno);
    }
    close(client_socket);
}

void db_send_to_all_tcp_clients(const int tcp_clients[], uint8_t data[], uint data_length) {
    for (int i = 0; i < CONFIG_LWIP_MAX_ACTIVE_TCP; i++) {
        if (tcp_clients[i] > 0) {
            ESP_LOGD(TCP_TAG, "Sending %i bytes", data_length);
            int err = write(tcp_clients[i], data, data_length);
            if (err < 0) {
                ESP_LOGE(TCP_TAG, "Error occurred during sending: %d", errno);
            }
        }
    }

}