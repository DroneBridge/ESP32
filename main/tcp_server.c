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

/**
 * Create an IPv4 TCP listener on all local interfaces with a backlog of one.
 * The caller configures the listener for polling and owns the returned descriptor.
 *
 * @param[in] port Local TCP port in host byte order, from 0 to 65535. Zero requests an ephemeral port.
 * @return Listening socket descriptor on success, or ESP_FAIL if socket creation, binding or listening fails.
 */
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
 * Request nonblocking I/O and enable keepalive probes on an accepted connection.
 * The idle time, probe interval and retry count come from the DB_TCP_KEEPALIVE constants.
 * A keepalive configuration failure is logged and leaves the socket open with any settings already applied.
 *
 * @param[in] client_socket Connected socket descriptor returned by accept. The control task retains ownership.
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
 * Close an evicted TCP connection without waiting for outstanding data to drain.
 * Request zero-time linger so lwIP can reset the connection and discard unsent data. If setting
 * linger fails, log the failure and close the socket with its existing settings.
 *
 * @param[in] client_socket Open client descriptor consumed by this call. The caller must retire the slot.
 */
void db_tcp_abort_client(const int client_socket) {
    const struct linger reset = {.l_onoff = 1, .l_linger = 0};
    if (setsockopt(client_socket, SOL_SOCKET, SO_LINGER, &reset, sizeof(reset)) != 0) {
        ESP_LOGW(TCP_TAG, "Failed to configure reset of TCP client: errno %d", errno);
    }
    close(client_socket);
}

/**
 * Attempt one write to each active TCP client in slot order.
 * Skip unused slots and log write errors. Short writes and errors are not retried, and the
 * control task remains responsible for detecting disconnects and closing sockets.
 *
 * @param[in] tcp_clients Array of DB_MAX_TCP_CLIENTS descriptors. Nonpositive values mark unused slots.
 * @param[in] data Payload buffer borrowed for the duration of the writes.
 * @param[in] data_length Number of bytes available in data to write to each client.
 */
void db_send_to_all_tcp_clients(const int tcp_clients[], uint8_t data[], uint data_length) {
    for (int i = 0; i < DB_MAX_TCP_CLIENTS; i++) {
        if (tcp_clients[i] > 0) {
            ESP_LOGD(TCP_TAG, "Sending %i bytes", data_length);
            int err = write(tcp_clients[i], data, data_length);
            if (err < 0) {
                ESP_LOGE(TCP_TAG, "Error occurred during sending: %d", errno);
            }
        }
    }

}