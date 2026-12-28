#include <sys/cdefs.h>
/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
 *
 *   Copyright 2018 Wolfgang Christl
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
#include <sys/fcntl.h>
#include <sys/param.h>
#include <string.h>
#include <esp_task_wdt.h>
#include <esp_vfs_dev.h>
#include <lwip/inet.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <stdint-gcc.h>
#include <sys/types.h>
#include <lwip/netdb.h>
#include "esp_log.h"
#include "lwip/sockets.h"
#include "driver/uart.h"
#include "globals.h"
#include "msp_ltm_serial.h"
#include "db_protocol.h"
#include "tcp_server.h"
#include "db_esp32_control.h"
#include "db_link_guard.h"
#ifdef CONFIG_BT_ENABLED
#include "db_ble.h"
#endif
#include <db_parameters.h>
#include "main.h"
#include "db_serial.h"
#include "db_esp_now.h"
#include "db_espnow_mavlink_parser.h"

#define TAG "DB_CONTROL"

static uint16_t app_port_proxy = APP_PORT_PROXY;

udp_conn_list_t *udp_conn_list;
static int connected_tcp_clients[DB_MAX_TCP_CLIENTS];
int8_t num_connected_tcp_clients = 0;

/**
 * Opens non-blocking UDP socket used for WiFi to UART communication. Does also accept broadcast packets just in case.
 * @return returns socket file descriptor
 */
int db_open_serial_udp_socket() {
    struct sockaddr_in server_addr;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(APP_PORT_PROXY_UDP);
    int addr_family = AF_INET;
    int ip_protocol = IPPROTO_IP;
    char addr_str[128];
    inet_ntoa_r(server_addr.sin_addr, addr_str, sizeof(addr_str) - 1);

    int udp_socket = socket(addr_family, SOCK_DGRAM, ip_protocol);
    if (udp_socket < 0) {
        ESP_LOGE(TAG, "Unable to create socket for serial communication: errno %d", errno);
        return -1;
    }
    int broadcastEnable = 1;
    int err = setsockopt(udp_socket, SOL_SOCKET, SO_BROADCAST, &broadcastEnable, sizeof(broadcastEnable));
    if (err < 0) {
        ESP_LOGE(TAG, "Socket unable to set udp socket to accept broadcast messages: errno %d", errno);
    }
    err = bind(udp_socket, (struct sockaddr *) &server_addr, sizeof(server_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "Socket unable to bind to %i errno %d", APP_PORT_PROXY_UDP, errno);
    }
    fcntl(udp_socket, F_SETFL, O_NONBLOCK);
    ESP_LOGI(TAG, "Opened UDP socket on port %i", APP_PORT_PROXY_UDP);
    return udp_socket;
}

/**
 * Read the monotonic clock used to track client activity.
 * Use unsigned subtraction for elapsed times so comparisons survive a counter wrap.
 *
 * @return Whole milliseconds since boot, wrapping every 2^32 milliseconds (about 49.7 days).
 */
static uint32_t db_get_time_ms(void) {
    return (uint32_t) (esp_timer_get_time() / 1000);
}

/**
 * Opens non-blocking UDP socket used for internal DroneBridge telemetry. Socket shall only be opened when local ESP32
 * is in client mode. Socket is used to receive internal Wifi telemetry from the ESP32 access point we are connected to.
 * @return returns socket file descriptor
 */
int db_open_int_telemetry_udp_socket() {
    // Create a socket for sending to the multicast address
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create socket. Error %d", errno);
        return -1;
    }
    struct sockaddr_in saddr = {0};
    // Bind the socket to any address
    saddr.sin_family = PF_INET;
    saddr.sin_port = htons(DB_ESP32_INTERNAL_TELEMETRY_PORT);
    saddr.sin_addr.s_addr = htonl(INADDR_ANY);
    esp_err_t err = bind(sock, (struct sockaddr *) &saddr, sizeof(struct sockaddr_in));
    if (err < 0) {
        ESP_LOGE(TAG, "Failed to bind socket. Error %d", errno);
        return -1;
    }

    // Set the time-to-live of messages to 1 so they do not go past the local network
    int ttl = MULTICAST_TTL;
    if (setsockopt(sock, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl)) < 0) {
        ESP_LOGE(TAG, "Failed to set IP_MULTICAST_TTL. Error %d", errno);
        close(sock);
        return -1;
    }

    fcntl(sock, F_SETFL, O_NONBLOCK);

    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_STA) {
        // Configure for listening when in station mode
        struct ip_mreq imreq = {0};
        struct in_addr iaddr = {0};
        // Configure source interface
        imreq.imr_interface.s_addr = IPADDR_ANY;
        // Configure multicast address to listen to
        err = inet_aton(MULTICAST_IPV4_ADDR, &imreq.imr_multiaddr.s_addr);
        if (err != 1) {
            ESP_LOGE(TAG, "Configured IPV4 multicast address '%s' is invalid.", MULTICAST_IPV4_ADDR);
            // Errors in the return value have to be negative
            close(sock);
            return -1;
        }
        ESP_LOGI(TAG, "Configured internal Multicast address %s", inet_ntoa(imreq.imr_multiaddr.s_addr));
        if (!IP_MULTICAST(ntohl(imreq.imr_multiaddr.s_addr))) {
            ESP_LOGW(TAG,
                     "Configured IPV4 multicast address '%s' is not a valid multicast address. This will probably not work.",
                     MULTICAST_IPV4_ADDR);
        }

        err = setsockopt(sock, IPPROTO_IP, IP_MULTICAST_IF, &iaddr, sizeof(struct in_addr));
        if (err < 0) {
            ESP_LOGE(TAG, "Failed to set IP_MULTICAST_IF. Error %d", errno);
            close(sock);
            return -1;
        }

        err = setsockopt(sock, IPPROTO_IP, IP_ADD_MEMBERSHIP, &imreq, sizeof(struct ip_mreq));
        if (err < 0) {
            ESP_LOGE(TAG, "Failed to set IP_ADD_MEMBERSHIP. Error %d", errno);
            close(sock);
            return -1;
        }
    }
    ESP_LOGI(TAG, "Opened internal telemetry socket on port: %i", DB_ESP32_INTERNAL_TELEMETRY_PORT);
    return sock;
}

static portMUX_TYPE udp_lock = portMUX_INITIALIZER_UNLOCKED;

/**
 * Copy the initialized global UDP list while holding the client lock.
 * The caller can iterate over the copy after the lock is released. Registrations may change
 * during network I/O, so send results must be matched by ID.
 *
 * @param[out] snapshot Caller-owned storage for an independent copy. Only entries below size
 *                      are active. The socket descriptor is borrowed and must not be closed.
 */
void db_udp_snapshot(udp_conn_list_t *snapshot) {
    portENTER_CRITICAL(&udp_lock);
    *snapshot = *udp_conn_list;
    portEXIT_CRITICAL(&udp_lock);
}

/**
 * Forget all active UDP registrations under the client lock.
 * Keep the socket open and preserve the ID counter so pending sends cannot affect new registrations.
 * The caller clears any saved endpoint in NVS separately. Previously copied snapshots remain valid.
 */
void db_udp_clear(void) {
    portENTER_CRITICAL(&udp_lock);
    udp_conn_list->size = 0;
    portEXIT_CRITICAL(&udp_lock);
}

/**
 * Forward one datagram to each client in a snapshot of the current UDP list.
 * Skip transmission if the socket is unavailable. Send outside the lock and record each result
 * against the original registration. Repeated failures can remove that registration.
 *
 * @param[in] data Readable payload buffer that remains valid until all send attempts finish.
 * @param[in] data_length Number of bytes to send from data to each endpoint.
 */
void db_send_to_all_udp_clients(const uint8_t *data, uint data_length) {
    if (!udp_conn_list) return;
    udp_conn_list_t snapshot;
    db_udp_snapshot(&snapshot);
    if (snapshot.udp_socket < 0) return;
    for (int i = 0; i < snapshot.size; ++i) {
        struct db_udp_client_t *client = &snapshot.db_udp_clients[i];
        int sent = sendto(snapshot.udp_socket, data, data_length, 0,
                          (struct sockaddr *)&client->udp_client, sizeof(client->udp_client));
        int err = errno;
        bool success = sent == data_length;
        portENTER_CRITICAL(&udp_lock);
        bool removed = db_udp_record_send(udp_conn_list, client->id, success);
        portEXIT_CRITICAL(&udp_lock);
        if (!success) {
            ESP_LOGW(TAG, "UDP send to %s failed (errno %d)%s", inet_ntoa(client->udp_client.sin_addr),
                     err, removed ? ", removing unreachable client" : "");
        }
    }
}

/**
 * Adds a payload to be sent via ESP-NOW to the ESP-NOW queue (where the esp-now task will pick it up, encrypt, package
 * and finally send it over the air)
 *
 * @param data Pointer to the payload buffer
 * @param data_length Length of the payload data. Must not be bigger than DB_ESPNOW_PAYLOAD_MAXSIZE - fails otherwise
 */
void db_send_to_all_espnow(uint8_t data[], const uint16_t *data_length) {
    db_espnow_queue_event_t evt;
    evt.data = malloc(*data_length);
    memcpy(evt.data, data, *data_length);
    evt.data_len = *data_length;
    evt.packet_type = DB_ESP_NOW_PACKET_TYPE_DATA;
    if (xQueueSend(db_espnow_send_queue, &evt, ESPNOW_MAXDELAY) != pdTRUE) {
        ESP_LOGW(TAG, "Send to db_espnow_send_queue queue fail");
        free(evt.data);
    } else {
        // all good
    }
}

/**
 * Main call for sending anything over the air.
 * Send to all connected TCP & UDP clients or broadcast via ESP-NOW depending on the mode (DB_WIFI_MODE) we are currently in.
 * Typically called by a function that read from UART.
 *
 * When in ESP-NOW mode the packets will be split if they are bigger than DB_ESPNOW_PAYLOAD_MAXSIZE.
 *
 * @param tcp_clients Array of socket IDs for the TCP clients
 * @param udp_conn Structure handling the UDP connection
 * @param data payload to send
 * @param data_length Length of payload to send
 */
void db_send_to_all_clients(int tcp_clients[], udp_conn_list_t *n_udp_conn_list, uint8_t data[], uint16_t data_length) {
    db_ble_queue_event_t bleData;
    switch (DB_PARAM_RADIO_MODE) {
        case DB_WIFI_MODE_ESPNOW_AIR:
        case DB_WIFI_MODE_ESPNOW_GND:
            // ESP-NOW mode
            if (data_length > DB_ESPNOW_PAYLOAD_MAXSIZE) {
                // Data not properly sized, split into multiple packets
                uint16_t sent_bytes = 0;
                uint16_t next_chunk_len = 0;
                do {
                    next_chunk_len = data_length - sent_bytes;
                    if (next_chunk_len > DB_ESPNOW_PAYLOAD_MAXSIZE) {
                        next_chunk_len = DB_ESPNOW_PAYLOAD_MAXSIZE;
                    }
                    db_send_to_all_espnow(&data[sent_bytes], &next_chunk_len);
                    sent_bytes += next_chunk_len;
                } while (sent_bytes < data_length);
            } else {
                // Packet is properly sized - send to ESP-NOW outbound queue
                db_send_to_all_espnow(data, &data_length);
            }
            break;

        case DB_BLUETOOTH_MODE:
#ifdef CONFIG_BT_ENABLED
            bleData.data = malloc(data_length);
            bleData.data_len = data_length;
            memcpy(bleData.data, data, bleData.data_len);
            if (xQueueSend(db_uart_read_queue_ble, &bleData, portMAX_DELAY) != pdPASS) {
                ESP_LOGE(TAG, "Failed to send BLE data to queue");
                free(bleData.data);
            }
#endif
            break;

        default:
            // Other modes (WiFi Modes using TCP/UDP)
            db_send_to_all_tcp_clients(tcp_clients, data, data_length);
            db_send_to_all_udp_clients(data, data_length);
            break;
    }
}

/**
 * New function to replace the legacy db_send_to_all_clients(). No need to pass tcp & udp clients
 * Sends the message to all connected clients using the radio (WiFi, ESP-NOW or BLE) link.
 * @param data
 * @param data_length
 */
void db_send_to_all_radio_clients(uint8_t data[], uint16_t data_length) {
#ifdef CONFIG_BT_ENABLED
    db_ble_queue_event_t bleData;
#endif
    switch (DB_PARAM_RADIO_MODE) {
        case DB_WIFI_MODE_ESPNOW_AIR:
        case DB_WIFI_MODE_ESPNOW_GND:
            // ESP-NOW mode
            if (data_length > DB_ESPNOW_PAYLOAD_MAXSIZE) {
                // Data not properly sized, split into multiple packets
                uint16_t sent_bytes = 0;
                uint16_t next_chunk_len = 0;
                do {
                    next_chunk_len = data_length - sent_bytes;
                    if (next_chunk_len > DB_ESPNOW_PAYLOAD_MAXSIZE) {
                        next_chunk_len = DB_ESPNOW_PAYLOAD_MAXSIZE;
                    }
                    db_send_to_all_espnow(&data[sent_bytes], &next_chunk_len);
                    sent_bytes += next_chunk_len;
                } while (sent_bytes < data_length);
            } else {
                // Packet is properly sized - send to ESP-NOW outbound queue
                db_send_to_all_espnow(data, &data_length);
            }
            break;
        case DB_BLUETOOTH_MODE:
#ifdef CONFIG_BT_ENABLED
            bleData.data = malloc(data_length);
            bleData.data_len = data_length;
            memcpy(bleData.data, data, bleData.data_len);
            if (xQueueSend(db_uart_read_queue_ble, &bleData, portMAX_DELAY) != pdPASS) {
                ESP_LOGE(TAG, "Failed to send BLE data to queue");
                free(bleData.data);
            }
#endif
            break;

        default:
            // Other modes (WiFi Modes using TCP/UDP)
            db_send_to_all_tcp_clients(connected_tcp_clients, data, data_length);
            db_send_to_all_udp_clients(data, data_length);
            break;
    }
}

/**
 * Accept at most one TCP connection and initialize its parser and receive timer.
 * When all slots are occupied, replace only the longest-silent peer past the eviction threshold.
 * Silence measures incoming application data, so a receive-only peer can qualify. Close the new
 * socket if no peer qualifies. All three arrays must contain DB_MAX_TCP_CLIENTS entries.
 *
 * @param[in] tcp_master_socket Listening socket owned by the control task.
 * @param[in,out] tcp_clients Socket descriptors indexed by slot. Nonpositive values indicate free slots.
 * @param[in,out] tcp_parsers MAVLink parser state per slot. The accepted client's state is cleared.
 * @param[in,out] tcp_last_rx_ms Last reception time per slot in milliseconds since boot. A new
 *                                connection starts with the acceptance time until it sends data.
 */
void handle_tcp_master(const int tcp_master_socket, int tcp_clients[], db_mavlink_parser_t tcp_parsers[],
                       uint32_t tcp_last_rx_ms[]) {
    struct sockaddr_in6 source_addr; // Large enough for both IPv4 or IPv6
    uint32_t addr_len = sizeof(source_addr);
    int new_tcp_client = accept(tcp_master_socket, (struct sockaddr *) &source_addr, &addr_len);
    if (new_tcp_client > 0) {
        const uint32_t now_ms = db_get_time_ms();
        int slot = -1;
        for (int i = 0; i < DB_MAX_TCP_CLIENTS && slot < 0; i++) {
            if (tcp_clients[i] <= 0) slot = i;
        }
        if (slot < 0) {
            // All slots taken: replace the client that is silent for the longest time, it most likely lost its link
            uint8_t evictable[DB_MAX_TCP_CLIENTS];
            memset(evictable, 1, sizeof(evictable));
            slot = db_longest_silent_client(tcp_last_rx_ms, evictable, DB_MAX_TCP_CLIENTS, now_ms);
            if (slot < 0) {
                ESP_LOGW(TAG, "TCP: Could not accept connection. Too many active clients connected.");
                close(new_tcp_client);  // must be closed, otherwise the socket is lost until reboot
                return;
            }
            ESP_LOGW(TAG, "TCP: Replacing client %i - silent for %lu ms", slot,
                     (unsigned long) db_client_silence_ms(tcp_last_rx_ms[slot], now_ms));
            db_tcp_abort_client(tcp_clients[slot]);
            num_connected_tcp_clients--;
        }
        tcp_clients[slot] = new_tcp_client;
        tcp_last_rx_ms[slot] = now_ms;
        memset(&tcp_parsers[slot], 0, sizeof(tcp_parsers[slot]));
        db_tcp_prepare_client(new_tcp_client);
        char addr_str[128];
        inet_ntoa_r(((struct sockaddr_in *) &source_addr)->sin_addr, addr_str, sizeof(addr_str) - 1);
        ESP_LOGI(TAG, "TCP: New client connected: %s", addr_str);
        num_connected_tcp_clients++;
    }
}

/**
 *  Init/Create structure containing all UDP connection information
 * @return Structure containing all UDP connection information
 */
udp_conn_list_t *udp_client_list_create() {
    udp_conn_list_t *n_udp_conn_list = malloc(sizeof(udp_conn_list_t)); // Allocate memory for the list
    if (n_udp_conn_list == NULL) { // Check if the allocation failed
        return NULL; // Return NULL to indicate an error
    }
    memset(n_udp_conn_list, 0, sizeof(udp_conn_list_t));
    n_udp_conn_list->size = 0; // Initialize the size to 0
    n_udp_conn_list->udp_socket = -1; // Mark the socket invalid until the control task opens it
    return n_udp_conn_list; // Return the pointer to the list
}

/**
 *  Destroy structure containing all UDP connection information
 * @param n_udp_conn_list Structure containing all UDP connection information
 */
void udp_client_list_destroy(udp_conn_list_t *n_udp_conn_list) {
    if (n_udp_conn_list == NULL) { // Check if the list is NULL
        return; // Do nothing
    }
    free(n_udp_conn_list); // Free the list
}

/**
 * Register a UDP telemetry destination or refresh its last receive time.
 * Serialize list changes with the Wi-Fi and HTTP tasks. After releasing the lock, persist a
 * successful save request in the single NVS slot, replacing any previously saved destination.
 *
 * @param[in,out] n_udp_conn_list Initialized destination list. A NULL pointer causes immediate failure.
 * @param[in] new_db_udp_client IPv4 endpoint with port in network byte order. Set learned for incoming
 *                              packets, supply a MAC for AP clients, or use a zero MAC for manual entries.
 * @param[in] save_to_nvm True to persist a manually configured endpoint across restarts.
 * @return True for an accepted registration, promotion, or explicit save. False for a missing list,
 *         a receive-time refresh, an unchanged duplicate, or lack of an eligible slot.
 */
bool
add_to_known_udp_clients(udp_conn_list_t *n_udp_conn_list, struct db_udp_client_t new_db_udp_client, bool save_to_nvm) {
    if (n_udp_conn_list == NULL) { // Check if the list is NULL
        return false; // Do nothing
    }
    portENTER_CRITICAL(&udp_lock);
    bool registered = db_udp_register(n_udp_conn_list, new_db_udp_client, db_get_time_ms(), save_to_nvm);
    portEXIT_CRITICAL(&udp_lock);
    if (!registered) return false;
    // some logging
    char ip_port_string[INET_ADDRSTRLEN + 10];
    char ip_string[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &(new_db_udp_client.udp_client.sin_addr), ip_string, INET_ADDRSTRLEN);
    sprintf(ip_port_string, "%s:%d", ip_string, htons (new_db_udp_client.udp_client.sin_port));
    ESP_LOGI(TAG, "Added %s to udp client distribution list - save to NVM: %i", ip_port_string, save_to_nvm);
    // save to memory
    if (save_to_nvm) {
        save_udp_client_to_nvm(&new_db_udp_client, false);
    } else {
        // do not save to NVM
    }
    return true;
}

/**
 * Handle an AP station disconnect by removing its UDP registration under the client lock.
 * A send already in progress may still use its snapshot, but its result cannot affect a new client.
 *
 * @param[in,out] n_udp_conn_list List to update. A NULL list is ignored.
 * @param[in] new_db_udp_client Departing station record. Only its nonzero six-byte MAC is read.
 * @return True if a registration was removed, false if the list was missing or no station matched.
 */
bool remove_from_known_udp_clients(udp_conn_list_t *n_udp_conn_list, struct db_udp_client_t new_db_udp_client) {
    if (n_udp_conn_list == NULL) { // Check if the list is NULL
        return false; // Do nothing
    }
    portENTER_CRITICAL(&udp_lock);
    bool removed = db_udp_disconnect(n_udp_conn_list, new_db_udp_client.mac);
    portEXIT_CRITICAL(&udp_lock);
    return removed;
}

/**
 * Reads serial (UART/USB/JTAG) transparently or parsing MAVLink/MSP/LTM protocol.
 * Then sends read data to all connected clients via TCP/UDP or ESP-NOW.
 * Non-Blocking function
 *
 * @param tcp_clients Array of connected TCP client sockets
 * @param transparent_buff_pos Counter variable for total read UART bytes
 * @param msp_ltm_buff_pos Pointer position/data length of destination-buffer for read MSP messages
 * @param msp_message_buffer Destination-buffer for read MSP messages
 * @param serial_buffer Destination-buffer for the serial data
 * @param db_msp_ltm_port Pointer to structure containing MSP/LTM parser information
 */
void read_process_serial_link(int *tcp_clients, uint *transparent_buff_pos, uint *msp_ltm_buff_pos,
                              uint8_t *msp_message_buffer,
                              uint8_t *serial_buffer, msp_ltm_port_t *db_msp_ltm_port) {
    switch (DB_PARAM_SERIAL_PROTO) {
        case 0:
        case 2:
        case DB_SERIAL_PROTOCOL_MSPLTM:
            db_parse_msp_ltm(tcp_clients, udp_conn_list, msp_message_buffer, msp_ltm_buff_pos, db_msp_ltm_port);
            break;
        case 3:
        case DB_SERIAL_PROTOCOL_MAVLINK:
            db_read_serial_parse_mavlink(tcp_clients, udp_conn_list, msp_message_buffer, transparent_buff_pos);
            break;
        case DB_SERIAL_PROTOCOL_TRANSPARENT:
        default:
            db_read_serial_parse_transparent(tcp_clients, udp_conn_list, serial_buffer, transparent_buff_pos);
            break;
    }
}

/**
 * Thread that manages all incoming and outgoing ESP-NOW and serial (UART) connections.
 * Called only when ESP-NOW mode is selected
 */
_Noreturn void control_module_esp_now() {
    ESP_LOGI(TAG, "Starting control module (ESP-NOW)");
    esp_err_t serial_socket = ESP_FAIL;
    // open serial socket for comms with FC or GCS
    serial_socket = open_serial_socket();
    if (serial_socket == ESP_FAIL) {
        ESP_LOGE(TAG, "UART socket not opened. Aborting start of control module.");
        vTaskDelete(NULL);
    } else {
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
        db_jtag_serial_info_print();
#endif
    }

    uint transparent_buff_pos = 0;
    uint msp_ltm_buff_pos = 0;
    uint8_t msp_message_buffer[UART_BUF_SIZE];
    uint8_t serial_buffer[DB_SERIAL_PACK_SIZE_MAX];
    msp_ltm_port_t db_msp_ltm_port;
    db_espnow_mavlink_parser_table_t espnow_parser_table;
    db_espnow_mavlink_parser_table_init(&espnow_parser_table);
    db_espnow_uart_queue_event_t db_espnow_uart_evt;
    uint delay_timer_cnt = 0;

    ESP_LOGI(TAG, "Started control module (ESP-NOW)");
    while (1) {
        // read UART (and split into packets & process MAVLink if desired); send to ESP-NOW queue to be processed by esp-now task
        read_process_serial_link(NULL, &transparent_buff_pos, &msp_ltm_buff_pos, msp_message_buffer, serial_buffer,
                                 &db_msp_ltm_port);
        // read queue that was filled by esp-now task to check for data that needs to be sent via serial link
        if (db_uart_write_queue != NULL && xQueueReceive(db_uart_write_queue, &db_espnow_uart_evt, 1) == pdTRUE) {
            if (DB_PARAM_SERIAL_PROTO == DB_SERIAL_PROTOCOL_MAVLINK) {
                // Parse, so we can listen in and react to certain messages - function will send parsed messages to serial link.
                // We can not write to serial first since we might inject packets and do not know when to do so to not "destroy" an existing packet
                bool sequence_gap = false;
                db_mavlink_parser_t *espnow_parser = db_espnow_mavlink_parser_table_select(
                        &espnow_parser_table,
                        db_espnow_uart_evt.source_mac,
                        db_espnow_uart_evt.seq_num,
                        /* GND internal telemetry consumes GND sequence numbers
                         * without entering this queue. AIR currently emits only
                         * data packets, so its sequence is a complete byte stream. */
                        db_espnow_uart_evt.origin == DB_ESPNOW_ORIGIN_AIR,
                        &sequence_gap);
                if (espnow_parser == NULL) {
                    ESP_LOGW(TAG, "No MAVLink parser available for ESP-NOW source");
                } else {
                    if (sequence_gap) {
                        ESP_LOGW(TAG, "ESP-NOW sequence gap from source %02x:%02x:%02x:%02x:%02x:%02x; resetting MAVLink parser",
                                 db_espnow_uart_evt.source_mac[0], db_espnow_uart_evt.source_mac[1],
                                 db_espnow_uart_evt.source_mac[2], db_espnow_uart_evt.source_mac[3],
                                 db_espnow_uart_evt.source_mac[4], db_espnow_uart_evt.source_mac[5]);
                    }
                    db_parse_mavlink_from_radio(NULL, NULL, db_espnow_uart_evt.data, db_espnow_uart_evt.data_len,
                                                 espnow_parser,
                                                 DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_AIR ||
                                                 db_espnow_uart_evt.origin != DB_ESPNOW_ORIGIN_AIR);
                }
            } else {
                // no parsing with any other protocol - transparent here - just pass through
                write_to_serial(db_espnow_uart_evt.data, db_espnow_uart_evt.data_len);
            }
            free(db_espnow_uart_evt.data);
        } else {
            if (db_uart_write_queue == NULL) ESP_LOGE(TAG, "db_uart_write_queue is NULL!");
            // no new data available to be sent via serial link do nothing
        }
        if (delay_timer_cnt == 5000) {
            /* all actions are non-blocking so allow some delay so that the IDLE task of FreeRTOS and the watchdog can run
            read: https://esp32developer.com/programming-in-c-c/tasks/tasks-vs-co-routines for reference */
            vTaskDelay(10 / portTICK_PERIOD_MS);
            delay_timer_cnt = 0;
        } else {
            delay_timer_cnt++;
        }
    }
    vTaskDelete(NULL);
}

/**
 * Sends DroneBridge internal telemetry to tell every connected WiFi station how well we receive their data (rssi).
 * Uses UDP multicast message. Format: [NUM_Entries - (MAC + RSSI) - (MAC + RSSI) - ...]
 * Internal telemetry uses DB_ESP32_INTERNAL_TELEMETRY_PORT port
 *
 * @param sta_list
 */
void db_send_internal_telemetry_to_stations(int tel_sock, wifi_sta_list_t *sta_list, udp_conn_list_t *udp_conns) {
    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_AP_LR && udp_conns->size > 0 && sta_list->num > 0) {
        char addr_buf[32] = {0};
        struct addrinfo hints = {
                .ai_flags = AI_PASSIVE,
                .ai_socktype = SOCK_DGRAM,
        };
        struct addrinfo *res;

        // Send an IPv4 multicast packet
        hints.ai_family = AF_INET; // For an IPv4 socket
        int err = getaddrinfo(MULTICAST_IPV4_ADDR, NULL, &hints, &res);
        if (err < 0) {
            ESP_LOGE(TAG, "getaddrinfo() failed for IPV4 destination address. error: %d", err);
            return;
        }
        if (res == 0) {
            ESP_LOGE(TAG, "getaddrinfo() did not return any addresses");
            return;
        }
        ((struct sockaddr_in *) res->ai_addr)->sin_port = htons(DB_ESP32_INTERNAL_TELEMETRY_PORT);
        inet_ntoa_r(((struct sockaddr_in *) res->ai_addr)->sin_addr, addr_buf, sizeof(addr_buf) - 1);
        static uint8_t buffer[1280] = {0};
        uint16_t buffer_pos = 1;    // we start at 1 since we want to put the count in position 0
        uint8_t already_sent = 0;
        for (int i = 0; i < sta_list->num; i++) {
            if ((buffer_pos + 7) < 1280) {
                memcpy(&buffer[buffer_pos], sta_list->sta[i].mac, 6);
                buffer_pos += 6;
                buffer[buffer_pos] = sta_list->sta[i].rssi;
                buffer_pos++;
            } else {
                // packet would get too long. Sent this chunk already
                buffer[0] = (uint8_t) i;    // first byte shall be the number of entries in the packet
                sendto(tel_sock, buffer, buffer_pos, 0, res->ai_addr, res->ai_addrlen);
                already_sent += i;
                buffer_pos = 1;
            }
        }
        buffer[0] = (uint8_t) sta_list->num - already_sent;
        err = sendto(tel_sock, buffer, buffer_pos + 1, 0, res->ai_addr, res->ai_addrlen);
        freeaddrinfo(res);
        if (err < 0) {
            ESP_LOGE(TAG, "Internal telemetry sendto failed. errno: %d", errno);
            return;
        }
    } else {
        // in other modes we cannot do that. ESP-NOW uses a different function and way of telling
    }
}

/**
 * Receive and process internal telemetry (ESP32 AP to ESP32 Station) sent by ESP32 LR access point.
 * Matches with db_send_internal_telemetry_to_stations()
 * Sets station_rssi_ap based on the received value
 * Packet format: [NUM_Entries, (MAC + RSSI), (MAC + RSSI), (MAC + RSSI), ...]
 *
 * @param tel_sock Socket listening for internal telemetry
 */
void handle_internal_telemetry(int tel_sock, uint8_t *udp_buffer, socklen_t *sock_len, struct sockaddr_in *udp_client) {
    if (tel_sock > 0) {
        ssize_t recv_length = recvfrom(tel_sock, udp_buffer, UDP_BUF_SIZE, 0,
                                       (struct sockaddr *) udp_client, sock_len);
        if (recv_length > 0) {
            ESP_LOGD(TAG, "Got internal telem. frame containing %i entries", udp_buffer[0]);
            for (int i = 1; i < (udp_buffer[0] * 7); i += 7) {
                if (memcmp(LOCAL_MAC_ADDRESS, &udp_buffer[i], ESP_NOW_ETH_ALEN) == 0) {
                    // found us in the list (this local ESP32 AIR unit) -> update internal telemetry buffer,
                    // so it gets sent with next Mavlink RADIO STATUS in case MAVLink radio status is enabled
                    db_esp_signal_quality.gnd_rssi = (int8_t) udp_buffer[i + 6];
                    ESP_LOGD(TAG, "AP receives our packets with RSSI: %i", db_esp_signal_quality.gnd_rssi);
                    break;
                } else {
                    // keep on looking for our MAC
                }
            }
        } else {/* received nothing - socket is non-blocking */}
    } else {/* socket failed to init or was never inited */}
}

/**
 * Run the Wi-Fi control task for the lifetime of the serial bridge.
 * Poll the listener and connected sockets, update receive times, learn UDP destinations, and
 * forward traffic between the network and serial interface. TCP parser state belongs to this task.
 * The shared UDP list must be initialized before startup. This task never returns.
 */
_Noreturn void control_module_udp_tcp() {
    ESP_LOGI(TAG, "Starting control module (Wi-Fi)");
    esp_err_t serial_socket_status = open_serial_socket();
    if (serial_socket_status == ESP_FAIL) {
        ESP_LOGE(TAG, "JTAG serial socket not opened. Aborting start of control module.");
        vTaskDelete(NULL);
    } else {
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
        db_jtag_serial_info_print();
#endif
    }

    int tcp_master_socket = open_tcp_server(app_port_proxy);
    if (tcp_master_socket == ESP_FAIL) {
        ESP_LOGE(TAG, "TCP master socket failed to open. Aborting start of control module.");
        vTaskDelete(NULL);
    }
    fcntl(tcp_master_socket, F_SETFL, O_NONBLOCK);
    for (int i = 0; i < DB_MAX_TCP_CLIENTS; i++) {
        connected_tcp_clients[i] = -1;
    }

    int udp_fd = db_open_serial_udp_socket();
    portENTER_CRITICAL(&udp_lock);
    udp_conn_list->udp_socket = udp_fd;
    portEXIT_CRITICAL(&udp_lock);
    int db_internal_telem_udp_sock = -1;
    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_AP_LR || DB_PARAM_RADIO_MODE == DB_WIFI_MODE_STA) {
        db_internal_telem_udp_sock = db_open_int_telemetry_udp_socket();
    } else {
        // other Wi-Fi modes do not need this. Only Wi-Fi stations will receive if connected to LR access point.
        // ESP-NOW uses different sockets/systems
    }
    uint8_t udp_buffer[UDP_BUF_SIZE];
    struct db_udp_client_t new_db_udp_client = {0};
    socklen_t udp_socklen = sizeof(new_db_udp_client.udp_client);

    uint transparent_buff_pos = 0;
    uint msp_ltm_buff_pos = 0;
    uint8_t tcp_client_buffer[TCP_BUFF_SIZ];
    memset(tcp_client_buffer, 0, TCP_BUFF_SIZ);
    uint8_t msp_message_buffer[UART_BUF_SIZE];
    uint8_t serial_buffer[DB_SERIAL_PACK_SIZE_MAX];
    msp_ltm_port_t db_msp_ltm_port;
    db_mavlink_parser_t tcp_parsers[DB_MAX_TCP_CLIENTS] = {0};
    uint32_t tcp_last_rx_ms[DB_MAX_TCP_CLIENTS] = {0};
    db_mavlink_parser_t udp_parser = {0};
    int delay_timer_cnt = 0;

    ESP_LOGI(TAG, "Started control module (Wi-Fi)");
    while (1) {
        // Read incoming wireless data (Wi-Fi)
        // Wi-Fi based modes that use TCP and UDP communication
        bool data_processed = false;
        uint32_t prev_serial_count = serial_total_byte_count;
        int8_t prev_tcp_clients = num_connected_tcp_clients;

        handle_tcp_master(tcp_master_socket, connected_tcp_clients, tcp_parsers, tcp_last_rx_ms);
        if (num_connected_tcp_clients != prev_tcp_clients) data_processed = true;
        for (int i = 0; i < DB_MAX_TCP_CLIENTS; i++) {  // handle TCP clients
            if (connected_tcp_clients[i] > 0) {
                ssize_t recv_length = recv(connected_tcp_clients[i], tcp_client_buffer, TCP_BUFF_SIZ, 0);
                if (recv_length > 0) {
                    data_processed = true;
                    tcp_last_rx_ms[i] = db_get_time_ms();
                    if (DB_PARAM_SERIAL_PROTO == DB_SERIAL_PROTOCOL_MAVLINK) {
                        // Parse, so we can listen in and react to certain messages - function will send parsed messages to serial link.
                        // We can not write to serial first since we might inject packets and do not know when to do so to not "destroy" an existign packet
                        db_parse_mavlink_from_radio(connected_tcp_clients, udp_conn_list, tcp_client_buffer, recv_length,
                                                     &tcp_parsers[i], true);
                    } else {
                        // no parsing with any other protocol - transparent here
                        write_to_serial(tcp_client_buffer, recv_length);
                    }
                } else if (recv_length == 0) {
                    shutdown(connected_tcp_clients[i], 0);
                    close(connected_tcp_clients[i]);
                    connected_tcp_clients[i] = -1;
                    memset(&tcp_parsers[i], 0, sizeof(tcp_parsers[i]));
                    ESP_LOGI(TAG, "TCP client disconnected");
                    num_connected_tcp_clients--;
                } else if (errno != EAGAIN && errno != EWOULDBLOCK) {
                    ESP_LOGE(TAG, "Error receiving from TCP client %i (fd: %i): %d", i, connected_tcp_clients[i], errno);
                    shutdown(connected_tcp_clients[i], 0);
                    close(connected_tcp_clients[i]);
                    num_connected_tcp_clients--;
                    connected_tcp_clients[i] = -1;
                    memset(&tcp_parsers[i], 0, sizeof(tcp_parsers[i]));
                }
            }
        }
        // handle incoming UDP data on main port 14550 - Read UDP and forward to UART
        ssize_t recv_length = recvfrom(udp_conn_list->udp_socket, udp_buffer, UDP_BUF_SIZE, 0,
                                       (struct sockaddr *) &new_db_udp_client.udp_client, &udp_socklen);
        if (recv_length > 0) {
            data_processed = true;
            if (DB_PARAM_SERIAL_PROTO == DB_SERIAL_PROTOCOL_MAVLINK) {
                // Parse, so we can listen in and react to certain messages - function will send parsed messages to serial link.
                // We can not write to serial first since we might inject packets and do not know when to do so to not "destroy" an existing packet
                fmav_status_reset_rx(&udp_parser.status);
                db_parse_mavlink_from_radio(connected_tcp_clients, udp_conn_list, udp_buffer, recv_length,
                                             &udp_parser, true);
            } else {
                // no parsing with any other protocol - transparent here
                write_to_serial(udp_buffer, recv_length);
            }
            // all devices that send us UDP data will be added to the list of UDP receivers
            // Allows to register new app on different port. Used e.g. for UDP conn setup in sta-mode.
            // UDP is connectionless, and we cannot determine if the client is still existing. Once the list is full, the
            // client added this way that is silent for the longest time gets replaced.
            // In AP-Mode the devices can be removed based on the IP/MAC address
            new_db_udp_client.learned = 1;
            add_to_known_udp_clients(udp_conn_list, new_db_udp_client, false);
        } else {
            // received nothing, keep on going
        }
        if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_STA) {
            handle_internal_telemetry(db_internal_telem_udp_sock, udp_buffer, &udp_socklen,
                                      &new_db_udp_client.udp_client);
        } else {
            // internal telemetry only received when in STA mode. Coming from the ESP32 AP. Nothing to do here
        }

        // Second check for incoming UART data and send it to TCP/UDP
        read_process_serial_link(connected_tcp_clients, &transparent_buff_pos, &msp_ltm_buff_pos, msp_message_buffer,
                                 serial_buffer,
                                 &db_msp_ltm_port);
        if (serial_total_byte_count != prev_serial_count) data_processed = true;

        if (serial_total_byte_count != prev_serial_count) data_processed = true;

        if (delay_timer_cnt >= 6000) {
            // all actions are non-blocking so allow some delay so that the IDLE task of FreeRTOS and the watchdog can run
            // read: https://esp32developer.com/programming-in-c-c/tasks/tasks-vs-co-routines for reference
            vTaskDelay(10 / portTICK_PERIOD_MS);
            delay_timer_cnt = 0;
            // Use the opportunity to get some regular status information like rssi and send them via internal telemetry
            if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_STA) {
                // update rssi variable - set to -127 when not available
                if (esp_wifi_sta_get_rssi((int *) &db_esp_signal_quality.air_rssi) != ESP_OK) {
                    db_esp_signal_quality.air_rssi = -127;
                } else {/* all good */}
            } else if (!DB_RADIO_IS_OFF &&
                       (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_AP || DB_PARAM_RADIO_MODE == DB_WIFI_MODE_AP_LR)) {
                ESP_ERROR_CHECK_WITHOUT_ABORT(
                        esp_wifi_ap_get_sta_list(&wifi_sta_list)); // update list of connected stations
                db_send_internal_telemetry_to_stations(db_internal_telem_udp_sock, &wifi_sta_list, udp_conn_list);
            } else {
                // no way of getting RSSI here. Do nothing
            }
//            size_t free_dram = heap_caps_get_free_size(MALLOC_CAP_8BIT);
//            size_t lowmark_dram = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
//            ESP_LOGI(TAG, "Free heap: %i, low mark: %i", free_dram, lowmark_dram);
        } else {
            delay_timer_cnt++;
        }

        if (!data_processed) {
            vTaskDelay(pdMS_TO_TICKS(1));   // Add a delay of 1 ms since we did not read anything in the last cycle
        }
    }
    vTaskDelete(NULL);
}

#ifdef CONFIG_BT_ENABLED

_Noreturn void control_module_ble() {
    ESP_LOGI(TAG, "Starting control module (Bluetooth)");

    /* Initialize error code as failed, because UART is not initialized*/
    esp_err_t serial_socket = ESP_FAIL;

    /* open serial socket for comms with FC or GCS */
    serial_socket = open_serial_socket();
    if (serial_socket == ESP_FAIL) {
        ESP_LOGE(TAG, "UART socket not opened. Aborting start of control module.");
        vTaskDelete(NULL);
    }
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
    else {
      db_jtag_serial_info_print();
    }
#endif

    uint8_t msp_message_buffer[UART_BUF_SIZE];
    uint8_t serial_buffer[DB_SERIAL_PACK_SIZE_MAX];
    msp_ltm_port_t db_msp_ltm_port;
    db_mavlink_parser_t ble_parser = {0};
    db_ble_queue_event_t bleData;
    uint transparent_buff_pos = 0;
    uint msp_ltm_buff_pos = 0;
    uint delay_timer_cnt = 0;

    /* Event Loop */
    while (1) {
        /* Read UART and send data to BLE */
        read_process_serial_link(NULL,                  // NULL, not using TCP
                                 &transparent_buff_pos, // transparent buffer position
                                 &msp_ltm_buff_pos,     // msp buffer position
                                 msp_message_buffer,    // msp buffer
                                 serial_buffer,         // serial buffer
                                 &db_msp_ltm_port       // msp port
        );

        if (db_uart_write_queue_ble != NULL && xQueueReceive(db_uart_write_queue_ble, &bleData, 1) == pdTRUE) {
            if (DB_PARAM_SERIAL_PROTO == DB_SERIAL_PROTOCOL_MAVLINK) {
                // Parse, so we can listen in and react to certain messages - function will send parsed messages to serial link.
                // We cannot write to serial first since we might inject packets and do not know when to do so to not "destroy" an
                // existing packet
                db_parse_mavlink_from_radio(NULL, NULL, bleData.data, bleData.data_len, &ble_parser, true);
            } else {
                // no parsing with any other protocol - transparent here - just pass through
                write_to_serial(bleData.data, bleData.data_len);
            }
            free(bleData.data);
        } else {
            if (db_uart_write_queue_ble == NULL)
                ESP_LOGE(TAG, "db_uart_write_queue is NULL!");
            // no new data available to be sent via serial link do nothing
        }

        /**Yield to the scheduler if delay_timer_cnt reaches 5000,allowing other
         * tasks to execute and preventing starvation.
         */
        if (delay_timer_cnt == 5000) {
            vTaskDelay(10 / portTICK_PERIOD_MS);
            delay_timer_cnt = 0;
        } else {
            delay_timer_cnt++;
        }
    }
    vTaskDelete(NULL);
}

#endif

/**
 * @brief DroneBridge control module implementation for a ESP32 device. Bidirectional link between FC and ground. Can
 * handle MSPv1, MSPv2, LTM and MAVLink.
 * MSP & LTM is parsed and sent packet/frame by frame to ground
 * MAVLink is passed through (fully transparent). Can be used with any protocol.
 */
void db_start_control_module() {
    switch (DB_PARAM_RADIO_MODE) {
        case DB_WIFI_MODE_ESPNOW_GND:
        case DB_WIFI_MODE_ESPNOW_AIR:
            xTaskCreate(&control_module_esp_now, /**< Task function for ESP-NOW communication */
                        "control_espnow",           /**< Task name (for debugging) */
                        40960,                  /**< Stack size (in bytes) */
                        NULL,                   /**< Task parameters (unused) */
                        5,                         /**< Task priority */
                        NULL                   /**< Task handle (unused) */
            );
            break;

        case DB_BLUETOOTH_MODE:
#ifdef CONFIG_BT_ENABLED
            xTaskCreate(&control_module_ble,   /**< Task function for Bluetooth BLE communication */
                        "control_bluetooth",      /**< Task name (for debugging) */
                        40960,                /**< Stack size (in bytes) */
                        NULL,                 /**< Task parameters (unused) */
                        5,                       /**< Task priority */
                        NULL                 /**< Task handle (unused) */
            );
#else
            ESP_LOGE(TAG, "Bluetooth is not enabled. Aborting start of control module.");
#endif
            break;

        default:
            xTaskCreate(&control_module_udp_tcp,  /**< Task function for UDP/TCP communication */
                        "control_wifi",              /**< Task name (for debugging) */
                        46080,                   /**< Stack size (in bytes) */
                        NULL,                    /**< Task parameters (unused) */
                        5,                          /**< Task priority */
                        NULL                    /**< Task handle (unused) */
            );
            break;
    }
}
