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

#pragma once

#include <stdint.h>
#include <stdbool.h>
#ifdef ESP_PLATFORM
#include <lwip/sockets.h>
#elif defined(_WIN32)
#include <winsock2.h>
#else
#include <netinet/in.h>
#endif

#define MAX_UDP_CLIENTS 8

// per client structure of connected devices in softAP mode
struct db_udp_client_t {
    uint32_t id; // Identifies this registration across list changes during sendto().
    uint8_t mac[6];     // MAC address of connected client
    struct sockaddr_in udp_client;    // socket address (IP & PORT) of connected client
    uint8_t send_fail_count; // consecutive send failures; client removed when exceeds threshold
    uint8_t learned;    // 1 if added because we received a packet from it. Such a client may be replaced once it is silent
    uint32_t last_rx_ms;    // time we last received a packet from this client (learned clients only)
};

typedef struct udp_conn_list_s {
    struct db_udp_client_t db_udp_clients[MAX_UDP_CLIENTS]; // The array of list items
    uint32_t next_id;
    int size; // The number of items in the list
    int udp_socket;     // ID of UDP socket
} udp_conn_list_t;

// Caller serializes these operations on the live list.
bool db_udp_register(udp_conn_list_t *list, struct db_udp_client_t client, uint32_t now_ms, bool save);
bool db_udp_disconnect(udp_conn_list_t *list, const uint8_t mac[6]);
bool db_udp_record_send(udp_conn_list_t *list, uint32_t id, bool success);
