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

#include "db_udp_clients.h"
#include "db_link_guard.h"
#include <string.h>

/** Insert or promote an endpoint. True means the caller should complete registration, including any requested save. */
bool db_udp_register(udp_conn_list_t *list, struct db_udp_client_t client, uint32_t now_ms, bool save) {
    int slot = list->size;
    for (int i = 0; i < list->size; ++i) {
        struct db_udp_client_t *old = &list->db_udp_clients[i];
        if (old->udp_client.sin_port != client.udp_client.sin_port ||
            old->udp_client.sin_addr.s_addr != client.udp_client.sin_addr.s_addr) continue;
        if (client.learned) {
            old->last_rx_ms = now_ms;
            return false;
        }
        // A manual registration (zero MAC) survives AP disconnects. Never demote it to AP ownership.
        static const uint8_t manual[6] = {0};
        if (!old->learned && !save &&
            (memcmp(old->mac, manual, sizeof(manual)) == 0 ||
             memcmp(old->mac, client.mac, sizeof(manual)) == 0)) return false;
        slot = i;
        break;
    }
    if (slot == MAX_UDP_CLIENTS) {
        uint32_t last_rx[MAX_UDP_CLIENTS];
        uint8_t learned[MAX_UDP_CLIENTS];
        for (int i = 0; i < MAX_UDP_CLIENTS; ++i) {
            last_rx[i] = list->db_udp_clients[i].last_rx_ms;
            learned[i] = list->db_udp_clients[i].learned;
        }
        slot = db_longest_silent_client(last_rx, learned, MAX_UDP_CLIENTS, now_ms);
        if (slot < 0) return false;
    }
    client.id = ++list->next_id;
    client.last_rx_ms = now_ms;
    list->db_udp_clients[slot] = client;
    if (slot == list->size) ++list->size;
    return true;
}

/** Compact the list after removing one registration. */
static void remove_slot(udp_conn_list_t *list, int slot) {
    --list->size;
    if (slot != list->size) list->db_udp_clients[slot] = list->db_udp_clients[list->size];
}

/** Remove the AP registration belonging to a departing station. */
bool db_udp_disconnect(udp_conn_list_t *list, const uint8_t mac[6]) {
    for (int i = 0; i < list->size; ++i) {
        if (memcmp(list->db_udp_clients[i].mac, mac, 6) == 0) {
            remove_slot(list, i);
            return true;
        }
    }
    return false;
}

/** Apply a send result only to the same registration. Return true if repeated failures removed it. */
bool db_udp_record_send(udp_conn_list_t *list, uint32_t id, bool success) {
    for (int i = 0; i < list->size; ++i) {
        struct db_udp_client_t *client = &list->db_udp_clients[i];
        if (client->id != id) continue;
        if (success) client->send_fail_count = 0;
        else if (++client->send_fail_count >= 5) {
            remove_slot(list, i);
            return true;
        }
        break;
    }
    return false;
}
