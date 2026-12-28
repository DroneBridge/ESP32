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

/**
 * Register an IPv4 address and port, or refresh an existing registration.
 * Packets refresh the receive timestamp without changing ownership. An AP assignment or a manual
 * registration can promote a learned client. A full list admits a new endpoint only when a learned
 * client has exceeded the silence threshold. Each insertion or promotion gets a new registration ID.
 *
 * @param[in,out] list Initialized client list. The caller must serialize access throughout the operation.
 * @param[in] client Endpoint copied into the list. Set learned for packet discovery, supply the station
 *                   MAC for AP assignment, or leave the MAC zero for manual configuration.
 * @param[in] now_ms Milliseconds since boot, modulo 2^32, used for receive times and eviction.
 * @param[in] save True for a manual save request, including a repeat save of a configured endpoint.
 *                 The caller performs the NVS write after releasing the list lock.
 * @return True when registration succeeded and the caller should complete any requested save.
 *         False for a timestamp refresh, an unchanged registration, or a full list with no eligible slot.
 */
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

/**
 * Remove one registration while keeping the active entries contiguous.
 * The last entry fills the gap, so callers must identify clients by registration ID across removals.
 *
 * @param[in,out] list List held exclusively by the caller. Its active count decreases by one.
 * @param[in] slot Zero-based index of an active entry, strictly less than the current list size.
 */
static void remove_slot(udp_conn_list_t *list, int slot) {
    --list->size;
    if (slot != list->size) list->db_udp_clients[slot] = list->db_udp_clients[list->size];
}

/**
 * Remove the first registration matching a departing access point station.
 * Only AP registrations carry a station MAC. A zero address would match a client with no AP owner.
 *
 * @param[in,out] list Initialized list held exclusively by the caller.
 * @param[in] mac Six-byte, nonzero station MAC from the Wi-Fi disconnection event.
 * @return True if a matching entry was removed and the list compacted, false if no match was found.
 */
bool db_udp_disconnect(udp_conn_list_t *list, const uint8_t mac[6]) {
    for (int i = 0; i < list->size; ++i) {
        if (memcmp(list->db_udp_clients[i].mac, mac, 6) == 0) {
            remove_slot(list, i);
            return true;
        }
    }
    return false;
}

/**
 * Apply a completed datagram send to its original registration.
 * A successful send clears the failure count. Five consecutive failures remove the endpoint.
 * If the registration disappeared during transmission, the result is discarded.
 *
 * @param[in,out] list Current client list held exclusively by the caller.
 * @param[in] id Registration ID copied before sending, valid even if the entry has moved.
 * @param[in] success True if sendto accepted the complete datagram, false on a short write or error.
 * @return True only when this failure removed the registration. False also covers stale IDs.
 */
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
