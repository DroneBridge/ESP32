/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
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

#include "db_link_guard.h"

/**
 * Time since we last received something from a client. Correct across the wrap of the 32 bit millisecond clock.
 *
 * @param last_rx_ms Time of the last reception in ms
 * @param now_ms Current time in ms
 * @return Silence of the client in ms
 */
uint32_t db_client_silence_ms(const uint32_t last_rx_ms, const uint32_t now_ms) {
    return now_ms - last_rx_ms;
}

/**
 * Select the client that has to make room for a new one when all slots are taken. A peer that lost its Wi-Fi link never
 * says goodbye, so its slot would otherwise block every reconnection. Clients that spoke within the last
 * DB_CLIENT_EVICT_SILENCE_MS are never selected: an active ground station cannot be thrown out by a newcomer.
 *
 * @param last_rx_ms Time of the last reception for every client in ms
 * @param evictable 1 if the client may be replaced, 0 if it must be kept (e.g. configured by the user)
 * @param count Number of clients
 * @param now_ms Current time in ms
 * @return Index of the client that has been silent the longest or -1 if no client may be replaced
 */
int db_longest_silent_client(const uint32_t last_rx_ms[], const uint8_t evictable[], const int count,
                             const uint32_t now_ms) {
    int selected = -1;
    uint32_t longest = DB_CLIENT_EVICT_SILENCE_MS;
    for (int i = 0; i < count; i++) {
        const uint32_t silence = db_client_silence_ms(last_rx_ms[i], now_ms);
        if (evictable[i] && silence > longest) {
            longest = silence;
            selected = i;
        }
    }
    return selected;
}
