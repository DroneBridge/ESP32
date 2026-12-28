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
 * Measure how long a client has gone without sending application data.
 * Unsigned subtraction handles a clock wrap when the elapsed interval is less than 2^32 milliseconds.
 *
 * @param[in] last_rx_ms Millisecond timestamp of the last reception or initial registration.
 * @param[in] now_ms Current reading of the same monotonic clock in milliseconds.
 * @return Elapsed milliseconds modulo 2^32.
 */
uint32_t db_client_silence_ms(const uint32_t last_rx_ms, const uint32_t now_ms) {
    return now_ms - last_rx_ms;
}

/**
 * Choose a replacement candidate without modifying the client list.
 * Only eligible clients silent for strictly longer than DB_CLIENT_EVICT_SILENCE_MS qualify.
 * Ties favor the lowest slot index. The caller decides whether to replace the selected client.
 *
 * @param[in] last_rx_ms Array of count receive timestamps in milliseconds since boot.
 * @param[in] evictable Parallel array with a nonzero byte for each replaceable slot and zero for protected slots.
 * @param[in] count Number of active entries to examine in both arrays. Zero denotes an empty list.
 * @param[in] now_ms Current time in milliseconds from the same clock as last_rx_ms.
 * @return Zero-based index of the longest-silent eligible client, or -1 if no client qualifies.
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
