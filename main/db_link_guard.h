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

#ifndef DB_LINK_GUARD_H
#define DB_LINK_GUARD_H

#include <stdint.h>

// Silence after which a client may be replaced by a new one: three missed MAVLink heartbeats at 1 Hz
#define DB_CLIENT_EVICT_SILENCE_MS 3000

uint32_t db_client_silence_ms(uint32_t last_rx_ms, uint32_t now_ms);
int db_longest_silent_client(const uint32_t last_rx_ms[], const uint8_t evictable[], int count, uint32_t now_ms);

#endif //DB_LINK_GUARD_H
