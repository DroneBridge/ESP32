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

#ifndef DB_ESP32_TCP_SERVER_H
#define DB_ESP32_TCP_SERVER_H

#define TCP_BUFF_SIZ 4096
// All sockets of the ESP32 share CONFIG_LWIP_MAX_SOCKETS. Keep some of them free, so that we can always accept (and then
// place or refuse) a new TCP client and so that the web interface stays reachable.
#define DB_MAX_TCP_CLIENTS ((CONFIG_LWIP_MAX_ACTIVE_TCP < 4) ? CONFIG_LWIP_MAX_ACTIVE_TCP : 4)
// A TCP peer that vanished is detected after about IDLE + COUNT * INTERVAL seconds, even if there is no data to send
#define DB_TCP_KEEPALIVE_IDLE_S 5
#define DB_TCP_KEEPALIVE_INTERVAL_S 2
#define DB_TCP_KEEPALIVE_COUNT 3

int open_tcp_server(int port);
void db_tcp_prepare_client(int client_socket);
void db_tcp_abort_client(int client_socket);
void db_send_to_all_tcp_clients(const int tcp_clients[], uint8_t data[], uint data_length);

#endif //DB_ESP32_TCP_SERVER_H
