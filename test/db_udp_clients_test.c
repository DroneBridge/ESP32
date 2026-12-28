#include "db_udp_clients.h"
#include <stdio.h>

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "Failed: %s\n", #expr); return 1; } } while (0)

/**
 * Exercise the UDP registration lifecycle using an in-memory client list.
 * Check AP promotion and removal, manual save eligibility, full-list replacement and delayed
 * send results. The test stops at the first failure and does not access flash or open sockets.
 *
 * @return Zero if every check passes, or one after printing the first failed expression.
 */
int main(void) {
    udp_conn_list_t list = {0};
    struct db_udp_client_t peer = {0};
    peer.udp_client.sin_port = 14550;
    peer.learned = 1;
    CHECK(db_udp_register(&list, peer, 0, false));
    peer.learned = 0;
    peer.mac[0] = 2;
    CHECK(db_udp_register(&list, peer, 1, false));
    CHECK(list.size == 1 && !list.db_udp_clients[0].learned);
    CHECK(db_udp_disconnect(&list, peer.mac) && list.size == 0);

    peer.mac[0] = 0;
    peer.learned = 1;
    CHECK(db_udp_register(&list, peer, 2, false));
    peer.learned = 0;
    CHECK(db_udp_register(&list, peer, 3, true)); // Caller must proceed to NVS save.
    CHECK(list.size == 1 && !list.db_udp_clients[0].learned);
    peer.mac[0] = 2;
    CHECK(!db_udp_register(&list, peer, 4, false));
    CHECK(!db_udp_disconnect(&list, peer.mac));

    peer.mac[0] = 0;
    peer.learned = 1;
    for (int i = 1; i < MAX_UDP_CLIENTS; ++i) {
        peer.udp_client.sin_port++;
        CHECK(db_udp_register(&list, peer, 10 + i, false));
    }
    uint32_t old_id = list.db_udp_clients[1].id;
    peer.udp_client.sin_port++;
    CHECK(!db_udp_register(&list, peer, 100, false));
    CHECK(db_udp_register(&list, peer, 5000, false));
    CHECK(list.size == MAX_UDP_CLIENTS && list.db_udp_clients[1].id != old_id);
    CHECK(!db_udp_record_send(&list, old_id, false));
    CHECK(list.db_udp_clients[1].send_fail_count == 0);
    uint32_t id = list.db_udp_clients[1].id;
    CHECK(!db_udp_record_send(&list, id, false));
    CHECK(!db_udp_record_send(&list, id, true));
    for (int i = 0; i < 4; ++i) CHECK(!db_udp_record_send(&list, id, false));
    CHECK(db_udp_record_send(&list, id, false));
    CHECK(list.size == MAX_UDP_CLIENTS - 1);
    return 0;
}
