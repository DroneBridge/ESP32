cmake_minimum_required(VERSION 3.16)

project(db_esp32_unit_tests C)

include(CTest)

add_executable(db_espnow_mavlink_parser_test
        db_espnow_mavlink_parser_test.c
        ../main/db_espnow_mavlink_parser.c)

target_compile_features(db_espnow_mavlink_parser_test PRIVATE c_std_11)
target_include_directories(db_espnow_mavlink_parser_test PRIVATE
        ../main
        ../components/fmav_c_lib_v2)

add_test(NAME db_espnow_mavlink_parser_test
        COMMAND db_espnow_mavlink_parser_test)

add_executable(db_link_guard_test
        db_link_guard_test.c
        ../main/db_link_guard.c)

target_compile_features(db_link_guard_test PRIVATE c_std_11)
target_include_directories(db_link_guard_test PRIVATE ../main)

add_test(NAME db_link_guard_test
        COMMAND db_link_guard_test)

add_executable(db_udp_clients_test db_udp_clients_test.c
        ../main/db_udp_clients.c ../main/db_link_guard.c)
target_compile_features(db_udp_clients_test PRIVATE c_std_11)
target_include_directories(db_udp_clients_test PRIVATE ../main)
add_test(NAME db_udp_clients_test COMMAND db_udp_clients_test)
