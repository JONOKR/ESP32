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

# Link-stats wire format (TUNNEL 0xDB03) and the ESP-NOW transmit-path decisions:
# destination selection and the single-flight tracker with its send-callback deadline.
add_executable(db_espnow_link_stats_test
        db_espnow_link_stats_test.c
        ../main/db_espnow_link_stats.c
        ../main/db_espnow_tx_path.c)

target_compile_features(db_espnow_link_stats_test PRIVATE c_std_11)
target_compile_options(db_espnow_link_stats_test PRIVATE -Wall -Wextra)
target_include_directories(db_espnow_link_stats_test PRIVATE
        ../main
        ../components/fmav_c_lib_v2)

add_test(NAME db_espnow_link_stats_test
        COMMAND db_espnow_link_stats_test)

# ESPNOW_UNICAST mode 1: control-frame allowlists, ADDRESSED_DATA destination extraction, the
# per-frame and per-mode routing decisions, and the sequence-number spaces.
add_executable(db_espnow_frame_class_test
        db_espnow_frame_class_test.c
        ../main/db_espnow_frame_class.c
        ../main/db_espnow_seq_space.c
        ../main/db_espnow_tx_path.c
        ../main/db_espnow_link_stats.c)

target_compile_features(db_espnow_frame_class_test PRIVATE c_std_11)
target_compile_options(db_espnow_frame_class_test PRIVATE -Wall -Wextra)
target_include_directories(db_espnow_frame_class_test PRIVATE
        ../main
        ../components/fmav_c_lib_v2)

add_test(NAME db_espnow_frame_class_test
        COMMAND db_espnow_frame_class_test)

# The GND's sysid -> MAC table and the destination priority that uses it, so a fleet keeps the
# uplink's MAC-layer retries (2026-11-14): with two peers known the GND used to address nothing.
add_executable(db_espnow_sysid_map_test
        db_espnow_sysid_map_test.c
        ../main/db_espnow_sysid_map.c
        ../main/db_espnow_frame_class.c
        ../main/db_espnow_tx_path.c
        ../main/db_espnow_link_stats.c)

target_compile_features(db_espnow_sysid_map_test PRIVATE c_std_11)
target_compile_options(db_espnow_sysid_map_test PRIVATE -Wall -Wextra)
target_include_directories(db_espnow_sysid_map_test PRIVATE
        ../main
        ../components/fmav_c_lib_v2)

add_test(NAME db_espnow_sysid_map_test
        COMMAND db_espnow_sysid_map_test)

# The GND's per-peer receive accounting: adopt the first packet from a peer that was already
# running instead of counting its whole history as lost (2026-11-14).
add_executable(db_espnow_gnd_seq_test
        db_espnow_gnd_seq_test.c
        ../main/db_espnow_seq_space.c)

target_compile_features(db_espnow_gnd_seq_test PRIVATE c_std_11)
target_compile_options(db_espnow_gnd_seq_test PRIVATE -Wall -Wextra)
target_include_directories(db_espnow_gnd_seq_test PRIVATE
        ../main)

add_test(NAME db_espnow_gnd_seq_test
        COMMAND db_espnow_gnd_seq_test)

# Receive-path de-duplication: an ESP-NOW unicast retry delivers the same frame twice, which
# failed 3 of 9 mission uploads at range and would execute a duplicated COMMAND_LONG twice
# (2026-11-15). Covers the classification, the window, the sender-reboot resync and its
# documented edge case, space independence, loss arithmetic and the drop counter.
add_executable(db_espnow_dedup_test
        db_espnow_dedup_test.c
        ../main/db_espnow_seq_space.c
        ../main/db_espnow_link_stats.c)

target_compile_features(db_espnow_dedup_test PRIVATE c_std_11)
target_compile_options(db_espnow_dedup_test PRIVATE -Wall -Wextra)
target_include_directories(db_espnow_dedup_test PRIVATE
        ../main)

add_test(NAME db_espnow_dedup_test
        COMMAND db_espnow_dedup_test)
