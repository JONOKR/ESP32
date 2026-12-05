/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
 *
 *   Copyright 2026 Wolfgang Christl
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

/*
 * Host tests for the ESP-NOW link-stats wire format and the transmit-path decision logic
 * (destination selection, single-flight tracker with its deadline). The byte offsets below are
 * written out by hand on purpose: they ARE the contract with the ground-station parser, so a
 * change to db_link_stats_pack() that moves a field must fail here.
 */

#undef NDEBUG
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "db_espnow_link_stats.h"
#include "db_espnow_tx_path.h"
#include "common/common.h"

static const uint8_t MAC_A[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
static const uint8_t MAC_B[6] = {0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};
static const uint8_t MAC_BC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* The published offsets, checked at compile time as well as at run time: a wrong constant should
 * break the build rather than only the run, because the build is what CI and a cross-compile do. */
_Static_assert(DB_LINK_STATS_V1_LEN == 62U, "the version-1 acceptance floor must never move");
_Static_assert(DB_LINK_STATS_DUP_OFFSET == 66U, "drop_duplicate and the table are at published offsets");
_Static_assert(DB_LINK_STATS_DUP_ENTRY_LEN == 10U, "6 MAC + 4 count");
_Static_assert(DB_LINK_STATS_RESET_OFFSET == 108U, "reset_reason follows a 4-slot table");
_Static_assert(DB_LINK_STATS_BOOT_LEN == 5U, "reset_reason (1) + min_free_heap (4)");
_Static_assert(DB_LINK_STATS_LEN == 113U, "what this firmware emits");
_Static_assert(DB_LINK_STATS_LEN <= 128U, "a report must fit one MAVLink TUNNEL payload");

/**
 * Reads a little-endian u32 at an offset, independently of the code under test.
 *
 * @param p Buffer
 * @param off Offset
 * @return Decoded value
 */
static uint32_t le32(const uint8_t *p, size_t off) {
    return (uint32_t) p[off] | ((uint32_t) p[off + 1] << 8) | ((uint32_t) p[off + 2] << 16) |
           ((uint32_t) p[off + 3] << 24);
}

/**
 * Builds a report whose every counter has a distinct value, so a swapped field cannot pass.
 *
 * @return The report
 */
static db_link_stats_report_t sample_report(void) {
    db_link_stats_report_t r;
    memset(&r, 0, sizeof(r));
    r.role = DB_LINK_STATS_ROLE_AIR_BEACON;
    memcpy(r.mac, MAC_A, 6);
    r.espnow_unicast = 2;
    r.espnow_rate = 1;
    r.reset_reason = DB_LINK_STATS_RST_BROWNOUT;
    r.uptime_ms = 0x01020304U;
    r.min_free_heap = 0x0A0B0C0DU;
    r.counters.sent_broadcast = 0x11111111U;
    r.counters.sent_addressed = 0x22222222U;
    r.counters.addressed_delivered = 0x33333333U;
    r.counters.addressed_failed = 0x44444444U;
    r.counters.broadcast_failed = 0x55555555U;
    r.counters.send_error = 0x66666666U;
    r.counters.drop_send_queue_full = 0x77777777U;
    r.counters.drop_uart_queue_full = 0x88888888U;
    r.counters.drop_rx_queue_full = 0x99999999U;
    r.counters.drop_alloc_fail = 0xAAAAAAAAU;
    r.counters.send_cb_timeout = 0xBBBBBBBBU;
    r.counters.send_cb_late = 0xDEADBEEFU;
    r.counters.drop_duplicate = 0xC0FFEE01U;
    r.counters.dup_source_count = 3U;
    memcpy(r.counters.dup_sources[0].mac, MAC_A, 6);
    r.counters.dup_sources[0].duplicates = 0x01020304U;
    memcpy(r.counters.dup_sources[1].mac, MAC_B, 6);
    r.counters.dup_sources[1].duplicates = 7U;
    return r;
}

/**
 * Pins every byte offset of the version-1 format, and little-endian order.
 */
static void test_pack_layout(void) {
    const db_link_stats_report_t r = sample_report();
    uint8_t out[128];
    memset(out, 0xEE, sizeof(out));
    assert(db_link_stats_pack(&r, out, sizeof(out)) == 113U);
    assert(DB_LINK_STATS_V1_LEN == 62U);     // the acceptance floor never moves
    assert(DB_LINK_STATS_LEN == 113U);       // what this firmware emits
    assert(out[0] == 1U);                       // version
    assert(out[1] == 2U);                       // role: beacon
    assert(memcmp(&out[2], MAC_A, 6) == 0);
    assert(out[8] == 2U && out[9] == 1U);       // unicast mode, rate
    assert(out[10] == 0x04 && out[11] == 0x03 && out[12] == 0x02 && out[13] == 0x01);  // LE
    assert(le32(out, 10) == 0x01020304U);
    assert(le32(out, 14) == 0x11111111U);
    assert(le32(out, 18) == 0x22222222U);
    assert(le32(out, 22) == 0x33333333U);
    assert(le32(out, 26) == 0x44444444U);
    assert(le32(out, 30) == 0x55555555U);
    assert(le32(out, 34) == 0x66666666U);
    assert(le32(out, 38) == 0x77777777U);
    assert(le32(out, 42) == 0x88888888U);
    assert(le32(out, 46) == 0x99999999U);
    assert(le32(out, 50) == 0xAAAAAAAAU);
    assert(le32(out, 54) == 0xBBBBBBBBU);
    assert(le32(out, 58) == 0xDEADBEEFU);
    assert(le32(out, 62) == 0xC0FFEE01U);       // appended 2026-11-15: drop_duplicate
    assert(out[66] == 3U);                      // dup_source_count (may exceed the slots)
    assert(out[67] == 4U);                      // dup_source_slots
    assert(memcmp(&out[68], MAC_A, 6) == 0);    // slot 0
    assert(le32(out, 74) == 0x01020304U);
    assert(memcmp(&out[78], MAC_B, 6) == 0);    // slot 1
    assert(le32(out, 84) == 7U);
    for (size_t i = 88; i < 108; i++) {         // slots 2 and 3 unclaimed: all zero
        assert(out[i] == 0U);
    }
    /* Appended 2026-11-22: boot diagnostics, immediately after the table. */
    assert(DB_LINK_STATS_RESET_OFFSET == 108U);
    assert(out[108] == DB_LINK_STATS_RST_BROWNOUT);
    assert(le32(out, 109) == 0x0A0B0C0DU);
    assert(out[113] == 0xEE);                   // nothing written past the record
}

/**
 * Round trip, plus the reader's acceptance rules: short, unknown version, trailing extension bytes.
 */
static void test_unpack_rules(void) {
    const db_link_stats_report_t r = sample_report();
    uint8_t buf[128];
    memset(buf, 0, sizeof(buf));
    assert(db_link_stats_pack(&r, buf, sizeof(buf)) == 113U);
    db_link_stats_report_t back;
    memset(&back, 0, sizeof(back));
    assert(db_link_stats_unpack(buf, 113U, &back));
    assert(memcmp(&back, &r, sizeof(r)) == 0);       // the table round-trips

    /* A unit on firmware older than 2026-11-15 sends only the 62 version-1 bytes: still
     * accepted, and the appended field reads as zero rather than as whatever was in the buffer. */
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 62U, &back));
    assert(back.counters.send_cb_late == 0xDEADBEEFU);
    assert(back.counters.drop_duplicate == 0U);
    assert(back.counters.dup_source_count == 0U);
    for (size_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) {
        assert(back.counters.dup_sources[i].duplicates == 0U);
        assert(memcmp(back.counters.dup_sources[i].mac, "\0\0\0\0\0\0", 6) == 0);
    }

    /* A 66-byte record (drop_duplicate but no table, firmware from earlier on 2026-11-15) is
     * accepted with an empty table. */
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 66U, &back));
    assert(back.counters.drop_duplicate == 0xC0FFEE01U);
    assert(back.counters.dup_source_count == 0U);
    for (size_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) {
        assert(back.counters.dup_sources[i].duplicates == 0U);
    }

    /* The reader clamps the slot count to the whole entries actually present: 68 + 15 bytes holds
     * one whole entry and half of the next, though the record says 4 slots. */
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 83U, &back));
    assert(back.counters.dup_source_count == 3U);
    assert(back.counters.dup_sources[0].duplicates == 0x01020304U);
    assert(back.counters.dup_sources[1].duplicates == 0U);
    // and a record that claims more slots than this reader has is clamped to its own table
    buf[67] = 9U;
    assert(db_link_stats_unpack(buf, 108U, &back));
    assert(back.counters.dup_sources[1].duplicates == 7U);
    buf[67] = 4U;

    /* Boot diagnostics (appended 2026-11-22). Firmware from before that date stops at 108 bytes,
     * so both fields must read as zero -- and zero for reset_reason is ESP_RST_UNKNOWN, i.e. "could
     * not determine", which is the truthful reading of a report that does not carry it. */
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 108U, &back));
    assert(back.reset_reason == DB_LINK_STATS_RST_UNKNOWN);
    assert(back.min_free_heap == 0U);

    /* A partly-present min_free_heap zero-extends, because MAVLink v2 trims trailing ZERO bytes
     * only: a byte that is absent was zero, so reading it as zero reconstructs the real value.
     * This is the everyday case, not a corner - a healthy unit's heap low-water mark is a
     * six-figure number whose top byte is 0x00, so the wire record is normally 112 bytes.
     * min_free_heap here is 0x0A0B0C0D, laid down little-endian as 0D 0C 0B 0A at 109..112. */
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 109U, &back));     // reset_reason only
    assert(back.reset_reason == DB_LINK_STATS_RST_BROWNOUT);
    assert(back.min_free_heap == 0U);
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 110U, &back));     // + one byte
    assert(back.min_free_heap == 0x0000000DU);
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 112U, &back));     // + three: the common real record
    assert(back.min_free_heap == 0x000B0C0DU);
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 113U, &back));
    assert(back.reset_reason == DB_LINK_STATS_RST_BROWNOUT);
    assert(back.min_free_heap == 0x0A0B0C0DU);

    /* The boot fields sit after a VARIABLE-length table, so the reader must follow
     * dup_source_slots and never the constant 108. A unit emitting 5 slots puts reset_reason at
     * 118, so the same 113 bytes must then yield nothing rather than a byte of table. */
    buf[67] = 5U;
    memset(&back, 0xFF, sizeof(back));
    assert(db_link_stats_unpack(buf, 113U, &back));
    assert(back.reset_reason == DB_LINK_STATS_RST_UNKNOWN);
    assert(back.min_free_heap == 0U);
    buf[67] = 4U;

    // A later firmware appends fields beyond these: still accepted, and the rest ignored.
    assert(db_link_stats_unpack(buf, 121U, &back));
    assert(back.counters.send_cb_late == 0xDEADBEEFU);
    assert(back.counters.drop_duplicate == 0xC0FFEE01U);
    assert(back.reset_reason == DB_LINK_STATS_RST_BROWNOUT);
    assert(back.min_free_heap == 0x0A0B0C0DU);

    assert(!db_link_stats_unpack(buf, 61U, &back));     // truncated
    buf[0] = 2U;
    assert(!db_link_stats_unpack(buf, 113U, &back));    // unknown version
    buf[0] = 1U;
    assert(db_link_stats_pack(&r, buf, 112U) == 0U);     // output too small
    assert(db_link_stats_pack(NULL, buf, sizeof(buf)) == 0U);
}

/**
 * The record must fit a MAVLink TUNNEL payload, and a TUNNEL frame carrying it must fit one ESP-NOW packet
 * (DB_ESPNOW_PAYLOAD_MAXSIZE = 250 - 12 - 16 - 6 - 1 = 215), so it never gets split across packets.
 */
static void test_fits_tunnel_and_packet(void) {
    fmav_tunnel_t t;
    memset(&t, 0, sizeof(t));
    assert(sizeof(t.payload) >= DB_LINK_STATS_LEN);
    const db_link_stats_report_t r = sample_report();
    t.payload_type = 0xDB03;
    t.payload_length = (uint8_t) db_link_stats_pack(&r, t.payload, sizeof(t.payload));
    uint8_t frame[FASTMAVLINK_FRAME_LEN_MAX];
    fmav_status_t st;
    memset(&st, 0, sizeof(st));
    const uint16_t len = fmav_msg_tunnel_encode_to_frame_buf(frame, 1, 68, &t, &st);
    assert(len <= 130U);    // 10 header + 5 fixed TUNNEL fields + 113 + 2 CRC (trailing zeros may shorten it)
    assert(DB_LINK_STATS_LEN <= 128U);
    assert(len <= 215U);
}

/**
 * Duplicate-source slot policy: claim, increment, table-full raises only dup_source_count, and
 * the sum rule against drop_duplicate.
 */
static void test_record_duplicate_policy(void) {
    static const uint8_t M1[6] = {1, 1, 1, 1, 1, 1};
    static const uint8_t M2[6] = {2, 2, 2, 2, 2, 2};
    static const uint8_t M3[6] = {3, 3, 3, 3, 3, 3};
    static const uint8_t M4[6] = {4, 4, 4, 4, 4, 4};
    static const uint8_t M5[6] = {5, 5, 5, 5, 5, 5};
    static const uint8_t M6[6] = {6, 6, 6, 6, 6, 6};
    db_link_stats_counters_t c;
    memset(&c, 0, sizeof(c));

    db_link_stats_record_duplicate(&c, M1);                  // claim slot 0
    db_link_stats_record_duplicate(&c, M1);                  // increment
    db_link_stats_record_duplicate(&c, M2);                  // claim slot 1
    assert(c.dup_source_count == 2U && c.drop_duplicate == 3U);
    assert(memcmp(c.dup_sources[0].mac, M1, 6) == 0 && c.dup_sources[0].duplicates == 2U);
    assert(memcmp(c.dup_sources[1].mac, M2, 6) == 0 && c.dup_sources[1].duplicates == 1U);

    db_link_stats_record_duplicate(&c, M3);
    db_link_stats_record_duplicate(&c, M4);                  // table now full
    assert(c.dup_source_count == 4U && c.drop_duplicate == 5U);

    // sum rule: equal while no more than DUP_SOURCES distinct sources
    uint32_t sum = 0;
    for (size_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) sum += c.dup_sources[i].duplicates;
    assert(sum == c.drop_duplicate);

    // table full: a new source raises dup_source_count (and drop_duplicate) and nothing else
    const db_link_stats_dup_entry_t before[DB_LINK_STATS_DUP_SOURCES] = {c.dup_sources[0], c.dup_sources[1],
                                                                         c.dup_sources[2], c.dup_sources[3]};
    db_link_stats_record_duplicate(&c, M5);
    db_link_stats_record_duplicate(&c, M6);
    db_link_stats_record_duplicate(&c, M5);                  // an unseen source is never remembered
    assert(c.dup_source_count == 7U && c.drop_duplicate == 8U);
    for (size_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) {
        assert(memcmp(before[i].mac, c.dup_sources[i].mac, 6) == 0 && before[i].duplicates == c.dup_sources[i].duplicates);
    }
    db_link_stats_record_duplicate(&c, M1);                  // known sources still count
    assert(c.dup_sources[0].duplicates == 3U);

    // sum rule: strictly less once the table overflowed
    sum = 0;
    for (size_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) sum += c.dup_sources[i].duplicates;
    assert(sum <= c.drop_duplicate && sum < c.drop_duplicate);

    // dup_source_count saturates at 255
    c.dup_source_count = 255U;
    db_link_stats_record_duplicate(&c, M6);
    assert(c.dup_source_count == 255U);

    // NULL source still counts the duplicate itself; NULL counters is ignored
    const uint32_t d = c.drop_duplicate;
    db_link_stats_record_duplicate(&c, NULL);
    assert(c.drop_duplicate == d + 1U);
    db_link_stats_record_duplicate(NULL, M1);

    // the snapshot carries the table
    db_link_stats_counters_t snap;
    memset(&snap, 0xFF, sizeof(snap));
    db_link_stats_snapshot(&c, &snap);
    assert(snap.dup_source_count == 255U && snap.dup_sources[0].duplicates == 3U);
    assert(memcmp(snap.dup_sources[3].mac, M4, 6) == 0);
}

/**
 * Snapshot copies every field, and db_link_stats_inc counts.
 */
static void test_snapshot_and_inc(void) {
    db_link_stats_counters_t c;
    memset(&c, 0, sizeof(c));
    db_link_stats_inc(&c.drop_alloc_fail);
    db_link_stats_inc(&c.drop_alloc_fail);
    c.send_cb_late = UINT32_MAX;
    db_link_stats_inc(&c.send_cb_late);         // wraps modulo 2^32 by design
    db_link_stats_counters_t s;
    memset(&s, 0xFF, sizeof(s));
    db_link_stats_snapshot(&c, &s);
    assert(memcmp(&s, &c, sizeof(c)) == 0);
    assert(s.drop_alloc_fail == 2U && s.send_cb_late == 0U);
}

/**
 * Today's AUTO rule, now isolated: AIR -> known GND; GND -> only with exactly one peer; never in mode 0.
 */
static void test_auto_target(void) {
    // mode 0: never an address, in either role
    assert(db_espnow_auto_target_candidate(false, true, true, MAC_A, 0, NULL) == NULL);
    assert(db_espnow_auto_target_candidate(false, false, false, NULL, 1, MAC_B) == NULL);
    // AIR
    assert(db_espnow_auto_target_candidate(true, true, true, MAC_A, 5, MAC_B) == MAC_A);
    assert(db_espnow_auto_target_candidate(true, true, false, MAC_A, 1, MAC_B) == NULL);
    // GND: exactly one peer
    assert(db_espnow_auto_target_candidate(true, false, false, NULL, 1, MAC_B) == MAC_B);
    assert(db_espnow_auto_target_candidate(true, false, false, NULL, 0, MAC_B) == NULL);
    assert(db_espnow_auto_target_candidate(true, false, false, NULL, 2, MAC_B) == NULL);
}

/**
 * Destination resolution for the three routing modes.
 */
static void test_resolve_destination(void) {
    // AUTO: whatever today's rule says, and broadcast in mode 0 even if handed a target
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_AUTO, NULL, false, true, MAC_A) == MAC_A);
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_AUTO, NULL, false, true, NULL) == NULL);
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_AUTO, NULL, false, false, MAC_A) == NULL);
    // BROADCAST: always, in every mode - the Trap 9 guard for the instruments
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_BROADCAST, MAC_B, true, true, MAC_A) == NULL);
    // PEER: used when enabled and registered
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_PEER, MAC_B, true, true, MAC_A) == MAC_B);
    // PEER not registered -> falls back to AUTO, not to "drop"
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_PEER, MAC_B, false, true, MAC_A) == MAC_A);
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_PEER, MAC_B, false, true, NULL) == NULL);
    // PEER in mode 0 -> broadcast, even if registered: mode 0 broadcasts everything by construction
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_PEER, MAC_B, true, false, NULL) == NULL);
    // PEER with no MAC, or the broadcast MAC -> AUTO
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_PEER, NULL, true, true, MAC_A) == MAC_A);
    assert(db_espnow_resolve_destination(DB_ESPNOW_DEST_PEER, MAC_BC, true, true, NULL) == NULL);
    // unknown mode value -> AUTO
    assert(db_espnow_resolve_destination((db_espnow_dest_mode_t) 77, MAC_B, true, true, MAC_A) == MAC_A);
}

/**
 * Single flight, delivery accounting, and the deadline that keeps a lost callback from wedging the path.
 */
static void test_tracker(void) {
    db_espnow_tx_tracker_t t;
    db_link_stats_counters_t c;
    memset(&c, 0, sizeof(c));
    db_espnow_tx_tracker_init(&t);
    assert(db_espnow_tx_ready(&t));

    // broadcast, success
    db_espnow_tx_on_sent(&t, false, 1000U, &c);
    assert(!db_espnow_tx_ready(&t));
    assert(c.sent_broadcast == 1U && c.sent_addressed == 0U);
    assert(db_espnow_tx_on_send_cb(&t, true, &c));
    assert(db_espnow_tx_ready(&t));
    assert(c.broadcast_failed == 0U && c.addressed_delivered == 0U);

    // broadcast, fail
    db_espnow_tx_on_sent(&t, false, 1001U, &c);
    assert(db_espnow_tx_on_send_cb(&t, false, &c));
    assert(c.broadcast_failed == 1U);

    // addressed, delivered then failed
    db_espnow_tx_on_sent(&t, true, 1002U, &c);
    assert(db_espnow_tx_on_send_cb(&t, true, &c));
    db_espnow_tx_on_sent(&t, true, 1003U, &c);
    assert(db_espnow_tx_on_send_cb(&t, false, &c));
    assert(c.sent_addressed == 2U && c.addressed_delivered == 1U && c.addressed_failed == 1U);

    // deadline: not before it, exactly at it
    db_espnow_tx_on_sent(&t, true, 2000U, &c);
    assert(!db_espnow_tx_check_timeout(&t, 2499U, 500U, &c));
    assert(!db_espnow_tx_ready(&t));
    assert(db_espnow_tx_check_timeout(&t, 2500U, 500U, &c));
    assert(db_espnow_tx_ready(&t));
    assert(c.send_cb_timeout == 1U);
    assert(!db_espnow_tx_check_timeout(&t, 9999U, 500U, &c));   // nothing in flight -> nothing to write off
    // its callback arrives late: counted, releases nothing, not counted as delivered
    assert(!db_espnow_tx_on_send_cb(&t, true, &c));
    assert(c.send_cb_late == 1U && c.addressed_delivered == 1U);

    // deadline across a wrap of the millisecond clock
    db_espnow_tx_on_sent(&t, false, UINT32_MAX - 100U, &c);
    assert(!db_espnow_tx_check_timeout(&t, 200U, 500U, &c));     // 301 ms elapsed
    assert(db_espnow_tx_check_timeout(&t, 400U, 500U, &c));      // 501 ms elapsed
    assert(c.send_cb_timeout == 2U);

    // every addressed send ended in exactly one bucket: delivered, failed, or written off by the deadline
    assert(c.sent_addressed == c.addressed_delivered + c.addressed_failed + 1U /* the timed-out one */);
}

/**
 * Runs all link-stats and transmit-path tests.
 *
 * @return 0 on success (assert aborts otherwise)
 */
int main(void) {
    test_pack_layout();
    test_unpack_rules();
    test_fits_tunnel_and_packet();
    test_record_duplicate_policy();
    test_snapshot_and_inc();
    test_auto_target();
    test_resolve_destination();
    test_tracker();
    return 0;
}
