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
 * Host tests for routing a GND->AIR control frame by the system id it targets (2026-11-14): the
 * sysid -> MAC table (learn, overwrite on a swapped unit, bounded eviction, dropping a MAC that
 * is no longer a peer) and the destination priority that uses it, including the two cases that
 * must NOT become an addressed send - a target of 0, which means every vehicle, and a target this
 * GND has never heard from.
 *
 * Frames are built and parsed with the real fastmavlink library, so the target_system each
 * message carries - and MAVLink v2 trailing-zero truncation of it - is exercised exactly as the
 * firmware sees it.
 */

#undef NDEBUG
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "db_espnow_frame_class.h"
#include "db_espnow_sysid_map.h"
#include "db_espnow_tx_path.h"
#include "common/common.h"

#define MAX_ALONE 215U   // DB_ESPNOW_PAYLOAD_MAXSIZE on the firmware

/* The configuration that will fly: a drone and a GPS beacon, so the GND knows two peers and the
 * old "exactly one peer" rule addressed nothing at all. */
static const uint8_t MAC_DRONE[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
static const uint8_t MAC_BEACON[6] = {0xA0, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};
static const uint8_t MAC_DRONE2[6] = {0x7C, 0xDF, 0xA1, 0x02, 0x03, 0x04};
static const uint8_t MAC_BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/**
 * Learning, overwriting, lookup and the rejections.
 */
static void test_map_learn_and_lookup(void) {
    db_espnow_sysid_map_t map;
    db_espnow_sysid_map_init(&map);

    assert(db_espnow_sysid_map_lookup(&map, 4) == NULL);    // empty table knows nothing

    // the drone's ESP32 (sysid 4, comp 68) and its flight controller (sysid 4, comp 1) are one
    // destination: keyed on sysid alone, both agree and cost one entry
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE));
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE));
    assert(db_espnow_sysid_map_lookup(&map, 4) != NULL);
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 4), MAC_DRONE, 6) == 0);
    assert(db_espnow_sysid_map_learn(&map, 2, MAC_BEACON));
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 2), MAC_BEACON, 6) == 0);
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 4), MAC_DRONE, 6) == 0);     // untouched
    assert(db_espnow_sysid_map_lookup(&map, 3) == NULL);

    // a sysid that moves: same system id behind another radio is one unit replacing another
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE2));
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 4), MAC_DRONE2, 6) == 0);
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 2), MAC_BEACON, 6) == 0);    // and only that one
    // ... and no second entry was spent on it: the beacon's slot still has to be reachable after
    // filling the rest of the table (checked by the eviction test below)

    // nothing that names no unit is ever learnt
    assert(!db_espnow_sysid_map_learn(&map, 0, MAC_DRONE));          // sysid 0 = broadcast/no system
    assert(db_espnow_sysid_map_lookup(&map, 0) == NULL);
    assert(!db_espnow_sysid_map_learn(&map, 9, MAC_BROADCAST));      // group address
    const uint8_t multicast[6] = {0x01, 0x00, 0x5E, 0x00, 0x00, 0x01};
    assert(!db_espnow_sysid_map_learn(&map, 9, multicast));
    const uint8_t zero[6] = {0};
    assert(!db_espnow_sysid_map_learn(&map, 9, zero));
    assert(db_espnow_sysid_map_lookup(&map, 9) == NULL);
    assert(!db_espnow_sysid_map_learn(&map, 9, NULL));
    assert(!db_espnow_sysid_map_learn(NULL, 9, MAC_DRONE));
    assert(db_espnow_sysid_map_lookup(NULL, 4) == NULL);
}

/**
 * Forgetting: one sysid, and every sysid behind one MAC (a peer that is no longer registered).
 */
static void test_map_forget(void) {
    db_espnow_sysid_map_t map;
    db_espnow_sysid_map_init(&map);
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE));
    assert(db_espnow_sysid_map_learn(&map, 2, MAC_BEACON));
    /* Two sysids behind one radio. Not what a fleet looks like, but what a unit that changed its
     * sysid looks like until the old entry is dropped - and the reason forget_mac drops all. */
    assert(db_espnow_sysid_map_learn(&map, 7, MAC_DRONE));

    assert(db_espnow_sysid_map_forget_sysid(&map, 2));
    assert(db_espnow_sysid_map_lookup(&map, 2) == NULL);
    assert(!db_espnow_sysid_map_forget_sysid(&map, 2));      // already gone
    assert(!db_espnow_sysid_map_forget_sysid(&map, 0));
    assert(!db_espnow_sysid_map_forget_sysid(NULL, 4));

    assert(db_espnow_sysid_map_forget_mac(&map, MAC_DRONE) == 2U);
    assert(db_espnow_sysid_map_lookup(&map, 4) == NULL);
    assert(db_espnow_sysid_map_lookup(&map, 7) == NULL);
    assert(db_espnow_sysid_map_forget_mac(&map, MAC_DRONE) == 0U);
    assert(db_espnow_sysid_map_forget_mac(&map, NULL) == 0U);
    assert(db_espnow_sysid_map_forget_mac(NULL, MAC_DRONE) == 0U);

    // a freed slot is reusable and starts clean
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_BEACON));
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 4), MAC_BEACON, 6) == 0);
}

/**
 * The table is bounded: a flood of unknown sysids evicts round-robin instead of growing or
 * freezing, and an already-known sysid never consumes a second slot.
 */
static void test_map_eviction(void) {
    db_espnow_sysid_map_t map;
    db_espnow_sysid_map_init(&map);
    uint8_t mac[6] = {0x02, 0, 0, 0, 0, 0};

    for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
        mac[5] = i;
        assert(db_espnow_sysid_map_learn(&map, (uint8_t) (10U + i), mac));
    }
    for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
        mac[5] = i;
        assert(memcmp(db_espnow_sysid_map_lookup(&map, (uint8_t) (10U + i)), mac, 6) == 0);
    }
    // a known sysid in a full table is still just an overwrite
    mac[5] = 0x55;
    assert(db_espnow_sysid_map_learn(&map, 10, mac));
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 10), mac, 6) == 0);
    assert(db_espnow_sysid_map_lookup(&map, (uint8_t) (10U + DB_ESPNOW_SYSID_MAP_SIZE - 1U)) != NULL);

    // a new sysid in a full table lands, at the cost of one older entry
    mac[5] = 0xEE;
    assert(db_espnow_sysid_map_learn(&map, 200, mac));
    assert(memcmp(db_espnow_sysid_map_lookup(&map, 200), mac, 6) == 0);
    uint8_t still_known = 0;
    for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
        if (db_espnow_sysid_map_lookup(&map, (uint8_t) (10U + i)) != NULL) {
            still_known++;
        }
    }
    assert(still_known == DB_ESPNOW_SYSID_MAP_SIZE - 1U);
}

/** A complete, real MAVLink frame as parsed by fastmavlink - what db_serial.c routes. */
typedef struct {
    uint8_t frame[FASTMAVLINK_FRAME_LEN_MAX];
    fmav_result_t result;
    fmav_message_t msg;
} parsed_frame_t;

/**
 * Parse a frame buffer byte by byte, exactly as the serial path does.
 *
 * @param bytes Frame bytes
 * @param len Length
 * @param out Parsed frame
 */
static void parse_frame(const uint8_t *bytes, uint16_t len, parsed_frame_t *out) {
    fmav_status_t status;
    memset(&status, 0, sizeof(status));
    memset(out, 0, sizeof(*out));
    bool complete = false;
    for (uint16_t i = 0; i < len; i++) {
        fmav_result_t r = {0};
        if (fmav_parse_and_check_to_frame_buf(&r, out->frame, &status, bytes[i])) {
            out->result = r;
            complete = true;
        }
    }
    assert(complete);
    assert(out->result.res == FASTMAVLINK_PARSE_RESULT_OK);
    fmav_frame_buf_to_msg(&out->msg, &out->result, out->frame);
}

/**
 * Build and parse a COMMAND_LONG for one target system, as the GCS sends a per-drone command.
 *
 * @param target_system target_system field value (0 = every vehicle)
 * @param out Parsed frame
 */
static void make_command(uint8_t target_system, parsed_frame_t *out) {
    fmav_command_long_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.target_system = target_system;
    cmd.target_component = 1;
    cmd.command = 400;      // MAV_CMD_COMPONENT_ARM_DISARM
    cmd.param1 = 1.0f;
    uint8_t buf[FASTMAVLINK_FRAME_LEN_MAX];
    fmav_status_t tx;
    memset(&tx, 0, sizeof(tx));
    const uint16_t len = fmav_msg_command_long_encode_to_frame_buf(buf, 255, 190, &cmd, &tx);
    parse_frame(buf, len, out);
}

/**
 * Build and parse an ADDRESSED_DATA TUNNEL, as the GCS wraps a fleet-ID assignment.
 *
 * @param mac Destination MAC
 * @param target_system TUNNEL target_system (deliberately varied: the MAC must win over it)
 * @param out Parsed frame
 */
static void make_addressed(const uint8_t *mac, uint8_t target_system, parsed_frame_t *out) {
    fmav_tunnel_t t;
    memset(&t, 0, sizeof(t));
    t.payload_type = 0xDB02;
    t.target_system = target_system;
    t.payload_length = 26;
    memcpy(t.payload, mac, 6);
    for (uint8_t i = 0; i < 20U; i++) {
        t.payload[6 + i] = (uint8_t) (0xFD - i);
    }
    uint8_t buf[FASTMAVLINK_FRAME_LEN_MAX];
    fmav_status_t tx;
    memset(&tx, 0, sizeof(tx));
    const uint16_t len = fmav_msg_tunnel_encode_to_frame_buf(buf, 255, 190, &t, &tx);
    parse_frame(buf, len, out);
}

/**
 * Route one parsed frame the way db_serial_espnow_route_frame() does, against a table.
 *
 * Mirrors the firmware glue: fastmavlink has already put the frame's target_system in
 * result.target_sysid, the caller resolves it through the table and checks it is a registered
 * peer, and only GND->AIR passes a target at all.
 *
 * @param f Parsed frame
 * @param dir Direction of travel
 * @param map Table, or NULL to route with no target knowledge (the pre-2026-11-14 behaviour)
 * @param registered MAC that is a registered ESP-NOW peer, or NULL for "none is"
 * @return The routing decision
 */
static db_espnow_frame_route_t route(const parsed_frame_t *f, db_espnow_link_dir_t dir,
                                     const db_espnow_sysid_map_t *map, const uint8_t *registered) {
    db_espnow_frame_target_t target;
    memset(&target, 0, sizeof(target));
    target.target_sysid = f->result.target_sysid;
    if (map != NULL && target.target_sysid != 0U) {
        const uint8_t *mac = db_espnow_sysid_map_lookup(map, target.target_sysid);
        if (mac != NULL && registered != NULL && memcmp(mac, registered, 6) == 0) {
            target.sysid_mac = mac;
        }
    }
    return db_espnow_route_frame_targeted(DB_ESPNOW_ADDRESSING_CONTROL, dir, f->result.msgid, f->msg.payload,
                                          f->msg.len, f->result.frame_len, MAX_ALONE,
                                          dir == DB_ESPNOW_LINK_GND_TO_AIR && map != NULL ? &target : NULL);
}

/**
 * The destination priority of a GND->AIR control frame in mode 1.
 */
static void test_priority_order(void) {
    db_espnow_sysid_map_t map;
    db_espnow_sysid_map_init(&map);
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE));
    assert(db_espnow_sysid_map_learn(&map, 2, MAC_BEACON));
    parsed_frame_t f;
    db_espnow_frame_route_t r;

    // (a) an explicit ADDRESSED_DATA MAC wins over everything, including a target_system that
    //     resolves to a different unit - the GCS named a radio, so that radio gets it
    make_addressed(MAC_BEACON, 4, &f);
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_DRONE);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_PEER);
    assert(memcmp(r.dest_mac, MAC_BEACON, 6) == 0);

    // (b) the table, when the target is named and its MAC is a registered peer. THIS is the fix:
    //     two peers known, and the frame is still addressed.
    make_command(4, &f);
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_DRONE);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_PEER);
    assert(memcmp(r.dest_mac, MAC_DRONE, 6) == 0);
    // ... and a command for the beacon goes to the beacon, not to whichever peer came first
    make_command(2, &f);
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_BEACON);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_PEER);
    assert(memcmp(r.dest_mac, MAC_BEACON, 6) == 0);

    // (c) a named target this GND has never heard from: the pre-existing rule, i.e. the single
    //     known peer if there is exactly one, else broadcast. Never another drone's MAC.
    make_command(9, &f);
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_DRONE);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_CONTROL);
    // same when the sysid is known but its MAC is no longer a registered peer
    make_command(4, &f);
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, NULL);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_CONTROL);

    // (d) target_system 0 means every vehicle: broadcast, never a peer, never fanned out - but
    //     still travelling alone, so mode 1's early flush (the speed half) is kept
    make_command(0, &f);
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_DRONE);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_BROADCAST);
    const uint8_t zero[6] = {0};
    assert(memcmp(r.dest_mac, zero, 6) == 0);
    // not even with exactly one peer known, where the old rule would have addressed it
    db_espnow_sysid_map_t one;
    db_espnow_sysid_map_init(&one);
    assert(db_espnow_sysid_map_learn(&one, 4, MAC_DRONE));
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &one, MAC_DRONE);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_BROADCAST);

    // AIR->GND is untouched: its frames keep going to the one GND (DEST_CONTROL), whatever
    // target_system they carry or do not carry
    fmav_command_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    ack.command = 400;
    uint8_t buf[FASTMAVLINK_FRAME_LEN_MAX];
    fmav_status_t tx;
    memset(&tx, 0, sizeof(tx));
    uint16_t len = fmav_msg_command_ack_encode_to_frame_buf(buf, 4, 1, &ack, &tx);
    parse_frame(buf, len, &f);
    assert(f.result.target_sysid == 0U);    // v2 truncation dropped the extension target fields
    r = route(&f, DB_ESPNOW_LINK_AIR_TO_GND, &map, MAC_DRONE);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_CONTROL);
    // and with the target fields present it is still DEST_CONTROL
    memset(&ack, 0, sizeof(ack));
    ack.command = 400;
    ack.target_system = 255;
    ack.target_component = 190;
    memset(&tx, 0, sizeof(tx));
    len = fmav_msg_command_ack_encode_to_frame_buf(buf, 4, 1, &ack, &tx);
    parse_frame(buf, len, &f);
    assert(f.result.target_sysid == 255U);
    r = route(&f, DB_ESPNOW_LINK_AIR_TO_GND, &map, MAC_DRONE);
    assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_CONTROL);

    // telemetry is unaffected in both directions, whatever it targets
    fmav_radio_status_t rs;
    memset(&rs, 0, sizeof(rs));
    rs.rssi = 100;
    memset(&tx, 0, sizeof(tx));
    len = fmav_msg_radio_status_encode_to_frame_buf(buf, 1, 68, &rs, &tx);
    parse_frame(buf, len, &f);
    for (int dir = 0; dir < 2; dir++) {
        r = route(&f, (db_espnow_link_dir_t) dir, &map, MAC_DRONE);
        assert(!r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_AUTO);
    }
}

/**
 * Modes 0 and 2 see none of this, and a caller that passes no target gets exactly the behaviour
 * db_espnow_route_frame() always had.
 */
static void test_other_modes_and_legacy_caller(void) {
    db_espnow_sysid_map_t map;
    db_espnow_sysid_map_init(&map);
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE));
    parsed_frame_t f;
    make_command(4, &f);

    db_espnow_frame_target_t target;
    memset(&target, 0, sizeof(target));
    target.target_sysid = f.result.target_sysid;
    target.sysid_mac = db_espnow_sysid_map_lookup(&map, 4);
    assert(target.sysid_mac != NULL);

    const uint8_t not_mode_1[] = {DB_ESPNOW_ADDRESSING_OFF, DB_ESPNOW_ADDRESSING_ALL, 3, 255};
    for (size_t i = 0; i < sizeof(not_mode_1); i++) {
        const db_espnow_frame_route_t r = db_espnow_route_frame_targeted(
                not_mode_1[i], DB_ESPNOW_LINK_GND_TO_AIR, f.result.msgid, f.msg.payload, f.msg.len,
                f.result.frame_len, MAX_ALONE, &target);
        assert(!r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_AUTO);
    }

    /* The old entry point is the new one with no target: every existing caller and every case the
     * existing test suite pins keeps its behaviour. */
    for (int dir = 0; dir < 2; dir++) {
        const db_espnow_frame_route_t legacy = db_espnow_route_frame(
                DB_ESPNOW_ADDRESSING_CONTROL, (db_espnow_link_dir_t) dir, f.result.msgid, f.msg.payload, f.msg.len,
                f.result.frame_len, MAX_ALONE);
        const db_espnow_frame_route_t same = db_espnow_route_frame_targeted(
                DB_ESPNOW_ADDRESSING_CONTROL, (db_espnow_link_dir_t) dir, f.result.msgid, f.msg.payload, f.msg.len,
                f.result.frame_len, MAX_ALONE, NULL);
        assert(legacy.travel_alone == same.travel_alone && legacy.dest_mode == same.dest_mode);
        assert(memcmp(legacy.dest_mac, same.dest_mac, 6) == 0);
    }
    const db_espnow_frame_route_t legacy_uplink = db_espnow_route_frame(
            DB_ESPNOW_ADDRESSING_CONTROL, DB_ESPNOW_LINK_GND_TO_AIR, f.result.msgid, f.msg.payload, f.msg.len,
            f.result.frame_len, MAX_ALONE);
    assert(legacy_uplink.travel_alone && legacy_uplink.dest_mode == DB_ESPNOW_DEST_CONTROL);

    // a frame too long for one packet still goes to the split path, target or not
    const db_espnow_frame_route_t too_long = db_espnow_route_frame_targeted(
            DB_ESPNOW_ADDRESSING_CONTROL, DB_ESPNOW_LINK_GND_TO_AIR, f.result.msgid, f.msg.payload, f.msg.len,
            f.result.frame_len, (uint16_t) (f.result.frame_len - 1U), &target);
    assert(!too_long.travel_alone);
}

/**
 * The whole path once: the GND hears a beacon and a drone, learns both, and then addresses each
 * one's commands to it - the scenario where the measured count was 0 addressed frames.
 */
static void test_two_peer_scenario(void) {
    db_espnow_sysid_map_t map;
    db_espnow_sysid_map_init(&map);

    /* What the GND hears: a beacon heartbeat (sysid 2), the drone's FC (sysid 4, comp 1) and the
     * drone's own ESP32 (sysid 4, comp 68). Learning takes the frame's source sysid and the MAC
     * the packet came out of. */
    assert(db_espnow_sysid_map_learn(&map, 2, MAC_BEACON));
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE));
    assert(db_espnow_sysid_map_learn(&map, 4, MAC_DRONE));

    parsed_frame_t f;
    /* A mission upload to the drone: every item names target_system 4. Each resolves to ONE
     * destination - no fan-out, one esp_now_send() per payload, order preserved. */
    fmav_mission_item_int_t item;
    uint8_t buf[FASTMAVLINK_FRAME_LEN_MAX];
    fmav_status_t tx;
    memset(&tx, 0, sizeof(tx));
    for (uint16_t seq = 0; seq < 4U; seq++) {
        memset(&item, 0, sizeof(item));
        item.target_system = 4;
        item.target_component = 1;
        item.seq = seq;
        item.command = 16;      // MAV_CMD_NAV_WAYPOINT
        const uint16_t len = fmav_msg_mission_item_int_encode_to_frame_buf(buf, 255, 190, &item, &tx);
        parse_frame(buf, len, &f);
        const db_espnow_frame_route_t r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_DRONE);
        assert(r.travel_alone && r.dest_mode == DB_ESPNOW_DEST_PEER);
        assert(memcmp(r.dest_mac, MAC_DRONE, 6) == 0);
    }

    // the beacon is swapped for a spare: its next frame re-points sysid 2, and the drone's
    // entry is not disturbed
    assert(db_espnow_sysid_map_learn(&map, 2, MAC_DRONE2));
    make_command(2, &f);
    db_espnow_frame_route_t r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_DRONE2);
    assert(r.dest_mode == DB_ESPNOW_DEST_PEER && memcmp(r.dest_mac, MAC_DRONE2, 6) == 0);
    make_command(4, &f);
    r = route(&f, DB_ESPNOW_LINK_GND_TO_AIR, &map, MAC_DRONE);
    assert(r.dest_mode == DB_ESPNOW_DEST_PEER && memcmp(r.dest_mac, MAC_DRONE, 6) == 0);
}

/**
 * Runs the sysid-table and target-routing tests.
 *
 * @return 0 on success (assert aborts otherwise)
 */
int main(void) {
    test_map_learn_and_lookup();
    test_map_forget();
    test_map_eviction();
    test_priority_order();
    test_other_modes_and_legacy_caller();
    test_two_peer_scenario();
    return 0;
}
