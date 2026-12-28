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
 * Host tests for the GND's per-peer receive accounting (2026-11-14) - the side that reports
 * RADIO_STATUS.rxerrors to the GCS.
 *
 * THE BUG THESE PIN. The GND used to start a peer at last_seq_num = 0 and add
 * (seq_num - last_seq_num - 1), so the FIRST packet from a unit that was already running counted
 * its entire sequence number as lost. Measured live: the beacon had sent 16384 packets, the GND
 * booted when the beacon's counter stood at ~10437, and the GND reported 10429 lost - more than
 * the beacon had sent since the GND booted. Two smaller faults rode along: last_seq_num was 16
 * bits, so past 65 536 packets from one peer every packet counted a fresh huge "gap", and the
 * += was 16-bit, so the total wrapped silently instead of pinning at "losing everything".
 *
 * The GND now runs the AIR side's rule over a GND-local array of spaces indexed exactly as
 * update_peer_list() indexes the peer list, while the reported total stays in the peer-list entry
 * that goes on air. These tests drive that array the way db_espnow_count_downlink_loss() does.
 *
 * MOVED TO db_espnow_seq_rx_accept_peer() ON 2026-12-08 (LINK-07). They were written on
 * 2026-11-14 against db_espnow_seq_rx_update_peer(); de-duplication went in the next day and
 * moved the GND's call site to _accept_peer(), leaving these tests - and only these tests -
 * driving a wrapper the firmware no longer called. So the loss accounting pinned here was no
 * longer the accounting the GND performs, which is the point of pinning it. _update_peer() is
 * now deleted; the bounds cases below moved across with the rest, the guards being identical.
 * One expectation genuinely changed and is marked where it appears: a repeat of the current
 * number is a dropped duplicate now, not a backward step that clears the total.
 */

#undef NDEBUG
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "db_espnow_seq_space.h"

/** Stands in for the fields of db_esp_now_bpeer_info_t that the accounting touches. */
typedef struct {
    uint16_t gnd_rx_lost_packets;   // the 16-bit total that rides in the 211-byte peer-list frame
    uint16_t last_seq_num;          // the wire field, still populated, read by nobody
} wire_peer_t;

/** The GND's state: spaces GND-local, totals on the wire, same index in both. */
typedef struct {
    db_espnow_seq_rx_t spaces[DB_ESPNOW_SEQ_PEER_SPACES];
    wire_peer_t wire[DB_ESPNOW_SEQ_PEER_SPACES];
    uint8_t size;
} gnd_t;

/**
 * Fresh GND, no peers yet.
 *
 * @param g GND state
 */
static void gnd_init(gnd_t *g) {
    memset(g, 0, sizeof(*g));
}

/**
 * Take the next peer slot, as update_peer_list() does for a MAC it has not seen.
 *
 * @param g GND state
 * @return The new slot index, or -1 when the list is full
 */
static int16_t gnd_add_peer(gnd_t *g) {
    if (g->size >= DB_ESPNOW_SEQ_PEER_SPACES) {
        return -1;
    }
    const uint8_t index = g->size;
    g->wire[index].gnd_rx_lost_packets = 0;
    g->wire[index].last_seq_num = 0;
    db_espnow_seq_rx_reset(&g->spaces[index]);      // a reused slot must not inherit a counter
    g->size++;
    return (int16_t) index;
}

/**
 * Account one received packet against a peer, as db_espnow_count_downlink_loss() does.
 *
 * @param g GND state
 * @param index Peer slot
 * @param seq Sequence number received
 * @return What the number meant
 */
static db_espnow_seq_rx_result_t gnd_receive(gnd_t *g, int16_t index, uint32_t seq) {
    const db_espnow_seq_rx_result_t r = db_espnow_seq_rx_accept_peer(
            g->spaces, DB_ESPNOW_SEQ_PEER_SPACES, index, seq, 0U, &g->wire[index].gnd_rx_lost_packets);
    if (db_espnow_seq_rx_is_duplicate(r)) {
        /* As db_espnow_count_downlink_loss() does: it returns before writing the wire field, so a
         * dropped duplicate leaves last_seq_num reading the last packet actually forwarded. */
        return r;
    }
    g->wire[index].last_seq_num = (uint16_t) seq;
    return r;
}

/**
 * The measured regression: a unit that was already running when the GND booted.
 */
static void test_adopts_first_packet(void) {
    gnd_t g;
    gnd_init(&g);
    const int16_t beacon = gnd_add_peer(&g);
    assert(beacon == 0);

    // the beacon's counter stood at 10437 when the GND first heard it
    assert(gnd_receive(&g, beacon, 10437U) == DB_ESPNOW_SEQ_RX_FIRST);
    assert(g.wire[beacon].gnd_rx_lost_packets == 0U);   // was 10429 before this change

    // and from there it counts only what it actually misses
    assert(gnd_receive(&g, beacon, 10438U) == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(g.wire[beacon].gnd_rx_lost_packets == 0U);
    assert(gnd_receive(&g, beacon, 10441U) == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(g.wire[beacon].gnd_rx_lost_packets == 2U);

    /* Past 65 536 the old 16-bit last_seq_num lost track of the sender and counted a huge gap on
     * every packet. The GND-local space is 32-bit, so a long-running peer is accounted correctly;
     * the wire field is still written, now purely as the truncated value it always held. */
    assert(gnd_receive(&g, beacon, 70000U) == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(g.wire[beacon].gnd_rx_lost_packets == 2U + (70000U - 10441U - 1U));   // one real gap, counted once
    g.wire[beacon].gnd_rx_lost_packets = 0;     // as a GCS reading deltas effectively does
    for (uint32_t seq = 70001U; seq < 70010U; seq++) {
        assert(gnd_receive(&g, beacon, seq) == DB_ESPNOW_SEQ_RX_FORWARD);
    }
    assert(g.wire[beacon].gnd_rx_lost_packets == 0U);
    assert(g.wire[beacon].last_seq_num == (uint16_t) 70009U);    // wire field: the low 16 bits
}

/**
 * Gaps add, a backward step resynchronises, and the total saturates rather than wrapping.
 */
static void test_gap_backward_saturate(void) {
    gnd_t g;
    gnd_init(&g);
    const int16_t p = gnd_add_peer(&g);

    assert(gnd_receive(&g, p, 5U) == DB_ESPNOW_SEQ_RX_FIRST && g.wire[p].gnd_rx_lost_packets == 0U);
    assert(gnd_receive(&g, p, 6U) == DB_ESPNOW_SEQ_RX_FORWARD && g.wire[p].gnd_rx_lost_packets == 0U);
    assert(gnd_receive(&g, p, 9U) == DB_ESPNOW_SEQ_RX_FORWARD && g.wire[p].gnd_rx_lost_packets == 2U);
    assert(gnd_receive(&g, p, 12U) == DB_ESPNOW_SEQ_RX_FORWARD && g.wire[p].gnd_rx_lost_packets == 4U);

    /* The same number twice is the MAC-retry case and is DROPPED, with the total left alone -
     * before de-duplication (2026-11-15) it was a backward step that cleared the total, which is
     * why the two assertions after it changed with the rule rather than with the arithmetic:
     * the 4 already counted survives the duplicate, so the gap to 100 adds to 4 and not to 0. */
    assert(gnd_receive(&g, p, 12U) == DB_ESPNOW_SEQ_RX_DUPLICATE && g.wire[p].gnd_rx_lost_packets == 4U);
    assert(gnd_receive(&g, p, 100U) == DB_ESPNOW_SEQ_RX_FORWARD && g.wire[p].gnd_rx_lost_packets == 91U);
    // a sender reboot is still accepted and still clears the total - the link stays usable
    assert(gnd_receive(&g, p, 0U) == DB_ESPNOW_SEQ_RX_BACKWARD && g.wire[p].gnd_rx_lost_packets == 0U);
    assert(gnd_receive(&g, p, 1U) == DB_ESPNOW_SEQ_RX_FORWARD && g.wire[p].gnd_rx_lost_packets == 0U);

    /* Saturation, not wraparound. The GCS reads a delta, and a counter pinned at UINT16_MAX still
     * reads as "losing everything"; one that wraps reads as a healthy link. */
    assert(gnd_receive(&g, p, 100000U) == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(g.wire[p].gnd_rx_lost_packets == UINT16_MAX);
    assert(gnd_receive(&g, p, 100001U) == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(g.wire[p].gnd_rx_lost_packets == UINT16_MAX);
    assert(gnd_receive(&g, p, 200000U) == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(g.wire[p].gnd_rx_lost_packets == UINT16_MAX);
}

/**
 * Peers are accounted independently, and a slot handed to another unit starts clean.
 */
static void test_per_peer_independence_and_slot_reuse(void) {
    gnd_t g;
    gnd_init(&g);
    const int16_t drone = gnd_add_peer(&g);
    const int16_t beacon = gnd_add_peer(&g);
    assert(drone == 0 && beacon == 1);

    // the drone rebooted after the GND (so it starts at 0); the beacon has been up for hours
    assert(gnd_receive(&g, drone, 0U) == DB_ESPNOW_SEQ_RX_FIRST);
    assert(gnd_receive(&g, beacon, 16384U) == DB_ESPNOW_SEQ_RX_FIRST);
    for (uint32_t i = 1U; i < 6U; i++) {
        assert(gnd_receive(&g, drone, i) == DB_ESPNOW_SEQ_RX_FORWARD);
        assert(gnd_receive(&g, beacon, 16384U + i) == DB_ESPNOW_SEQ_RX_FORWARD);
    }
    assert(g.wire[drone].gnd_rx_lost_packets == 0U && g.wire[beacon].gnd_rx_lost_packets == 0U);

    // one peer losing packets does not touch the other's total
    assert(gnd_receive(&g, beacon, 16400U) == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(g.wire[beacon].gnd_rx_lost_packets == 16400U - 16389U - 1U);
    assert(g.wire[drone].gnd_rx_lost_packets == 0U);

    /* Slot reuse. Slots are never released today (update_peer_list only appends), which is why
     * the reset is cheap insurance: if a slot is ever handed to a different unit, inheriting the
     * previous unit's sequence number would count the difference between two unrelated counters
     * as loss - the very bug this change removes. */
    g.size = (uint8_t) beacon;                      // pretend the slot was released
    const int16_t replacement = gnd_add_peer(&g);
    assert(replacement == beacon);
    assert(gnd_receive(&g, replacement, 9000U) == DB_ESPNOW_SEQ_RX_FIRST);
    assert(g.wire[replacement].gnd_rx_lost_packets == 0U);
    assert(g.wire[drone].gnd_rx_lost_packets == 0U);
}

/**
 * An index the peer list could not supply is ignored instead of written through.
 */
static void test_bad_index(void) {
    gnd_t g;
    gnd_init(&g);
    uint16_t lost = 7U;
    // -1 is update_peer_list()'s "no peer" (list full or not initialised)
    assert(db_espnow_seq_rx_accept_peer(g.spaces, DB_ESPNOW_SEQ_PEER_SPACES, -1, 500U, 0U, &lost) ==
           DB_ESPNOW_SEQ_RX_FIRST);
    assert(lost == 7U);
    // and an index past the array is refused rather than trusted
    assert(db_espnow_seq_rx_accept_peer(g.spaces, DB_ESPNOW_SEQ_PEER_SPACES, DB_ESPNOW_SEQ_PEER_SPACES, 500U, 0U,
                                        &lost) == DB_ESPNOW_SEQ_RX_FIRST);
    assert(lost == 7U);
    assert(db_espnow_seq_rx_accept_peer(NULL, DB_ESPNOW_SEQ_PEER_SPACES, 0, 500U, 0U, &lost) ==
           DB_ESPNOW_SEQ_RX_FIRST);
    assert(lost == 7U);
    /* FIRST for a refused index, not a drop: failing open is deliberate, because failing closed
     * would stop forwarding a peer's traffic outright if the peer list and this array ever
     * stopped agreeing in length. */
    // a valid index does account
    assert(db_espnow_seq_rx_accept_peer(g.spaces, DB_ESPNOW_SEQ_PEER_SPACES, 0, 500U, 0U, &lost) ==
           DB_ESPNOW_SEQ_RX_FIRST);
    assert(db_espnow_seq_rx_accept_peer(g.spaces, DB_ESPNOW_SEQ_PEER_SPACES, 0, 503U, 0U, &lost) ==
           DB_ESPNOW_SEQ_RX_FORWARD);
    assert(lost == 9U);     // 7 it already had, plus the two missing
}

/**
 * The GND's space count must match the peer list it is indexed against.
 */
static void test_space_count(void) {
    assert(DB_ESPNOW_SEQ_PEER_SPACES == DB_ESPNOW_MAX_BROADCAST_PEERS);
}

/**
 * Runs the GND receive-accounting tests.
 *
 * @return 0 on success (assert aborts otherwise)
 */
int main(void) {
    test_space_count();
    test_adopts_first_packet();
    test_gap_backward_saturate();
    test_per_peer_independence_and_slot_reuse();
    test_bad_index();
    return 0;
}
