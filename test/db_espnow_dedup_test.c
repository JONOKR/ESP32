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
 * Host tests for the ESP-NOW receive-path de-duplication (2026-11-15).
 *
 * THE DEFECT THESE PIN. At -78 dBm with ESPNOW_UNICAST=1, an ESP-NOW unicast retransmission
 * delivers the same frame to the application a second time: a MISSION_REQUEST sent once by the
 * flight controller arrived at the GCS twice 15 ms apart, the GCS answered both, and the FC
 * rejected the second item with MAV_MISSION_INVALID_SEQUENCE - 3 of 9 mission uploads failed.
 * A duplicated COMMAND_LONG would execute twice (arm, takeoff, mode change), which is why the
 * receive path now drops a repeat instead of logging it and forwarding it anyway.
 *
 * WHAT IS MODELLED HERE. db_espnow_seq_rx_accept() is the whole decision, and the harness below
 * (rx_packet / gnd_rx_packet) is the few lines of db_esp_now.c around it: classify, and on a
 * duplicate bump db_link_stats.drop_duplicate and do not forward. Keeping the model that thin
 * is the point - the firmware's own branch is the same shape, so what passes here is what runs.
 */

#undef NDEBUG
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "db_espnow_link_stats.h"
#include "db_espnow_seq_space.h"

/* Time of the packets the helpers below feed in. Fixed unless a test moves it, so every other test
 * sees packets close together, as retries are. */
static uint32_t now_ms = 0U;

/** What the receive path did with one packet. */
typedef struct {
    bool forwarded;                     // false means it never reached db_uart_write_queue
    db_espnow_seq_rx_result_t result;   // the classification that decided it
} rx_outcome_t;

/**
 * One packet through the AIR side's receive decision, as db_espnow_process_rcv_data() runs it.
 *
 * @param space The sequence space the packet belongs to (broadcast or addressed, per sender)
 * @param lost_total The unit's reported loss total, shared by its spaces
 * @param seq Sequence number in the packet header
 * @return Whether the packet would be forwarded, and why
 */
static rx_outcome_t rx_packet(db_espnow_seq_rx_t *space, uint16_t *lost_total, const uint32_t seq) {
    rx_outcome_t out;
    out.result = db_espnow_seq_rx_accept(space, seq, now_ms, lost_total);
    if (db_espnow_seq_rx_is_duplicate(out.result)) {
        db_link_stats_inc(&db_link_stats.drop_duplicate);
        out.forwarded = false;
    } else {
        out.forwarded = true;
    }
    return out;
}

/**
 * One packet through the GND side's receive decision, which indexes an array of per-peer spaces.
 *
 * @param spaces The GND-local array of per-peer spaces
 * @param index Peer slot, as update_peer_list() returns it
 * @param lost_total That peer's loss total (the one that rides in the peer-list frame)
 * @param seq Sequence number in the packet header
 * @return Whether the packet would be forwarded, and why
 */
static rx_outcome_t gnd_rx_packet(db_espnow_seq_rx_t *spaces, const int16_t index, uint16_t *lost_total,
                                  const uint32_t seq) {
    rx_outcome_t out;
    out.result = db_espnow_seq_rx_accept_peer(spaces, DB_ESPNOW_SEQ_PEER_SPACES, index, seq, now_ms, lost_total);
    if (db_espnow_seq_rx_is_duplicate(out.result)) {
        db_link_stats_inc(&db_link_stats.drop_duplicate);
        out.forwarded = false;
    } else {
        out.forwarded = true;
    }
    return out;
}

/**
 * Clears the global counters, so each test can assert on exact increments.
 */
static void reset_counters(void) {
    memset(&db_link_stats, 0, sizeof(db_link_stats));
}

/**
 * The first packet of a space is adopted and forwarded, whatever its number: a unit that powers
 * up beside an already-running sender must not count that sender's history as loss, and must not
 * mistake a high first number for anything.
 */
static void test_first_packet_adopted(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;

    const rx_outcome_t first = rx_packet(&rx, &lost, 10437U);   // the beacon's counter, measured
    assert(first.forwarded && first.result == DB_ESPNOW_SEQ_RX_FIRST);
    assert(lost == 0U);
    assert(db_link_stats.drop_duplicate == 0U);

    // and a first packet of 0 is just as fine
    db_espnow_seq_rx_t fresh = {0};
    uint16_t fresh_lost = 0;
    assert(rx_packet(&fresh, &fresh_lost, 0U).result == DB_ESPNOW_SEQ_RX_FIRST);
    assert(db_link_stats.drop_duplicate == 0U);
}

/**
 * A monotonic stream is forwarded packet for packet with nothing dropped - and this is also the
 * ESPNOW_UNICAST=0 proof. Broadcast frames are never retried by the MAC, so they arrive exactly
 * once and in order; the de-duplication code still runs over every one of them and must be
 * invisible. 2000 packets, every single one forwarded, loss total still 0, counter still 0.
 */
static void test_monotonic_broadcast_stream_untouched(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;
    uint32_t forwarded = 0;

    for (uint32_t seq = 0; seq < 2000U; seq++) {
        const rx_outcome_t o = rx_packet(&rx, &lost, seq);
        assert(o.forwarded);
        assert(o.result == (seq == 0U ? DB_ESPNOW_SEQ_RX_FIRST : DB_ESPNOW_SEQ_RX_FORWARD));
        forwarded++;
    }
    assert(forwarded == 2000U);
    assert(lost == 0U);
    assert(db_link_stats.drop_duplicate == 0U);
}

/**
 * The measured case: the MAC retries frame N and the application is handed N twice. The repeat
 * is dropped, and the stream continues as if it had never arrived.
 */
static void test_exact_repeat_dropped(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;

    assert(rx_packet(&rx, &lost, 100U).forwarded);
    assert(rx_packet(&rx, &lost, 101U).forwarded);

    const rx_outcome_t dup = rx_packet(&rx, &lost, 101U);       // the retry, 15 ms later
    assert(!dup.forwarded && dup.result == DB_ESPNOW_SEQ_RX_DUPLICATE);
    assert(db_link_stats.drop_duplicate == 1U);

    // the next real packet is unaffected: no gap invented, nothing out of step
    const rx_outcome_t next = rx_packet(&rx, &lost, 102U);
    assert(next.forwarded && next.result == DB_ESPNOW_SEQ_RX_FORWARD);
    assert(lost == 0U);
    assert(db_link_stats.drop_duplicate == 1U);
}

/**
 * A repeat of an older frame - anywhere inside DB_ESPNOW_SEQ_DUP_WINDOW below the last number
 * seen - is also dropped, and the window's two boundaries are exactly where the header says.
 */
static void test_older_repeat_within_window_dropped(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;

    assert(rx_packet(&rx, &lost, 1000U).forwarded);
    lost = 0;       // as a GCS reading deltas effectively does

    // one, a few, and exactly the window below the last number: all duplicates
    assert(!rx_packet(&rx, &lost, 999U).forwarded);
    assert(!rx_packet(&rx, &lost, 990U).forwarded);
    assert(!rx_packet(&rx, &lost, 1000U - DB_ESPNOW_SEQ_DUP_WINDOW).forwarded);
    assert(db_link_stats.drop_duplicate == 3U);
    assert(lost == 0U);                 // a duplicate is never a loss
    assert(rx.last_seq == 1000U);       // and never moves the space

    /* One further down is outside the window and therefore a sender restart: accepted and
     * resynchronised. This boundary is what guarantees the rule cannot deafen a receiver. */
    const rx_outcome_t restart = rx_packet(&rx, &lost, 1000U - DB_ESPNOW_SEQ_DUP_WINDOW - 1U);
    assert(restart.forwarded && restart.result == DB_ESPNOW_SEQ_RX_BACKWARD);
    assert(db_link_stats.drop_duplicate == 3U);
    assert(rx.last_seq == 1000U - DB_ESPNOW_SEQ_DUP_WINDOW - 1U);
}

/**
 * A sender that rebooted restarts at 0 far below the receiver's last number: accepted, resynced,
 * and the stream carries on from there. This is the case the de-duplication must NOT swallow.
 */
static void test_far_lower_is_reboot_and_accepted(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;

    for (uint32_t seq = 5000U; seq < 5005U; seq++) {
        assert(rx_packet(&rx, &lost, seq).forwarded);
    }
    lost = 7U;      // some real loss stood on the counter

    const rx_outcome_t reboot = rx_packet(&rx, &lost, 0U);
    assert(reboot.forwarded && reboot.result == DB_ESPNOW_SEQ_RX_BACKWARD);
    assert(lost == 0U);     // resynchronising clears the total, as it always has

    for (uint32_t seq = 1U; seq < 40U; seq++) {
        const rx_outcome_t o = rx_packet(&rx, &lost, seq);
        assert(o.forwarded && o.result == DB_ESPNOW_SEQ_RX_FORWARD);
    }
    assert(lost == 0U);
    assert(db_link_stats.drop_duplicate == 0U);      // not one frame of a reboot was dropped

    /* The 32-bit wrap looks like a reboot and is treated as one: db_espnow_seq_next() wraps
     * UINT32_MAX to 0, and 0 is far below UINT32_MAX, so it resynchronises rather than being
     * mistaken for a repeat. */
    db_espnow_seq_rx_t wrap = {0};
    uint16_t wrap_lost = 0;
    assert(rx_packet(&wrap, &wrap_lost, UINT32_MAX).forwarded);
    const rx_outcome_t wrapped = rx_packet(&wrap, &wrap_lost, db_espnow_seq_next(UINT32_MAX));
    assert(wrapped.forwarded && wrapped.result == DB_ESPNOW_SEQ_RX_BACKWARD);
    assert(db_link_stats.drop_duplicate == 0U);
}

/**
 * A sender that restarts while the receiver's last number is still inside the window used to
 * lose up to 32 real frames. The ascending run of duplicate classifications is now taken as a
 * restart: the space resynchronises once DB_ESPNOW_SEQ_RESTART_RUN numbers in a row have ascended,
 * so at most RESTART_RUN - 1 frames are lost.
 */
static void test_reboot_inside_window_resyncs(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;

    // the receiver only just started tracking this sender: last_seq is 5, well inside the window
    assert(rx_packet(&rx, &lost, 3U).forwarded);
    assert(rx_packet(&rx, &lost, 4U).forwarded);
    assert(rx_packet(&rx, &lost, 5U).forwarded);

    // the sender reboots and restarts at 0: 0 and 1 are dropped, 2 completes the run and resyncs
    assert(!rx_packet(&rx, &lost, 0U).forwarded);
    assert(!rx_packet(&rx, &lost, 1U).forwarded);
    assert(db_link_stats.drop_duplicate == 2U);
    const rx_outcome_t resync = rx_packet(&rx, &lost, 2U);
    assert(resync.forwarded && resync.result == DB_ESPNOW_SEQ_RX_BACKWARD);
    assert(rx.last_seq == 2U && rx.dup_run == 0U);
    for (uint32_t seq = 3U; seq < 100U; seq++) {
        const rx_outcome_t o = rx_packet(&rx, &lost, seq);
        assert(o.forwarded && o.result == DB_ESPNOW_SEQ_RX_FORWARD);
    }
    assert(db_link_stats.drop_duplicate == 2U);       // the loss was bounded at 2 frames

    // worst case for the old rule: last_seq == window. Now 2 frames, not 33.
    reset_counters();
    db_espnow_seq_rx_t worst = {0};
    uint16_t worst_lost = 0;
    assert(rx_packet(&worst, &worst_lost, DB_ESPNOW_SEQ_DUP_WINDOW).forwarded);
    assert(!rx_packet(&worst, &worst_lost, 0U).forwarded);
    assert(!rx_packet(&worst, &worst_lost, 1U).forwarded);
    assert(rx_packet(&worst, &worst_lost, 2U).forwarded);
    assert(db_link_stats.drop_duplicate == DB_ESPNOW_SEQ_RESTART_RUN - 1U);
}

/**
 * LINK-17: the first commands after a GND restart must get through. The restarted sender was silent
 * while it booted, so its first number is accepted although it is inside the window.
 */
static void test_restart_after_silence_drops_nothing(void) {
    for (uint32_t last = 0U; last <= DB_ESPNOW_SEQ_DUP_WINDOW + 1U; last++) {
        reset_counters();
        db_espnow_seq_rx_t rx = {0};
        uint16_t lost = 0;
        now_ms = UINT32_MAX - 100U;                             // the clock wraps during the silence
        assert(rx_packet(&rx, &lost, last).forwarded);
        now_ms += DB_ESPNOW_SEQ_RETRY_MAX_MS + 1U;
        const rx_outcome_t first = rx_packet(&rx, &lost, 0U);
        assert(first.forwarded && first.result == DB_ESPNOW_SEQ_RX_BACKWARD);
        assert(!rx_packet(&rx, &lost, 0U).forwarded);           // its own retry is still a duplicate
        assert(rx_packet(&rx, &lost, 1U).forwarded);
        assert(rx_packet(&rx, &lost, 2U).forwarded);
        assert(db_link_stats.drop_duplicate == 1U && lost == 0U);
    }
    now_ms = 0U;
}

/**
 * Up to DB_ESPNOW_SEQ_RETRY_MAX_MS after the last new packet a repeat is still a retry, and a dropped
 * repeat does not extend that time.
 */
static void test_late_retry_is_still_dropped(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;
    now_ms = 1000U;
    assert(rx_packet(&rx, &lost, 7U).forwarded);
    now_ms += DB_ESPNOW_SEQ_RETRY_MAX_MS;
    assert(!rx_packet(&rx, &lost, 7U).forwarded);
    now_ms += 1U;
    assert(rx_packet(&rx, &lost, 7U).forwarded);
    now_ms = 0U;
}

/**
 * A MAC retry storm repeats the SAME number: it never ascends, so it is always a duplicate no
 * matter how many times it repeats and never triggers a resync.
 */
static void test_same_number_repeats_never_resync(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;
    assert(rx_packet(&rx, &lost, 500U).forwarded);
    for (uint32_t i = 0; i < 100U; i++) {
        const rx_outcome_t o = rx_packet(&rx, &lost, 500U);
        assert(!o.forwarded && o.result == DB_ESPNOW_SEQ_RX_DUPLICATE);
    }
    assert(db_link_stats.drop_duplicate == 100U);
    assert(rx.last_seq == 500U && rx.dup_run == 1U);
    assert(rx_packet(&rx, &lost, 501U).result == DB_ESPNOW_SEQ_RX_FORWARD);
}

/**
 * A non-duplicate in the middle of a near-run clears the run, so two ascending duplicates, a real
 * frame, then two more ascending duplicates do not add up to a restart.
 */
static void test_nonduplicate_clears_run(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;
    assert(rx_packet(&rx, &lost, 100U).forwarded);
    assert(!rx_packet(&rx, &lost, 90U).forwarded);
    assert(!rx_packet(&rx, &lost, 91U).forwarded);      // run == 2, one short of a restart
    assert(rx.dup_run == 2U);
    assert(rx_packet(&rx, &lost, 101U).forwarded);      // a real forward frame clears it
    assert(rx.dup_run == 0U);
    assert(!rx_packet(&rx, &lost, 92U).forwarded);
    assert(!rx_packet(&rx, &lost, 93U).forwarded);      // run == 2 again, still no restart
    assert(rx.last_seq == 101U);
    // and a non-ascending duplicate restarts the run at 1 rather than extending it
    assert(!rx_packet(&rx, &lost, 95U).forwarded);
    assert(rx.dup_run == 1U);
    assert(db_link_stats.drop_duplicate == 5U);
}

/**
 * reset() clears the run state along with the rest of the space.
 */
static void test_reset_clears_run_state(void) {
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;
    assert(db_espnow_seq_rx_accept(&rx, 50U, now_ms, &lost) == DB_ESPNOW_SEQ_RX_FIRST);
    assert(db_espnow_seq_rx_accept(&rx, 49U, now_ms, &lost) == DB_ESPNOW_SEQ_RX_DUPLICATE);
    assert(db_espnow_seq_rx_accept(&rx, 50U, now_ms, &lost) == DB_ESPNOW_SEQ_RX_DUPLICATE);
    assert(rx.dup_run != 0U);
    db_espnow_seq_rx_reset(&rx);
    assert(!rx.initialised && rx.last_seq == 0U && rx.dup_run == 0U && rx.last_dup_seq == 0U);
}

/**
 * The spaces are independent counters, so the same number in two spaces is two different
 * packets and neither is a duplicate of the other. The AIR's two spaces (the GND's broadcasts,
 * and what the GND addresses to this unit) are the case that matters in mode 1.
 */
static void test_spaces_are_independent(void) {
    reset_counters();
    db_espnow_seq_rx_t broadcast = {0};
    db_espnow_seq_rx_t addressed = {0};
    uint16_t lost = 0;      // one reported total, shared by both spaces, as on the AIR

    for (uint32_t seq = 0; seq < 50U; seq++) {
        assert(rx_packet(&broadcast, &lost, seq).forwarded);
        assert(rx_packet(&addressed, &lost, seq).forwarded);        // same number, other space
    }
    assert(db_link_stats.drop_duplicate == 0U);
    assert(lost == 0U);

    // a retry inside one space is still caught, and does not disturb the other
    assert(!rx_packet(&addressed, &lost, 49U).forwarded);
    assert(db_link_stats.drop_duplicate == 1U);
    assert(rx_packet(&broadcast, &lost, 50U).forwarded);
    assert(db_link_stats.drop_duplicate == 1U);

    // the GND's per-peer spaces are independent in the same way
    db_espnow_seq_rx_t spaces[DB_ESPNOW_SEQ_PEER_SPACES];
    memset(spaces, 0, sizeof(spaces));
    uint16_t lost_a = 0, lost_b = 0;
    assert(gnd_rx_packet(spaces, 0, &lost_a, 900U).forwarded);
    assert(gnd_rx_packet(spaces, 1, &lost_b, 900U).forwarded);      // other peer, same number
    assert(!gnd_rx_packet(spaces, 0, &lost_a, 900U).forwarded);     // peer 0 repeats itself
    assert(gnd_rx_packet(spaces, 1, &lost_b, 901U).forwarded);      // peer 1 is unaffected
    assert(db_link_stats.drop_duplicate == 2U);
    assert(lost_a == 0U && lost_b == 0U);
}

/**
 * Loss counting is exactly what it was before de-duplication existed: a dropped duplicate adds
 * nothing to the total, clears nothing, and leaves the gaps around it counted once each.
 */
static void test_loss_counting_unchanged_by_duplicates(void) {
    reset_counters();
    db_espnow_seq_rx_t with_dups = {0};
    db_espnow_seq_rx_t clean = {0};
    uint16_t lost_with_dups = 0, lost_clean = 0;

    /* Same stream twice: once with every packet duplicated and two real gaps, once without the
     * duplicates. The reported loss must come out identical. */
    static const uint32_t stream[] = {10U, 11U, 14U, 15U, 16U, 20U, 21U};
    const size_t count = sizeof(stream) / sizeof(stream[0]);
    for (size_t i = 0; i < count; i++) {
        assert(rx_packet(&with_dups, &lost_with_dups, stream[i]).forwarded);
        assert(!rx_packet(&with_dups, &lost_with_dups, stream[i]).forwarded);   // the MAC retry
        assert(rx_packet(&clean, &lost_clean, stream[i]).forwarded);
    }
    assert(lost_with_dups == lost_clean);
    assert(lost_clean == (14U - 11U - 1U) + (20U - 16U - 1U));   // 2 + 3
    assert(db_link_stats.drop_duplicate == count);

    /* And the saturation behaviour is untouched: a duplicate arriving while the total is pinned
     * must not clear it, which the old backward branch would have done. */
    assert(rx_packet(&clean, &lost_clean, 200000U).forwarded);
    assert(lost_clean == UINT16_MAX);
    assert(!rx_packet(&clean, &lost_clean, 200000U).forwarded);
    assert(lost_clean == UINT16_MAX);       // still pinned - a duplicate cleared it before
}

/**
 * The counter increments exactly once per dropped frame and not at all otherwise, since it is
 * the only evidence in a flight build that this is happening at all.
 */
static void test_counter_increments_once_per_drop(void) {
    reset_counters();
    db_espnow_seq_rx_t rx = {0};
    uint16_t lost = 0;
    uint32_t expected_drops = 0;

    assert(db_link_stats.drop_duplicate == 0U);
    assert(rx_packet(&rx, &lost, 700U).forwarded);                  // FIRST: no drop
    assert(rx_packet(&rx, &lost, 701U).forwarded);                  // FORWARD: no drop
    assert(rx_packet(&rx, &lost, 705U).forwarded);                  // FORWARD with a gap: no drop
    assert(db_link_stats.drop_duplicate == 0U);

    for (uint32_t i = 0; i < 25U; i++) {
        assert(!rx_packet(&rx, &lost, 705U).forwarded);             // 25 retries of the same frame
        expected_drops++;
        assert(db_link_stats.drop_duplicate == expected_drops);     // one, every time, no more
    }

    assert(rx_packet(&rx, &lost, 0U).forwarded);                    // BACKWARD/reboot: no drop
    assert(db_link_stats.drop_duplicate == expected_drops);
    assert(expected_drops == 25U);

    /* The counter travels to the ground station in the appended link-stats field, so a drop that
     * is invisible there is a silent drop. Pin that the value survives the wire format. */
    db_link_stats_report_t report;
    memset(&report, 0, sizeof(report));
    db_link_stats_snapshot(&db_link_stats, &report.counters);
    assert(report.counters.drop_duplicate == 25U);
    uint8_t buf[DB_LINK_STATS_LEN];
    assert(db_link_stats_pack(&report, buf, sizeof(buf)) == DB_LINK_STATS_LEN);
    db_link_stats_report_t back;
    memset(&back, 0, sizeof(back));
    assert(db_link_stats_unpack(buf, DB_LINK_STATS_LEN, &back));
    assert(back.counters.drop_duplicate == 25U);
}

/**
 * Arguments the firmware should never pass, and the direction the rule fails in when it does:
 * open. A missing space or an out-of-range peer index must mean "not accounted", never "dropped"
 * - failing closed there would silently stop forwarding a peer's traffic.
 */
static void test_fails_open(void) {
    reset_counters();
    uint16_t lost = 0;
    db_espnow_seq_rx_t rx = {0};
    db_espnow_seq_rx_t spaces[DB_ESPNOW_SEQ_PEER_SPACES];
    memset(spaces, 0, sizeof(spaces));

    assert(db_espnow_seq_rx_accept(NULL, 5U, now_ms, &lost) == DB_ESPNOW_SEQ_RX_FIRST);
    assert(db_espnow_seq_rx_accept(&rx, 5U, now_ms, NULL) == DB_ESPNOW_SEQ_RX_FIRST);
    assert(!db_espnow_seq_rx_is_duplicate(db_espnow_seq_rx_accept(NULL, 5U, now_ms, &lost)));

    assert(gnd_rx_packet(spaces, -1, &lost, 5U).forwarded);
    assert(gnd_rx_packet(spaces, DB_ESPNOW_SEQ_PEER_SPACES, &lost, 5U).forwarded);
    assert(db_espnow_seq_rx_accept_peer(NULL, DB_ESPNOW_SEQ_PEER_SPACES, 0, 5U, now_ms, &lost) ==
           DB_ESPNOW_SEQ_RX_FIRST);
    assert(db_link_stats.drop_duplicate == 0U);

    /* A space reset by update_peer_list() handing a slot to another unit forgets everything, so
     * the next packet is adopted and cannot be mistaken for the previous unit's duplicate. */
    assert(rx_packet(&rx, &lost, 4000U).forwarded);
    db_espnow_seq_rx_reset(&rx);
    const rx_outcome_t after_reset = rx_packet(&rx, &lost, 4000U);
    assert(after_reset.forwarded && after_reset.result == DB_ESPNOW_SEQ_RX_FIRST);
    assert(db_link_stats.drop_duplicate == 0U);
}

/**
 * Runs every case.
 *
 * @return 0 when all assertions held
 */
int main(void) {
    test_first_packet_adopted();
    test_monotonic_broadcast_stream_untouched();
    test_exact_repeat_dropped();
    test_older_repeat_within_window_dropped();
    test_far_lower_is_reboot_and_accepted();
    test_reboot_inside_window_resyncs();
    test_restart_after_silence_drops_nothing();
    test_late_retry_is_still_dropped();
    test_same_number_repeats_never_resync();
    test_nonduplicate_clears_run();
    test_reset_clears_run_state();
    test_spaces_are_independent();
    test_loss_counting_unchanged_by_duplicates();
    test_counter_increments_once_per_drop();
    test_fails_open();
    return 0;
}
