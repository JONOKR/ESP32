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
 * ESP-NOW sequence-number spaces.
 *
 * THE PROBLEM. Every DroneBridge ESP-NOW packet carries one 32-bit seq_num in its (authenticated,
 * unencrypted) header, and receivers count a jump of more than one as lost packets. Until
 * addressed sending existed, every packet a sender emitted reached every receiver in range, so
 * "a gap" meant "lost". Once the GND addresses a control frame to AIR #1, AIR #2 never receives
 * it - by design, the radio filters it - and would count it as lost: its uplink loss counter
 * (RADIO_STATUS.fixed) would report the GND's traffic to other drones as link loss.
 *
 * THE FIX. A sender that addresses more than one destination keeps a separate counter per
 * space: one for broadcast packets and one per addressed destination MAC. Every receiver hears
 * every packet of the broadcast space and every packet of the space addressed to itself, so
 * each space it tracks is complete again. The receiver tells the spaces apart by the frame's
 * 802.11 destination address, which the receive callback already provides - nothing new goes on
 * air and the header layout is unchanged.
 *
 * WHO SPLITS. Only the GND (split_addressed = true). An AIR addresses only its one GND, and
 * that GND also hears all of the AIR's broadcasts, so for the only receiver that counts the
 * AIR's sequence (the GND, for its loss count and for the MAVLink parser's gap detection) one
 * space is already complete. Splitting it would cost the GND's parser something real: a gap
 * detected per space no longer reveals a loss in the merged byte stream, so a frame split across
 * two packets could be glued onto the next packet's bytes. The AIR therefore keeps one space,
 * bit-identical to phase A in every mode.
 *
 * MODE 0 is untouched by construction: nothing is ever addressed there, so the GND uses only
 * the broadcast space, which increments exactly as the single counter did.
 *
 * DE-DUPLICATION (2026-11-15). The same state also answers "have I already seen this packet?".
 * Measured at -78 dBm with ESPNOW_UNICAST=1: an ESP-NOW unicast retransmission is NOT
 * transparent - the MAC layer's retry of an unacknowledged frame is delivered to the
 * application a second time. A MISSION_REQUEST the flight controller sent once arrived at the
 * GCS twice 15 ms apart, the GCS answered both, and the FC rejected the second item with
 * MAV_MISSION_INVALID_SEQUENCE; 3 of 9 mission uploads failed that way. A duplicated
 * COMMAND_LONG would *execute* twice - arm, takeoff, mode change - so this is a flight-safety
 * defect, not a nuisance. db_espnow_seq_rx_accept() is the rule that drops the repeat; see its
 * doc string for the classification and the window. Broadcast frames are never retried by the
 * MAC, so mode 0 cannot produce a duplicate and the rule never fires there - but it still runs,
 * and the host tests pin that a monotonic broadcast stream passes through untouched.
 *
 * Pure C, host-tested.
 */

#ifndef DB_ESP32_DB_ESPNOW_SEQ_SPACE_H
#define DB_ESP32_DB_ESPNOW_SEQ_SPACE_H

#include <stdbool.h>
#include <stdint.h>

#include "db_espnow_limits.h"

/* One addressed space per possible GND peer: the GND only addresses registered peers, and it
 * registers at most DB_ESPNOW_MAX_BROADCAST_PEERS, so the table never has to evict there. */
#define DB_ESPNOW_SEQ_ADDRESSED_SPACES DB_ESPNOW_MAX_BROADCAST_PEERS

/** Next-to-send sequence number of one addressed destination. */
typedef struct {
    bool in_use;
    uint8_t mac[DB_ESPNOW_MAC_ADDR_LEN];
    uint32_t next;
} db_espnow_seq_tx_slot_t;

/** Sender side: the counters a unit stamps into outgoing packet headers. */
typedef struct {
    bool split_addressed;       // false: one space for everything (AIR); true: per destination (GND)
    uint32_t broadcast_next;    // the broadcast space - and the only space when not split
    db_espnow_seq_tx_slot_t addressed[DB_ESPNOW_SEQ_ADDRESSED_SPACES];
    uint8_t evict_next;         // round-robin victim if the table is ever full
} db_espnow_seq_tx_t;

/**
 * Reset all counters to 0.
 *
 * @param tx Sender state
 * @param split_addressed true to keep a space per addressed destination (GND), false for one
 *                        space for everything (AIR, beacon)
 */
void db_espnow_seq_tx_init(db_espnow_seq_tx_t *tx, bool split_addressed);

/**
 * Counter to stamp into a packet going to dest, and to advance once esp_now_send() accepted it.
 *
 * With split_addressed false this is always the single counter. With it true, an addressed
 * destination seen for the first time gets a fresh space starting at 0; if all
 * DB_ESPNOW_SEQ_ADDRESSED_SPACES are taken (impossible on a GND, see above) one is recycled
 * round-robin, which its receiver sees as a sequence reset - the same thing it sees when the
 * sender reboots, and handles the same way.
 *
 * @param tx Sender state
 * @param dest Destination MAC, or NULL for broadcast
 * @return Pointer to the counter (never NULL unless tx is NULL)
 */
uint32_t *db_espnow_seq_tx_counter(db_espnow_seq_tx_t *tx, const uint8_t *dest);

/**
 * The sequence number after seq. Wraps UINT32_MAX to 0, as the firmware always has.
 *
 * @param seq Current sequence number
 * @return Next sequence number
 */
uint32_t db_espnow_seq_next(uint32_t seq);

/** Receiver side: one sequence space being tracked for loss. */
typedef struct {
    bool initialised;       // false until the first packet of this space is seen
    uint8_t dup_run;        // length of the current ascending run of duplicate classifications (0 = none)
    uint32_t last_seq;      // last sequence number seen in this space
    uint32_t last_dup_seq;  // the sequence number of the previous duplicate classification (valid if dup_run > 0)
    uint32_t last_new_ms;   // when the last accepted packet arrived (valid once initialised)
} db_espnow_seq_rx_t;

/* How many consecutive duplicate classifications, each exactly one above the previous, make a
 * SENDER RESTART rather than MAC-layer retries.
 *
 * A MAC retry is an isolated repeat: usually seq == last_seq, and a retry storm repeats that SAME
 * number, which never ascends and so never builds a run. A sender that rebooted restarts at 0 and
 * counts 0, 1, 2, ... - an ascending run, even while it is still inside DB_ESPNOW_SEQ_DUP_WINDOW
 * of the receiver's `last_seq`. Three in a row (run reaches this value) is taken as a restart:
 * the space is resynchronised through db_espnow_seq_rx_update()'s backward branch, so a restart
 * inside the window costs at most DB_ESPNOW_SEQ_RESTART_RUN - 1 = 2 dropped frames instead of
 * up to 32. 3 rather than 2 so that a single stray pair of adjacent late numbers cannot trigger it. */
#define DB_ESPNOW_SEQ_RESTART_RUN 3U

/* Receiver spaces the GND keeps for the units it hears: one per possible entry of
 * db_esp_now_clients_list_t, indexed exactly as update_peer_list() indexes that list.
 *
 * WHY THESE LIVE OUTSIDE THE TRANSMITTED STRUCT. The GND's per-peer state used to be the
 * uint16_t last_seq_num field of db_esp_now_bpeer_info_t, which rides in the 211-byte
 * internal-telemetry frame; the receiving AIR checks that frame's length against
 * sizeof(db_esp_now_clients_list_t) exactly. Widening the field to hold a 32-bit sequence
 * number would add 19 x 2 bytes and push the frame past the 215 B ESP-NOW payload limit,
 * breaking it for every unit. So the sequence state is GND-local and the wire format is
 * untouched - see db_esp_now.h at last_seq_num. */
#define DB_ESPNOW_SEQ_PEER_SPACES DB_ESPNOW_MAX_BROADCAST_PEERS

/** What one received sequence number meant. */
typedef enum {
    DB_ESPNOW_SEQ_RX_FIRST = 0,     // first packet of this space: adopted, nothing counted
    DB_ESPNOW_SEQ_RX_FORWARD = 1,   // advanced; any gap was added to the loss total
    DB_ESPNOW_SEQ_RX_BACKWARD = 2,  // not greater than the last: sender reset or replay; total cleared
    DB_ESPNOW_SEQ_RX_DUPLICATE = 3, // already seen (or a reorder within the window): DROP, state untouched
} db_espnow_seq_rx_result_t;

/* How far below `last_seq` a sequence number is still taken for a repeat of something already
 * delivered rather than for a sender that restarted at 0.
 *
 * WHY 32. One would be enough for the mechanism actually measured: the transmit path is
 * single-flight (db_espnow_tx_path.c - one packet in the air at a time, the next leaves only
 * after the send callback for this one), so the MAC's retry of frame N always completes before
 * N+1 is handed to the radio, and a duplicate therefore arrives while `last_seq` is still N.
 * The window is 32 so the rule does not depend on that invariant holding forever: it absorbs a
 * duplicate delayed behind up to 32 newer frames, which is what any future pipelining or
 * driver-level reordering could produce.
 *
 * WHY NOT LARGER. A wide window is more state to be wrong about: anything below
 * `last_seq - 32` is a restart and is accepted outright, which is why the rule can never deafen
 * a receiver permanently. A restart INSIDE the window is caught by the ascending-run heuristic
 * (DB_ESPNOW_SEQ_RESTART_RUN), so the window no longer sets the cost of a reboot. */
#define DB_ESPNOW_SEQ_DUP_WINDOW 32U

/* How long after the last accepted packet a repeat can still be a MAC-layer retry.
 *
 * A retry follows its original within milliseconds: the transmit path is single-flight and gives
 * up on a frame after the send-callback timeout. A sender that restarted has been silent for its
 * whole boot, so a number that looks already seen, arriving after a longer silence than this, is
 * the restarted sender's new counter. Without this rule the first DB_ESPNOW_SEQ_RESTART_RUN - 1
 * commands after a GND restart were dropped here while the GND counted them as delivered
 * (LINK-17, measured 2026-12-28).
 *
 * The run rule stays for a restart whose silence was hidden, e.g. behind a stalled receiver. */
#define DB_ESPNOW_SEQ_RETRY_MAX_MS 500U

/**
 * Account one received sequence number against a space and a saturating 16-bit loss total.
 *
 * Exactly the rule the AIR's uplink loss counter has used since it existed: the first packet
 * is adopted (an AIR powered up beside a running GND must not count its history as lost); a
 * forward jump adds the gap, saturating at UINT16_MAX because the GCS reads a delta and a pinned
 * counter still reads as "losing everything"; anything not greater - a sender reboot or a replay
 * - clears the total and resynchronises, keeping the link usable.
 *
 * THIS IS THE ACCOUNTING PRIMITIVE, NOT THE RECEIVE RULE. It has no concept of a duplicate and
 * always accepts. The firmware's receive path calls db_espnow_seq_rx_accept() instead, which
 * classifies first and delegates here only for a packet it accepts. Kept separate so the loss
 * arithmetic stays one small function with its own tests.
 *
 * @param rx Space state
 * @param seq Sequence number just received in this space
 * @param lost_total Loss total to update (shared between spaces by the caller)
 * @return What the number meant
 */
db_espnow_seq_rx_result_t db_espnow_seq_rx_update(db_espnow_seq_rx_t *rx, uint32_t seq, uint16_t *lost_total);

/**
 * Forget a space, so the next packet seen in it is adopted instead of compared.
 *
 * Needed wherever a space is (re)attached to a sender: the GND's per-peer spaces are an array
 * indexed by peer slot, and a slot handed to a different unit must not inherit the previous
 * one's sequence number - that would count the difference between two unrelated counters as
 * loss, which is the very bug adopt-the-first-packet exists to prevent.
 *
 * @param rx Space state (NULL is ignored)
 */
void db_espnow_seq_rx_reset(db_espnow_seq_rx_t *rx);

/**
 * Decide whether a received packet is new, and account it if it is. THE DE-DUPLICATION RULE.
 *
 * This is db_espnow_seq_rx_update() with the one case it used to wave through turned into a
 * drop. Per space, because the spaces are independent counters and the same number legitimately
 * appears in each:
 *
 *   - space not yet initialised  -> DB_ESPNOW_SEQ_RX_FIRST, adopted, nothing counted (unchanged)
 *   - seq > last                 -> DB_ESPNOW_SEQ_RX_FORWARD, accepted, the gap counted as loss
 *   - seq == last                -> DB_ESPNOW_SEQ_RX_DUPLICATE, DROPPED. This is the case the
 *                                   2026-11-15 measurement produced: the transmit path is
 *                                   single-flight, so a MAC-layer retry of frame N is delivered
 *                                   again before N+1 has been sent.
 *   - last - seq <= window       -> DB_ESPNOW_SEQ_RX_DUPLICATE, DROPPED: a repeat of an older
 *                                   frame, or a reorder. See DB_ESPNOW_SEQ_DUP_WINDOW.
 *   - either of those two, but more than DB_ESPNOW_SEQ_RETRY_MAX_MS after the last accepted
 *     packet                     -> DB_ESPNOW_SEQ_RX_BACKWARD, ACCEPTED: too late to be a retry,
 *                                   so the sender restarted.
 *   - seq further below last     -> DB_ESPNOW_SEQ_RX_BACKWARD, ACCEPTED and resynchronised, the
 *                                   loss total cleared: the sender rebooted and restarted its
 *                                   counter, exactly as before. Also covers the 32-bit wrap.
 *
 * A dropped duplicate leaves the space and the loss total completely untouched: it is not a
 * loss, it must not clear the total (which a backward step does), and it must not move
 * `last_seq` - so the loss arithmetic of the packets around it is unaffected.
 *
 * SECURITY. Dropping repeats strictly improves the AES/GCM replay position: a frame that
 * decrypted and authenticated correctly but carries a sequence number already seen is exactly
 * what a replay looks like, and the firmware now acts on that instead of only logging
 * "packet may be part of a replay attack" and forwarding it. A genuine restart is still
 * accepted, so the receiver can never be deafened by a sender that reboots - the deliberate
 * trade this rule keeps from the old code. The same trade applies to the time rule: a recorded
 * packet replayed after a silence is accepted, as one from further back always was. This rule
 * stops retries, it is not replay protection.
 *
 * REBOOT INSIDE THE WINDOW, WITHOUT A VISIBLE SILENCE. A sender that restarts while this space's `last_seq` is still within
 * DB_ESPNOW_SEQ_DUP_WINDOW of its new numbers restarts INSIDE the duplicate window. Its frames
 * would look like duplicates, so the rule distinguishes the two shapes: a MAC retry is an
 * isolated repeat (seq == last_seq, and a retry storm repeats the SAME number), a restart is an
 * ASCENDING RUN. The space remembers the previous duplicate-classified number and the length of
 * the current run; a duplicate exactly one above the previous one extends the run, anything else
 * starts a new run of 1. When the run reaches DB_ESPNOW_SEQ_RESTART_RUN (3) it is a restart: the
 * run state is cleared and the packet falls through to db_espnow_seq_rx_update(), which
 * resynchronises through its backward branch. The loss is bounded at 2 frames, once. Any
 * non-duplicate classification clears the run.
 *
 * THE ONE PATTERN THIS CAN GET WRONG: three late MAC retries of three DIFFERENT frames arriving
 * in ascending order (say N-3, N-2, N-1 after N) would look like a restart and rewind the space
 * backwards - the next real frames would then be counted as FORWARD with a spurious gap, and the
 * three retries would be forwarded as new. That is not reachable in practice: the transmit path
 * is single-flight (db_espnow_tx_path.c - one esp_now_send() at a time, the next only after the
 * send callback), so every retry of frame N finishes before frame N+1 is handed to the radio and
 * a retry can only ever repeat the CURRENT last_seq - the same number again, never an ascending
 * sequence of older ones.
 *
 * WHERE THE OLD COST STILL APPLIES. The run has to be CONSECUTIVE, so a restart inside the
 * window on a link that is losing frames may never build one: a sender restarting at 0 whose
 * frames arrive 1, 3, 6, 7 restarts the run at every gap, and the space only recovers when the
 * new numbering passes `last_seq` - the pre-2026-11-15 cost of up to 32 frames, once. That is
 * accepted deliberately. The alternative predicate, "any duplicate above the previous one",
 * would fix it and introduce something worse: in mode 1 at range, independent retry duplicates
 * of DIFFERENT frames arrive scattered and ascending, so three of them in a row would rewind a
 * healthy space, corrupt its loss arithmetic and forward a duplicate - the very defect this
 * file exists to stop. A rare reboot costing a few more frames is the better side to err on.
 *
 * @param rx Space state
 * @param seq Sequence number just received in this space
 * @param now_ms Current time in milliseconds; may wrap
 * @param lost_total Loss total to update (shared between spaces by the caller); untouched for a
 *                   duplicate
 * @return What the number meant. The caller MUST drop the packet on
 *         DB_ESPNOW_SEQ_RX_DUPLICATE and may forward it on every other value.
 */
db_espnow_seq_rx_result_t db_espnow_seq_rx_accept(db_espnow_seq_rx_t *rx, uint32_t seq, uint32_t now_ms,
                                                  uint16_t *lost_total);

/**
 * db_espnow_seq_rx_accept() over one entry of an array of spaces, for the GND's per-peer spaces.
 *
 * The index is the one update_peer_list() returned, including its negative error value, and an
 * index outside the array is ignored rather than trusted - the peer list and this array must
 * agree in length, and if they ever stop agreeing the failure should be "no accounting" and not
 * a write past the array. An ignored index returns DB_ESPNOW_SEQ_RX_FIRST, i.e. "no accounting, do not
 * drop" - failing open is right here, because failing closed would silently stop forwarding a
 * peer's traffic if the two arrays ever stopped agreeing in length.
 *
 * @param spaces Array of per-peer spaces
 * @param space_count Number of entries in spaces
 * @param index Peer slot, as returned by update_peer_list() (negative = no peer)
 * @param seq Sequence number just received from that peer
 * @param now_ms Current time in milliseconds; may wrap
 * @param lost_total That peer's saturating 16-bit loss total
 * @return What the number meant; DB_ESPNOW_SEQ_RX_FIRST for an ignored index
 */
db_espnow_seq_rx_result_t db_espnow_seq_rx_accept_peer(db_espnow_seq_rx_t *spaces, uint8_t space_count,
                                                      int16_t index, uint32_t seq, uint32_t now_ms,
                                                      uint16_t *lost_total);

/**
 * Whether a classification means "do not forward this packet".
 *
 * One place to ask the question, so a role that forgets to drop is a missing call rather than a
 * missing enum value.
 *
 * @param result A db_espnow_seq_rx_accept() result
 * @return true if the packet is a duplicate and must be dropped
 */
static inline bool db_espnow_seq_rx_is_duplicate(const db_espnow_seq_rx_result_t result) {
    return result == DB_ESPNOW_SEQ_RX_DUPLICATE;
}

#endif // DB_ESP32_DB_ESPNOW_SEQ_SPACE_H
