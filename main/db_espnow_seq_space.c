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

#include <stddef.h>
#include <string.h>

#include "db_espnow_seq_space.h"

/**
 * See db_espnow_seq_space.h.
 *
 * @param tx Sender state
 * @param split_addressed Keep a space per addressed destination
 */
void db_espnow_seq_tx_init(db_espnow_seq_tx_t *tx, const bool split_addressed) {
    if (tx == NULL) {
        return;
    }
    memset(tx, 0, sizeof(*tx));
    tx->split_addressed = split_addressed;
}

/**
 * See db_espnow_seq_space.h.
 *
 * @param tx Sender state
 * @param dest Destination MAC or NULL for broadcast
 * @return Pointer to the counter
 */
uint32_t *db_espnow_seq_tx_counter(db_espnow_seq_tx_t *tx, const uint8_t *dest) {
    if (tx == NULL) {
        return NULL;
    }
    if (dest == NULL || !tx->split_addressed) {
        return &tx->broadcast_next;
    }
    for (uint8_t i = 0; i < DB_ESPNOW_SEQ_ADDRESSED_SPACES; i++) {
        if (tx->addressed[i].in_use && memcmp(tx->addressed[i].mac, dest, DB_ESPNOW_MAC_ADDR_LEN) == 0) {
            return &tx->addressed[i].next;
        }
    }
    db_espnow_seq_tx_slot_t *slot = NULL;
    for (uint8_t i = 0; i < DB_ESPNOW_SEQ_ADDRESSED_SPACES; i++) {
        if (!tx->addressed[i].in_use) {
            slot = &tx->addressed[i];
            break;
        }
    }
    if (slot == NULL) {
        slot = &tx->addressed[tx->evict_next];
        tx->evict_next = (uint8_t) ((tx->evict_next + 1U) % DB_ESPNOW_SEQ_ADDRESSED_SPACES);
    }
    slot->in_use = true;
    memcpy(slot->mac, dest, DB_ESPNOW_MAC_ADDR_LEN);
    slot->next = 0;
    return &slot->next;
}

/**
 * See db_espnow_seq_space.h.
 *
 * @param seq Current sequence number
 * @return Next sequence number
 */
uint32_t db_espnow_seq_next(const uint32_t seq) {
    return seq < UINT32_MAX ? seq + 1U : 0U;
}

/**
 * See db_espnow_seq_space.h.
 *
 * @param rx Space state
 * @param seq Received sequence number
 * @param lost_total Loss total to update
 * @return What the number meant
 */
db_espnow_seq_rx_result_t db_espnow_seq_rx_update(db_espnow_seq_rx_t *rx, const uint32_t seq, uint16_t *lost_total) {
    if (rx == NULL || lost_total == NULL) {
        return DB_ESPNOW_SEQ_RX_FIRST;
    }
    db_espnow_seq_rx_result_t result;
    if (!rx->initialised) {
        rx->initialised = true;
        result = DB_ESPNOW_SEQ_RX_FIRST;
    } else if (seq > rx->last_seq) {
        const uint32_t lost = (uint32_t) *lost_total + (seq - rx->last_seq - 1U);
        *lost_total = (lost > UINT16_MAX) ? UINT16_MAX : (uint16_t) lost;
        result = DB_ESPNOW_SEQ_RX_FORWARD;
    } else {
        *lost_total = 0;
        result = DB_ESPNOW_SEQ_RX_BACKWARD;
    }
    rx->last_seq = seq;
    return result;
}

/**
 * See db_espnow_seq_space.h.
 *
 * @param rx Space state
 */
void db_espnow_seq_rx_reset(db_espnow_seq_rx_t *rx) {
    if (rx == NULL) {
        return;
    }
    rx->initialised = false;
    rx->last_seq = 0;
    rx->dup_run = 0;
    rx->last_dup_seq = 0;
}

/**
 * See db_espnow_seq_space.h.
 *
 * @param spaces Array of per-peer spaces
 * @param space_count Entries in spaces
 * @param index Peer slot (negative = no peer)
 * @param seq Received sequence number
 * @param lost_total That peer's loss total
 * @return What the number meant
 */
db_espnow_seq_rx_result_t db_espnow_seq_rx_update_peer(db_espnow_seq_rx_t *spaces, const uint8_t space_count,
                                                      const int16_t index, const uint32_t seq,
                                                      uint16_t *lost_total) {
    if (spaces == NULL || index < 0 || (uint16_t) index >= (uint16_t) space_count) {
        return DB_ESPNOW_SEQ_RX_FIRST;
    }
    return db_espnow_seq_rx_update(&spaces[index], seq, lost_total);
}

/**
 * See db_espnow_seq_space.h.
 *
 * @param rx Space state
 * @param seq Received sequence number
 * @param lost_total Loss total to update; untouched for a duplicate
 * @return What the number meant
 */
db_espnow_seq_rx_result_t db_espnow_seq_rx_accept(db_espnow_seq_rx_t *rx, const uint32_t seq, uint16_t *lost_total) {
    if (rx == NULL || lost_total == NULL) {
        /* Nothing to compare against: the same "could not account" answer db_espnow_seq_rx_update
         * gives, and deliberately not a drop - a missing space must not stop forwarding data. */
        return DB_ESPNOW_SEQ_RX_FIRST;
    }
    if (rx->initialised && seq <= rx->last_seq && (rx->last_seq - seq) <= DB_ESPNOW_SEQ_DUP_WINDOW) {
        /* Duplicate candidate: extend the ascending run if this is exactly one above the previous
         * duplicate, else start a new run. A same-number retry storm never ascends. */
        if (rx->dup_run > 0U && seq == rx->last_dup_seq + 1U) {
            rx->dup_run++;
        } else {
            rx->dup_run = 1U;
        }
        rx->last_dup_seq = seq;
        if (rx->dup_run < DB_ESPNOW_SEQ_RESTART_RUN) {
            /* Already delivered (seq == last_seq is the measured MAC-retry case) or a reorder
             * inside the window. Return WITHOUT touching rx->last_seq or *lost_total: a duplicate
             * is not a loss, and letting it clear the total or rewind last_seq would corrupt the
             * loss arithmetic of the real packets around it. */
            return DB_ESPNOW_SEQ_RX_DUPLICATE;
        }
        /* An ascending run of duplicates is a sender that restarted inside the window: forget the
         * run and fall through to resynchronise via update()'s backward branch. */
    }
    rx->dup_run = 0U;
    rx->last_dup_seq = 0U;
    return db_espnow_seq_rx_update(rx, seq, lost_total);
}

/**
 * See db_espnow_seq_space.h.
 *
 * @param spaces Array of per-peer spaces
 * @param space_count Entries in spaces
 * @param index Peer slot (negative = no peer)
 * @param seq Received sequence number
 * @param lost_total That peer's loss total
 * @return What the number meant
 */
db_espnow_seq_rx_result_t db_espnow_seq_rx_accept_peer(db_espnow_seq_rx_t *spaces, const uint8_t space_count,
                                                      const int16_t index, const uint32_t seq,
                                                      uint16_t *lost_total) {
    if (spaces == NULL || index < 0 || (uint16_t) index >= (uint16_t) space_count) {
        return DB_ESPNOW_SEQ_RX_FIRST;
    }
    return db_espnow_seq_rx_accept(&spaces[index], seq, lost_total);
}
