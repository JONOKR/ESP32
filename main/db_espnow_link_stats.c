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

#include <string.h>

#include "db_espnow_link_stats.h"

db_link_stats_counters_t db_link_stats = {0};

/**
 * Atomically load one counter.
 *
 * @param counter Counter to read
 * @return Its current value
 */
static uint32_t db_link_stats_load(const uint32_t *counter) {
    return __atomic_load_n(counter, __ATOMIC_RELAXED);
}

/**
 * See db_espnow_link_stats.h.
 *
 * @param src Counters to read
 * @param dst Destination snapshot
 */
void db_link_stats_snapshot(const db_link_stats_counters_t *src, db_link_stats_counters_t *dst) {
    if (src == NULL || dst == NULL) {
        return;
    }
    /* Clear first so the struct's padding bytes are deterministic (zero) in the snapshot. */
    memset(dst, 0, sizeof(*dst));
    dst->sent_broadcast = db_link_stats_load(&src->sent_broadcast);
    dst->sent_addressed = db_link_stats_load(&src->sent_addressed);
    dst->addressed_delivered = db_link_stats_load(&src->addressed_delivered);
    dst->addressed_failed = db_link_stats_load(&src->addressed_failed);
    dst->broadcast_failed = db_link_stats_load(&src->broadcast_failed);
    dst->send_error = db_link_stats_load(&src->send_error);
    dst->drop_send_queue_full = db_link_stats_load(&src->drop_send_queue_full);
    dst->drop_uart_queue_full = db_link_stats_load(&src->drop_uart_queue_full);
    dst->drop_rx_queue_full = db_link_stats_load(&src->drop_rx_queue_full);
    dst->drop_alloc_fail = db_link_stats_load(&src->drop_alloc_fail);
    dst->send_cb_timeout = db_link_stats_load(&src->send_cb_timeout);
    dst->send_cb_late = db_link_stats_load(&src->send_cb_late);
    dst->drop_duplicate = db_link_stats_load(&src->drop_duplicate);
    dst->dup_source_count = __atomic_load_n(&src->dup_source_count, __ATOMIC_RELAXED);
    for (uint8_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) {
        /* Acquire pairs with the release fence in db_link_stats_record_duplicate(): a non-zero
         * count means the MAC bytes written before it are visible, so copy the MAC after it. */
        const uint32_t n = __atomic_load_n(&src->dup_sources[i].duplicates, __ATOMIC_ACQUIRE);
        if (n == 0U) {
            memset(dst->dup_sources[i].mac, 0, DB_ESPNOW_MAC_ADDR_LEN);
        } else {
            memcpy(dst->dup_sources[i].mac, src->dup_sources[i].mac, DB_ESPNOW_MAC_ADDR_LEN);
        }
        dst->dup_sources[i].duplicates = n;
    }
}

/**
 * See db_espnow_link_stats.h.
 *
 * @param counters Counters to update
 * @param src_mac Source MAC of the dropped duplicate
 */
void db_link_stats_record_duplicate(db_link_stats_counters_t *counters, const uint8_t *src_mac) {
    if (counters == NULL) {
        return;
    }
    db_link_stats_inc(&counters->drop_duplicate);
    if (src_mac == NULL) {
        return;
    }
    for (uint8_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) {
        db_link_stats_dup_entry_t *e = &counters->dup_sources[i];
        const uint32_t n = __atomic_load_n(&e->duplicates, __ATOMIC_ACQUIRE);
        if (n != 0U && memcmp(e->mac, src_mac, DB_ESPNOW_MAC_ADDR_LEN) == 0) {
            __atomic_store_n(&e->duplicates, n + 1U, __ATOMIC_RELEASE);   // single writer: no RMW race
            return;
        }
    }
    const uint8_t seen = __atomic_load_n(&counters->dup_source_count, __ATOMIC_RELAXED);
    if (seen < UINT8_MAX) {
        __atomic_store_n(&counters->dup_source_count, (uint8_t) (seen + 1U), __ATOMIC_RELAXED);
    }
    for (uint8_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) {
        db_link_stats_dup_entry_t *e = &counters->dup_sources[i];
        if (__atomic_load_n(&e->duplicates, __ATOMIC_RELAXED) == 0U) {
            /* Claim: the MAC first, a release fence, then the count that makes the slot visible. A
             * reader that sees count != 0 (acquire) therefore always sees the whole MAC. */
            memcpy(e->mac, src_mac, DB_ESPNOW_MAC_ADDR_LEN);
            __atomic_thread_fence(__ATOMIC_RELEASE);
            __atomic_store_n(&e->duplicates, 1U, __ATOMIC_RELAXED);
            return;
        }
    }
    /* Table full: only dup_source_count rose, above. */
}

/**
 * Write a 32-bit value little-endian.
 *
 * @param out Destination, at least 4 bytes
 * @param value Value to write
 */
static void db_link_stats_put_u32(uint8_t *out, const uint32_t value) {
    out[0] = (uint8_t) (value & 0xFFU);
    out[1] = (uint8_t) ((value >> 8) & 0xFFU);
    out[2] = (uint8_t) ((value >> 16) & 0xFFU);
    out[3] = (uint8_t) ((value >> 24) & 0xFFU);
}

/**
 * Read a little-endian 32-bit value.
 *
 * @param in Source, at least 4 bytes
 * @return The decoded value
 */
static uint32_t db_link_stats_get_u32(const uint8_t *in) {
    return (uint32_t) in[0] | ((uint32_t) in[1] << 8) | ((uint32_t) in[2] << 16) | ((uint32_t) in[3] << 24);
}

/**
 * See db_espnow_link_stats.h. The order of the put_u32 calls below IS the wire format; keep
 * it in step with the table in the header and with test/db_espnow_link_stats_test.c.
 *
 * @param report Report to serialise
 * @param out Output buffer
 * @param out_len Size of the output buffer
 * @return Bytes written, or 0 on error
 */
size_t db_link_stats_pack(const db_link_stats_report_t *report, uint8_t *out, size_t out_len) {
    if (report == NULL || out == NULL || out_len < DB_LINK_STATS_LEN) {
        return 0;
    }
    const db_link_stats_counters_t *c = &report->counters;
    out[0] = DB_LINK_STATS_VERSION;
    out[1] = report->role;
    memcpy(&out[2], report->mac, DB_ESPNOW_MAC_ADDR_LEN);
    out[8] = report->espnow_unicast;
    out[9] = report->espnow_rate;
    db_link_stats_put_u32(&out[10], report->uptime_ms);
    db_link_stats_put_u32(&out[14], c->sent_broadcast);
    db_link_stats_put_u32(&out[18], c->sent_addressed);
    db_link_stats_put_u32(&out[22], c->addressed_delivered);
    db_link_stats_put_u32(&out[26], c->addressed_failed);
    db_link_stats_put_u32(&out[30], c->broadcast_failed);
    db_link_stats_put_u32(&out[34], c->send_error);
    db_link_stats_put_u32(&out[38], c->drop_send_queue_full);
    db_link_stats_put_u32(&out[42], c->drop_uart_queue_full);
    db_link_stats_put_u32(&out[46], c->drop_rx_queue_full);
    db_link_stats_put_u32(&out[50], c->drop_alloc_fail);
    db_link_stats_put_u32(&out[54], c->send_cb_timeout);
    db_link_stats_put_u32(&out[58], c->send_cb_late);
    db_link_stats_put_u32(&out[62], c->drop_duplicate);
    out[DB_LINK_STATS_DUP_OFFSET] = c->dup_source_count;
    out[DB_LINK_STATS_DUP_OFFSET + 1U] = DB_LINK_STATS_DUP_SOURCES;
    for (uint8_t i = 0; i < DB_LINK_STATS_DUP_SOURCES; i++) {
        uint8_t *e = &out[DB_LINK_STATS_DUP_OFFSET + 2U + (size_t) i * DB_LINK_STATS_DUP_ENTRY_LEN];
        memcpy(e, c->dup_sources[i].mac, DB_ESPNOW_MAC_ADDR_LEN);
        db_link_stats_put_u32(&e[6], c->dup_sources[i].duplicates);
    }
    /* Boot diagnostics, appended 2026-11-22 after the table, so the table's end is their offset. */
    out[DB_LINK_STATS_RESET_OFFSET] = report->reset_reason;
    db_link_stats_put_u32(&out[DB_LINK_STATS_RESET_OFFSET + 1U], report->min_free_heap);
    return DB_LINK_STATS_LEN;
}

/**
 * See db_espnow_link_stats.h.
 *
 * @param in Received payload
 * @param in_len Its length
 * @param report Output
 * @return true if accepted
 */
bool db_link_stats_unpack(const uint8_t *in, size_t in_len, db_link_stats_report_t *report) {
    if (in == NULL || report == NULL || in_len < DB_LINK_STATS_V1_LEN || in[0] != DB_LINK_STATS_VERSION) {
        return false;
    }
    db_link_stats_counters_t *c = &report->counters;
    report->role = in[1];
    memcpy(report->mac, &in[2], DB_ESPNOW_MAC_ADDR_LEN);
    report->espnow_unicast = in[8];
    report->espnow_rate = in[9];
    report->uptime_ms = db_link_stats_get_u32(&in[10]);
    c->sent_broadcast = db_link_stats_get_u32(&in[14]);
    c->sent_addressed = db_link_stats_get_u32(&in[18]);
    c->addressed_delivered = db_link_stats_get_u32(&in[22]);
    c->addressed_failed = db_link_stats_get_u32(&in[26]);
    c->broadcast_failed = db_link_stats_get_u32(&in[30]);
    c->send_error = db_link_stats_get_u32(&in[34]);
    c->drop_send_queue_full = db_link_stats_get_u32(&in[38]);
    c->drop_uart_queue_full = db_link_stats_get_u32(&in[42]);
    c->drop_rx_queue_full = db_link_stats_get_u32(&in[46]);
    c->drop_alloc_fail = db_link_stats_get_u32(&in[50]);
    c->send_cb_timeout = db_link_stats_get_u32(&in[54]);
    c->send_cb_late = db_link_stats_get_u32(&in[58]);
    /* Appended field: a report from a unit on firmware older than 2026-11-15 stops at 62 bytes,
     * and the append-only rule says a missing field reads as zero rather than rejecting the
     * report. Written explicitly because the caller does not have to clear the struct. */
    c->drop_duplicate = (in_len >= DB_LINK_STATS_DUP_OFFSET) ? db_link_stats_get_u32(&in[62]) : 0U;
    /* Duplicate-source table: absent (empty) below 68 bytes; otherwise read the slot count from
     * the record and clamp it to both our table size and the whole entries actually present. */
    c->dup_source_count = 0U;
    memset(c->dup_sources, 0, sizeof(c->dup_sources));
    if (in_len >= DB_LINK_STATS_DUP_OFFSET + 2U) {
        c->dup_source_count = in[DB_LINK_STATS_DUP_OFFSET];
        size_t slots = in[DB_LINK_STATS_DUP_OFFSET + 1U];
        const size_t present = (in_len - (DB_LINK_STATS_DUP_OFFSET + 2U)) / DB_LINK_STATS_DUP_ENTRY_LEN;
        if (slots > present) {
            slots = present;
        }
        if (slots > DB_LINK_STATS_DUP_SOURCES) {
            slots = DB_LINK_STATS_DUP_SOURCES;
        }
        for (size_t i = 0; i < slots; i++) {
            const uint8_t *e = &in[DB_LINK_STATS_DUP_OFFSET + 2U + i * DB_LINK_STATS_DUP_ENTRY_LEN];
            memcpy(c->dup_sources[i].mac, e, DB_ESPNOW_MAC_ADDR_LEN);
            c->dup_sources[i].duplicates = db_link_stats_get_u32(&e[6]);
        }
    }
    /* Boot diagnostics, appended 2026-11-22 AFTER the variable-length table, so their offset follows
     * from the slot count THIS RECORD declared. Deliberately the raw byte and not the `slots` value
     * clamped above: the sender laid its bytes out using its own count, so clamping to our table
     * size would read the wrong offset from a unit with a bigger one. Using
     * DB_LINK_STATS_RESET_OFFSET here would be the same bug - that constant is only where *this*
     * firmware puts them. A record from older firmware stops before both fields and they read as
     * zero, which for reset_reason is ESP_RST_UNKNOWN: an honest answer rather than a wrong one. */
    report->reset_reason = 0U;
    report->min_free_heap = 0U;
    if (in_len >= DB_LINK_STATS_DUP_OFFSET + 2U) {
        const size_t boot_off = (size_t) DB_LINK_STATS_DUP_OFFSET + 2U +
                                (size_t) in[DB_LINK_STATS_DUP_OFFSET + 1U] * DB_LINK_STATS_DUP_ENTRY_LEN;
        if (boot_off < in_len) {
            report->reset_reason = in[boot_off];
            /* min_free_heap byte by byte, absent bytes read as zero per the append-only rule. That
             * is the EVERYDAY case here, not an edge case: MAVLink v2 trims trailing zero bytes,
             * and a healthy unit's heap low-water mark is a six-figure number whose top byte is
             * zero - so the record actually on the wire is 112 bytes, not 113. Reading the u32
             * all-or-nothing would report 0 almost every time and the field would look dead. */
            for (size_t i = 0; i < 4U; i++) {
                const size_t k = boot_off + 1U + i;
                if (k < in_len) {
                    report->min_free_heap |= (uint32_t) in[k] << (8U * i);
                }
            }
        }
    }
    return true;
}
