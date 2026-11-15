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

#include "db_espnow_sysid_map.h"

/**
 * Whether a MAC can be one unit's address: not a group address (I/G bit of the first octet,
 * which also covers the all-ones broadcast MAC) and not all zero.
 *
 * Same rule as the ADDRESSED_DATA destination check in db_espnow_frame_class.c, for the same
 * reason: a destination that no single unit answers to must never be learnt as one.
 *
 * @param mac MAC to test
 * @return true for a plausible individual address
 */
static bool db_espnow_sysid_mac_is_individual(const uint8_t *mac) {
    if ((mac[0] & 0x01U) != 0U) {
        return false;
    }
    for (uint8_t i = 0; i < DB_ESPNOW_MAC_ADDR_LEN; i++) {
        if (mac[i] != 0U) {
            return true;
        }
    }
    return false;
}

/**
 * See db_espnow_sysid_map.h.
 *
 * @param map Table
 */
void db_espnow_sysid_map_init(db_espnow_sysid_map_t *map) {
    if (map == NULL) {
        return;
    }
    memset(map, 0, sizeof(*map));
}

/**
 * See db_espnow_sysid_map.h.
 *
 * @param map Table
 * @param sysid System id
 * @param mac MAC it was heard from
 * @return true if the table now maps sysid to mac
 */
bool db_espnow_sysid_map_learn(db_espnow_sysid_map_t *map, const uint8_t sysid, const uint8_t *mac) {
    if (map == NULL || mac == NULL || sysid == 0U || !db_espnow_sysid_mac_is_individual(mac)) {
        return false;
    }
    db_espnow_sysid_entry_t *slot = NULL;
    for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
        if (map->entries[i].sysid == sysid) {
            slot = &map->entries[i];    // known sysid: overwrite, the unit may have been swapped
            break;
        }
    }
    if (slot == NULL) {
        for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
            if (map->entries[i].sysid == 0U) {
                slot = &map->entries[i];
                break;
            }
        }
    }
    if (slot == NULL) {
        slot = &map->entries[map->evict_next];
        map->evict_next = (uint8_t) ((map->evict_next + 1U) % DB_ESPNOW_SYSID_MAP_SIZE);
    }
    slot->sysid = sysid;
    memcpy(slot->mac, mac, DB_ESPNOW_MAC_ADDR_LEN);
    return true;
}

/**
 * See db_espnow_sysid_map.h.
 *
 * @param map Table
 * @param sysid System id
 * @return Stored MAC or NULL
 */
const uint8_t *db_espnow_sysid_map_lookup(const db_espnow_sysid_map_t *map, const uint8_t sysid) {
    if (map == NULL || sysid == 0U) {
        return NULL;
    }
    for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
        if (map->entries[i].sysid == sysid) {
            return map->entries[i].mac;
        }
    }
    return NULL;
}

/**
 * See db_espnow_sysid_map.h.
 *
 * @param map Table
 * @param sysid System id
 * @return true if an entry was dropped
 */
bool db_espnow_sysid_map_forget_sysid(db_espnow_sysid_map_t *map, const uint8_t sysid) {
    if (map == NULL || sysid == 0U) {
        return false;
    }
    for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
        if (map->entries[i].sysid == sysid) {
            memset(&map->entries[i], 0, sizeof(map->entries[i]));
            return true;
        }
    }
    return false;
}

/**
 * See db_espnow_sysid_map.h.
 *
 * @param map Table
 * @param mac MAC to forget
 * @return Number of entries dropped
 */
uint8_t db_espnow_sysid_map_forget_mac(db_espnow_sysid_map_t *map, const uint8_t *mac) {
    if (map == NULL || mac == NULL) {
        return 0U;
    }
    uint8_t dropped = 0U;
    for (uint8_t i = 0; i < DB_ESPNOW_SYSID_MAP_SIZE; i++) {
        if (map->entries[i].sysid != 0U &&
            memcmp(map->entries[i].mac, mac, DB_ESPNOW_MAC_ADDR_LEN) == 0) {
            memset(&map->entries[i], 0, sizeof(map->entries[i]));
            dropped++;
        }
    }
    return dropped;
}
