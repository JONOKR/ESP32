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
 * Which radio unit a MAVLink system id lives behind: the GND's sysid -> MAC table.
 *
 * THE PROBLEM, measured on 2026-11-14 (memory.md 5.7). In ESPNOW_UNICAST mode 1 the GND can only
 * address a control frame when db_espnow_unicast_target() finds exactly one known peer, because
 * with several peers nothing told it which one a frame was for. With the GPS beacon powered there
 * are two, so the GND addressed ZERO frames per mission upload against 26-28 with the beacon off.
 * Mode 1's two benefits then part company: the early flush (3.8 s -> 1.0 s uploads) survives any
 * fleet size, but the MAC-layer retries - the half that removed 1.1-3.1 s protocol stalls at
 * -77 to -81 dBm - were lost in exactly the configuration that will fly, beacon plus drone.
 *
 * THE FIX. Every frame the GND receives over the radio arrives with its sender's MAC and is
 * parsed anyway, so the GND can learn sysid -> MAC for free and then address a frame by the
 * target_system the GCS already puts in it. Nothing changes on air, in the protocol, or in the
 * GCS.
 *
 * KEYED ON SYSID ALONE, deliberately. One MAC legitimately carries several (sysid, compid)
 * pairs - the drone's AIR ESP32 answers as 4/68 while its flight controller is 4/1, both behind
 * the one radio - so a (sysid, compid) key would spend entries on components that share a
 * destination, and the destination is all this table decides. Component routing is the receiving
 * unit's job and is unchanged.
 *
 * STILL EXACTLY ONE DESTINATION PER FRAME. The table only tells the single-flight send path which
 * MAC to use; one payload remains one esp_now_send(). Nothing here fans a frame out to several
 * peers - see db_espnow_route_frame_targeted() for the priority order and why a target of 0 stays
 * broadcast.
 *
 * Pure C, free of ESP-IDF, host-tested.
 */

#ifndef DB_ESP32_DB_ESPNOW_SYSID_MAP_H
#define DB_ESP32_DB_ESPNOW_SYSID_MAP_H

#include <stdbool.h>
#include <stdint.h>

#include "db_espnow_limits.h"

/* One entry per registerable ESP-NOW peer. A sysid is only ever learnt from a unit the GND
 * actually hears, and it registers at most DB_ESPNOW_MAX_BROADCAST_PEERS of those, so in a sane
 * fleet the table cannot fill. It can still be fed junk - a mis-set GCS, a stray unit, a swapped
 * airframe - so it is bounded and evicts rather than growing or refusing forever. */
#define DB_ESPNOW_SYSID_MAP_SIZE DB_ESPNOW_MAX_BROADCAST_PEERS

/** One learnt association. sysid 0 marks a free slot: it is not a valid MAVLink system id. */
typedef struct {
    uint8_t sysid;
    uint8_t mac[DB_ESPNOW_MAC_ADDR_LEN];
} db_espnow_sysid_entry_t;

/** The GND's table. Owned by whichever task parses the radio stream; no locking inside. */
typedef struct {
    db_espnow_sysid_entry_t entries[DB_ESPNOW_SYSID_MAP_SIZE];
    uint8_t evict_next;     // round-robin victim, used only if a full table sees a new sysid
} db_espnow_sysid_map_t;

/**
 * Empty the table.
 *
 * @param map Table (NULL is ignored)
 */
void db_espnow_sysid_map_init(db_espnow_sysid_map_t *map);

/**
 * Record that sysid was last heard from mac.
 *
 * A sysid already in the table has its MAC overwritten, which is what makes a swapped unit work:
 * the same system id behind a different radio is one unit replacing another, not two, and the
 * newest evidence is the one worth keeping. A sysid of 0 (no system, or a frame with no
 * target/source system at all) and a group or all-zero MAC are rejected - neither names a unit
 * that can be addressed. A full table recycles the oldest-evicted slot round-robin, so a flood of
 * unknown sysids degrades to "some lookups miss" (which falls back to broadcast) instead of
 * freezing the table at whatever it learnt first.
 *
 * @param map Table
 * @param sysid MAVLink system id the frame came from
 * @param mac MAC of the radio that sent it
 * @return true if the table now maps sysid to mac
 */
bool db_espnow_sysid_map_learn(db_espnow_sysid_map_t *map, uint8_t sysid, const uint8_t *mac);

/**
 * MAC last seen carrying a system id.
 *
 * @param map Table
 * @param sysid System id to look up (0 never matches)
 * @return Pointer to the stored MAC (valid until the entry is overwritten), or NULL if unknown
 */
const uint8_t *db_espnow_sysid_map_lookup(const db_espnow_sysid_map_t *map, uint8_t sysid);

/**
 * Drop one system id.
 *
 * @param map Table
 * @param sysid System id to forget
 * @return true if an entry was dropped
 */
bool db_espnow_sysid_map_forget_sysid(db_espnow_sysid_map_t *map, uint8_t sysid);

/**
 * Drop every system id learnt behind one MAC.
 *
 * Used when a MAC stops being a registered ESP-NOW peer - a peer whose registration failed
 * (Trap 5: the peer table is full, so that unit is reached by broadcast) or one that is gone.
 * Keeping such an entry would make every lookup for those sysids resolve to an unusable
 * destination and be rejected again on each frame; dropping it lets the next frame from that unit
 * re-learn it if it comes back. Several sysids may share the MAC (an ESP32 and its flight
 * controller), so all of them go.
 *
 * @param map Table
 * @param mac MAC to forget
 * @return Number of entries dropped
 */
uint8_t db_espnow_sysid_map_forget_mac(db_espnow_sysid_map_t *map, const uint8_t *mac);

#endif // DB_ESP32_DB_ESPNOW_SYSID_MAP_H
