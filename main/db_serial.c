/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
 *
 *   Copyright 2024 Wolfgang Christl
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

#include "lwip/sockets.h"
#include "esp_log.h"
#include <esp_wifi.h>
#include <esp_timer.h>
#include <lwip/inet.h>
#include <esp_vfs_dev.h>
#include <esp_task_wdt.h>
#include <string.h>
#include <sys/param.h>
#include <sys/fcntl.h>
#include <sys/cdefs.h>
#include <stdint-gcc.h>
#include <driver/usb_serial_jtag.h>
#include "db_serial.h"
#include "main.h"
#include "db_led_indicator.h"
#include "db_esp32_control.h"
#include "db_protocol.h"
#include "msp_ltm_serial.h"
#include "globals.h"
#include "db_esp_now.h"
#include "driver/uart.h"
#include <db_parameters.h>

#define FASTMAVLINK_ROUTER_LINKS_MAX  3
#define FASTMAVLINK_ROUTER_COMPONENTS_MAX  5

#include "db_mavlink_msgs.h"
#include "db_espnow_frame_class.h"
#include "db_espnow_sysid_map.h"

#define TAG "DB_SERIAL"

/* The pure classifier carries its own copies of these (it cannot include fastmavlink); keep
 * them in step with the ones the rest of the firmware uses. */
_Static_assert(DB_ESPNOW_CLASS_TUNNEL_FLEET_LIST == DB_ESPNOW_TUNNEL_FLEET_LIST, "FLEET_LIST mismatch");
_Static_assert(DB_ESPNOW_CLASS_TUNNEL_ADDRESSED_DATA == DB_ESPNOW_TUNNEL_ADDRESSED_DATA, "ADDRESSED_DATA mismatch");
_Static_assert(DB_ESPNOW_CLASS_TUNNEL_LINK_STATS == DB_ESPNOW_TUNNEL_LINK_STATS, "LINK_STATS mismatch");
_Static_assert(DB_MAVLINK_MSG_ID_TUNNEL == FASTMAVLINK_MSG_ID_TUNNEL, "TUNNEL id mismatch");
_Static_assert(DB_MAVLINK_MSG_ID_COMMAND_LONG == FASTMAVLINK_MSG_ID_COMMAND_LONG, "COMMAND_LONG id mismatch");
_Static_assert(DB_MAVLINK_MSG_ID_COMMAND_ACK == FASTMAVLINK_MSG_ID_COMMAND_ACK, "COMMAND_ACK id mismatch");
_Static_assert(DB_MAVLINK_MSG_ID_MISSION_REQUEST == FASTMAVLINK_MSG_ID_MISSION_REQUEST, "MISSION_REQUEST id mismatch");
_Static_assert(DB_MAVLINK_MSG_ID_MISSION_REQUEST_LIST == FASTMAVLINK_MSG_ID_MISSION_REQUEST_LIST,
               "MISSION_REQUEST_LIST id mismatch");

uint8_t DB_MAV_SYS_ID = 1;
uint32_t serial_total_byte_count = 0;
uint32_t serial_total_decoded_mav_msgs = 0;
static uint16_t DB_SERIAL_READ_TIMEOUT_MS = DB_SERIAL_READ_TIMEOUT_MS_DEFAULT;

static uint8_t ltm_frame_buffer[MAX_LTM_FRAMES_IN_BUFFER * LTM_MAX_FRAME_SIZE];
static uint ltm_frames_in_buffer = 0;
static uint ltm_frames_in_buffer_pnt = 0;

static fmav_message_t msg;

/* Which MAC each MAVLink system id lives behind, learnt from the radio stream. Filled by
 * db_espnow_learn_sysid_source() while parsing received frames and read by
 * db_serial_espnow_route_frame() when sending, which is why it lives here beside both: this file
 * owns the MAVLink view of the radio link in both directions. Both of those run in the ESP-NOW
 * control task - one loop drains the radio-receive queue and reads the serial port - so the table
 * needs no locking.
 *
 * GND only - an AIR unit has exactly one destination (its GND) and needs no table. Learning runs
 * in every ESPNOW_UNICAST mode so that switching a live unit to mode 1 with a parameter write
 * (the documented way to switch an in-service unit, see db_parameters.h) finds the table already
 * populated instead of broadcasting until each unit happens to speak again. */
static db_espnow_sysid_map_t db_espnow_sysid_map;
static bool db_espnow_sysid_map_ready = false;

/**
 * Record which radio unit a MAVLink system id was just heard from.
 *
 * Called for every frame the GND receives over the radio that decoded with a valid CRC. The
 * frame's own sysid is the vehicle (or component) that sent it and src_mac is the radio it came
 * out of, so the pair is direct evidence and needs no protocol support. One MAC carries several
 * sysids only in the sense that several *components* share it, which the table handles by keying
 * on sysid alone - the drone's ESP32 (4/68) and its flight controller (4/1) both map sysid 4 to
 * the same MAC and so agree.
 *
 * Does nothing unless this unit is the ESP-NOW GND: nothing else has more than one destination.
 *
 * @param src_mac MAC of the radio the frame arrived from, or NULL when the frame did not come
 *                from the ESP-NOW radio (TCP, UDP, BLE - those links have no peer MAC)
 * @param sysid The frame's source system id (0 is ignored - it names no unit)
 */
static void db_espnow_learn_sysid_source(const uint8_t *src_mac, const uint8_t sysid) {
    if (src_mac == NULL || DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_GND) {
        return;
    }
    if (!db_espnow_sysid_map_ready) {
        db_espnow_sysid_map_init(&db_espnow_sysid_map);
        db_espnow_sysid_map_ready = true;
    }
    (void) db_espnow_sysid_map_learn(&db_espnow_sysid_map, sysid, src_mac);
}

/**
 * MAC to address a frame for one target system to, or NULL if there is none to use.
 *
 * A learnt MAC is only usable if it is still a registered ESP-NOW peer - registration can have
 * failed when the peer table was full (Trap 5), and such a unit is reached by broadcast. An entry
 * whose MAC is no longer registered is dropped here rather than rejected again on every frame; if
 * that unit is still alive its next packet re-learns it.
 *
 * @param target_sysid The frame's target_system (0 returns NULL - it names no unit)
 * @return MAC of a registered peer carrying that system id, or NULL
 */
static const uint8_t *db_espnow_sysid_destination(const uint8_t target_sysid) {
    if (!db_espnow_sysid_map_ready || target_sysid == 0U) {
        return NULL;
    }
    const uint8_t *mac = db_espnow_sysid_map_lookup(&db_espnow_sysid_map, target_sysid);
    if (mac == NULL) {
        return NULL;
    }
    if (!db_espnow_is_registered_peer(mac)) {
        /* Copy first: mac points into the entry that is about to be cleared, and forget_mac
         * compares every other entry against it while clearing. */
        uint8_t stale[DB_ESPNOW_MAC_ADDR_LEN];
        memcpy(stale, mac, sizeof(stale));
        (void) db_espnow_sysid_map_forget_mac(&db_espnow_sysid_map, stale);
        return NULL;
    }
    return mac;
}

// global parser variables used by timers and mavlink parser functions
fmav_status_t fmav_status_serial;    // fmav parser status struct for parser handling serial interface
fmav_status_t fmav_status_radio; // transmit sequence state for generated radio MAVLink messages

/**
 * Opens UART socket.
 * Enables UART flow control if RTS and CTS pins do NOT match.
 * Only open serial socket/UART if PINs are not matching - matching PIN nums mean they still need to be defined by
 * the user. No pre-defined pins since ESP32 boards have wildly different pin configurations
 *
 * 8 data bits, no parity, 1 stop bit
 * @return ESP_ERROR or ESP_OK
 */
esp_err_t open_uart_serial_socket() {
    // only open serial socket/UART if PINs are not matching - matching PIN nums mean they still need to be defined by
    // the user no pre-defined pins as of this release since ESP32 boards have wildly different pin configurations
    if (DB_PARAM_GPIO_RX == DB_PARAM_GPIO_TX) {
        ESP_LOGW(TAG, "Init UART socket aborted. TX GPIO == RX GPIO - Configure first!");
        return ESP_FAIL;
    }
    if (DB_PARAM_GPIO_TX > SOC_GPIO_IN_RANGE_MAX || DB_PARAM_GPIO_RX > SOC_GPIO_IN_RANGE_MAX || DB_PARAM_GPIO_CTS > SOC_GPIO_IN_RANGE_MAX || DB_PARAM_GPIO_RTS > SOC_GPIO_IN_RANGE_MAX) {
        ESP_LOGW(TAG, "UART GPIO numbers out of range %i. Configure first!", SOC_GPIO_IN_RANGE_MAX);
        return ESP_FAIL;
    }
    bool flow_control = DB_PARAM_GPIO_CTS != DB_PARAM_GPIO_RTS;
    ESP_LOGI(TAG, "Flow control enabled: %s", flow_control ? "true" : "false");
    uart_config_t uart_config = {
            .baud_rate = DB_PARAM_SERIAL_BAUD,
            .data_bits = UART_DATA_8_BITS,
            .parity    = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = flow_control ? UART_HW_FLOWCTRL_CTS_RTS : UART_HW_FLOWCTRL_DISABLE,
            .rx_flow_ctrl_thresh = DB_PARAM_SERIAL_RTS_THRESH,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM, DB_PARAM_GPIO_TX, DB_PARAM_GPIO_RX,
                                 flow_control ? DB_PARAM_GPIO_RTS : UART_PIN_NO_CHANGE,
                                 flow_control ? DB_PARAM_GPIO_CTS : UART_PIN_NO_CHANGE));
    return uart_driver_install(UART_NUM, 1024, 0, 10, NULL, 0);
}

/**
 * Configures the onboard USB/JTAG interface for serial communication (instead of an UART). Board must support this interface.
 *
 * @return result of usb_serial_jtag_driver_install()
 */
esp_err_t open_jtag_serial_socket() {
    // Configure USB SERIAL JTAG
    usb_serial_jtag_driver_config_t usb_serial_jtag_config = {
            .rx_buffer_size = 256,
            .tx_buffer_size = 256,
    };
    ESP_LOGI(TAG, "Initializing USB/JTAG serial interface.");
    return usb_serial_jtag_driver_install(&usb_serial_jtag_config);
}

/**
 * Opens a serial socket for communication with a serial source. On the GND this is the GCS and on the air side this is the flight controller.
 * Depending on the configuration it may open a native UART socket or a JTAG based serial interface.
 * The JTAG serial based interface is a special feature of official DroneBridge for ESP32 boards. Uses the onboard USB for serial I/O with GCS. No FTDI required.
 *
 * @return ESP_FAIL on failure
 */
esp_err_t open_serial_socket() {
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
    // open JTAG based serial socket for comms with FC or GCS via FTDI - special feature of official DB for ESP32 boards. Uses the onboard USB for serial I/O with GCS.
    // this is basically the GND-Station mode for the ESP32
    return open_jtag_serial_socket();
#else
    // open UART based serial socket for comms with FC or GCS via FTDI - configured by pins in the web interface
    return open_uart_serial_socket();
#endif
}

/**
 * Writes data from buffer to the opened serial device
 * @param data_buffer Payload to write to UART
 * @param data_length Size of payload to write to UART
 */
void write_to_serial(const uint8_t data_buffer[], const unsigned int data_length) {
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
    // Writes data from buffer to JTAG based serial interface
    int written = usb_serial_jtag_write_bytes(data_buffer, data_length, 20 / portTICK_PERIOD_MS);
    if (written != data_length) {
        ESP_LOGW(TAG, "Wrote only %i of %i bytes to JTAG", written, data_length);
    } else {
        // all good. Wrote all bytes
    }
#else
    // UART based serial socket for comms with FC or GCS via FTDI - configured by pins in the web interface
    // Writes data from buffer to native UART interface
    int written = uart_write_bytes(UART_NUM, data_buffer, data_length);
    if (written != data_length) {
        // This is a debug log since it happens very rarely that not all bytes get written. Save some cpu cycles.
        ESP_LOGD(TAG, "Wrote only %i of %i bytes to UART", written, data_length);
    } else {
        // all good
    }
#endif
}

/**
 * Read data from the open serial interface in non-blocking fashion.
 * @param uart_read_buf Pointer to buffer to put the read bytes into
 * @param length Max length to read
 * @return number of read bytes
 */
int db_read_serial(uint8_t *uart_read_buf, uint length) {
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
    return usb_serial_jtag_read_bytes(uart_read_buf, length, 0);
#else
    // UART based serial socket for communication with FC or GCS via FTDI - configured by pins in the web interface
    return uart_read_bytes(UART_NUM, uart_read_buf, length, 0);
#endif
}

/**
 * Check armed state of LTM packet if feature DB_PARAM_DIS_RADIO_ON_ARM is set and we got a status frame.
 * Triggers the enabling or disabling of the Wi-Fi.
 * @param db_msp_ltm_port MSP/LTM parser struct
 */
void db_ltm_check_arm_state_set_wifi(const msp_ltm_port_t *db_msp_ltm_port) {
    if (DB_PARAM_DIS_RADIO_ON_ARM && db_msp_ltm_port->ltm_type == LTM_TYPE_S) {
        if (db_msp_ltm_port->ltm_frame_buffer[2 + LTM_TYPE_S_PAYLOAD_SIZE] & LTM_ARMED_BIT_MASK) {
            // autopilot says it is armed
            db_set_radio_status(false);  // disable Wi-Fi
        } else {
            // autopilot says it is <<not>> armed
            db_set_radio_status(true);   // enable Wi-Fi
        }
    } else {
        // nothing to do
    }
}

/**
 * @brief Reads serial interface, parses & sends complete MSP & LTM messages over the air.
 */
void db_parse_msp_ltm(int tcp_clients[], udp_conn_list_t *udp_connection, uint8_t msp_message_buffer[],
                      unsigned int *serial_read_bytes,
                      msp_ltm_port_t *db_msp_ltm_port) {
    uint8_t serial_bytes[TRANS_RD_BYTES_NUM];
    unsigned int read;
    if ((read = db_read_serial(serial_bytes, TRANS_RD_BYTES_NUM)) > 0) {
        serial_total_byte_count += read;
        for (unsigned int j = 0; j < read; j++) {
            (*serial_read_bytes)++;
            uint8_t serial_byte = serial_bytes[j];
            if (parse_msp_ltm_byte(db_msp_ltm_port, serial_byte)) {
                msp_message_buffer[(*serial_read_bytes - 1)] = serial_byte;
                if (db_msp_ltm_port->parse_state == MSP_PACKET_RECEIVED) {
                    db_send_to_all_clients(tcp_clients, udp_connection, msp_message_buffer, *serial_read_bytes);
                    *serial_read_bytes = 0;
                } else if (db_msp_ltm_port->parse_state == LTM_PACKET_RECEIVED) {
                    memcpy(&ltm_frame_buffer[ltm_frames_in_buffer_pnt], db_msp_ltm_port->ltm_frame_buffer,
                           (db_msp_ltm_port->ltm_payload_cnt + 4));
                    ltm_frames_in_buffer_pnt += (db_msp_ltm_port->ltm_payload_cnt + 4);
                    ltm_frames_in_buffer++;
                    db_ltm_check_arm_state_set_wifi(db_msp_ltm_port);
                    if (ltm_frames_in_buffer == db_param_ltm_per_packet.value.db_param_u8.value &&
                        (db_param_ltm_per_packet.value.db_param_u8.value <= MAX_LTM_FRAMES_IN_BUFFER)) {
                        db_send_to_all_clients(tcp_clients, udp_connection, ltm_frame_buffer, *serial_read_bytes);
                        ESP_LOGD(TAG, "Sent %i LTM message(s) to telemetry port!", ltm_frames_in_buffer);
                        ltm_frames_in_buffer = 0;
                        ltm_frames_in_buffer_pnt = 0;
                        *serial_read_bytes = 0;
                    }
                }
            } else { // Leads to crashes of the ESP32 without it!
                *serial_read_bytes = 0;
            }
        }
    }
}

/**
 * We received some MAVLink request via the origin. Decide on which interface to respond with an answer
 * @param buffer Data to send
 * @param length Data length to send
 * @param origin Origin of the MAVLink request
 * @param tcp_clients List of connected TCP client
 * @param udp_conns List of active UDP connections
 */
void db_route_mavlink_response(uint8_t *buffer, uint16_t length, enum DB_MAVLINK_DATA_ORIGIN origin, int *tcp_clients,
                               udp_conn_list_t *udp_conns) {
    if (origin == DB_MAVLINK_DATA_ORIGIN_SERIAL) {
        write_to_serial(buffer, length);
    } else if (origin == DB_MAVLINK_DATA_ORIGIN_RADIO) {
        db_send_to_all_clients(tcp_clients, udp_conns, buffer, length);
    } else {
        ESP_LOGE(TAG, "Unknown msg origin. Do not know on which link to respond!");
    }
}

/**
 * Parses MAVLink coming from WiFi/ESPNOW - and sends the packet to the serial output.
 *
 * @param tcp_clients Array of connected TCP clients
 * @param up_conns Structure containing all UDP connection data including the sockets
 * @param buffer Buffer containing the raw bytes to be parsed
 * @param bytes_read Number of bytes in the buffer
 * @param parser Receive state for the independent input byte stream
 * @param allow_local_endpoint_handling Whether messages for this DroneBridge endpoint may be handled locally
 * @param src_mac MAC of the ESP-NOW peer this byte stream came from, or NULL for a link that has
 *                none (TCP, UDP, BLE). On the GND it is what feeds the sysid -> MAC table that
 *                lets a control frame be addressed to the drone it names.
 */
void db_parse_mavlink_from_radio(int *tcp_clients, udp_conn_list_t *udp_conns, uint8_t *buffer, int bytes_read,
                                 db_mavlink_parser_t *parser, bool allow_local_endpoint_handling,
                                 const uint8_t *src_mac) {
    if (parser == NULL) {
        ESP_LOGE(TAG, "Cannot parse MAVLink without parser state");
        return;
    }
    // Parse each byte received
    for (int i = 0; i < bytes_read; ++i) {
        fmav_result_t result = {0};
        if (fmav_parse_and_check_to_frame_buf(&result, parser->frame_buf, &parser->status, buffer[i])) {
            // Decode the frame first so we can both react to it and detect DroneBridge
            // fleet-management control frames (MAVLink TUNNEL with a DB payload_type),
            // which must be consumed here and never forwarded verbatim to the FC.
            // JONOKR addition; the forwarding decision below it is upstream's.
            bool db_control_frame = false;
            if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                fmav_frame_buf_to_msg(&msg, &result, parser->frame_buf);
                /* Learn which radio this system id lives behind, before any of the branches
                 * below can consume or drop the frame - a fleet-management TUNNEL is just as
                 * good evidence of where its sender lives as a telemetry frame. JONOKR addition
                 * (2026-11-14); no-op unless this unit is the ESP-NOW GND. */
                db_espnow_learn_sysid_source(src_mac, msg.sysid);
                if (msg.msgid == FASTMAVLINK_MSG_ID_TUNNEL) {
                    uint16_t db_tunnel_type = fmav_msg_tunnel_get_field_payload_type(&msg);
                    if (db_tunnel_type == DB_ESPNOW_TUNNEL_ADDRESSED_DATA) {
                        db_control_frame = true;
                        // payload = [dest_mac(6)][inner MAVLink frame...]. Copy into a zero-filled
                        // struct so MAVLink v2 trailing-zero truncation is restored correctly.
                        fmav_tunnel_t db_tunnel;
                        memset(&db_tunnel, 0, sizeof(db_tunnel));
                        uint16_t db_copy_len = (msg.len < (uint16_t) sizeof(db_tunnel)) ? msg.len : (uint16_t) sizeof(db_tunnel);
                        memcpy(&db_tunnel, msg.payload, db_copy_len);
                        // payload_length is a uint8_t straight off the wire, so it can claim up
                        // to 255 while the payload array is only 128 bytes. Trusting it would
                        // read ~127 bytes of adjacent stack and hand them to the flight
                        // controller as MAVLink. The GCS never builds one larger than the array
                        // (build_addressed_payload caps the inner frame), so anything bigger is
                        // malformed by definition - drop the frame rather than clamp it.
                        if (db_tunnel.payload_length > ESP_NOW_ETH_ALEN &&
                            (size_t) db_tunnel.payload_length <= sizeof(db_tunnel.payload) &&
                            memcmp(db_tunnel.payload, LOCAL_MAC_ADDRESS, ESP_NOW_ETH_ALEN) == 0) {
                            // Addressed to this AIR unit -> deliver the inner frame to our flight controller
                            write_to_serial(&db_tunnel.payload[ESP_NOW_ETH_ALEN],
                                            db_tunnel.payload_length - ESP_NOW_ETH_ALEN);
                        } else {
                            // addressed to a different drone, or a bogus length -> ignore
                        }
                    } else if (db_tunnel_type == DB_ESPNOW_TUNNEL_FLEET_LIST) {
                        db_control_frame = true; // GND->GCS only; never hand it to an FC
                    } else if (db_tunnel_type == DB_ESPNOW_TUNNEL_LINK_STATS) {
                        /* Another unit's link-stats report. The GND must pass it through to the GCS
                         * (that is its only way there); an AIR unit only hears it as a neighbour's
                         * broadcast and must not hand it to its flight controller. */
                        db_control_frame = DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_GND;
                    }
                }
            }
            if (!db_control_frame && db_mavlink_parse_result_is_forwardable(result.res)) {
                // Another AIR's flow-control reports must not throttle the local FC.
                const bool peer_air_to_fc = DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_AIR &&
                                            !allow_local_endpoint_handling;
                if (db_mavlink_filter_peer_radio_status(result.msgid, peer_air_to_fc)) {
                    continue;
                }
                // Preserve custom-dialect frames while rejecting known-invalid MAVLink frames.
                write_to_serial(parser->frame_buf, result.frame_len);
            }
            if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                db_status_led_mark_radio_rx();
                // AIR-to-AIR traffic is forwarded to the local FC without allowing peer traffic to control this endpoint.
                if (allow_local_endpoint_handling) {
                    fmav_frame_buf_to_msg(&msg, &result, parser->frame_buf);
                }
                if (allow_local_endpoint_handling && fmav_msg_is_for_me(db_get_mav_sys_id(), db_get_mav_comp_id(), &msg)) {
                    handle_mavlink_message(&msg, tcp_clients, udp_conns, &parser->status, DB_MAVLINK_DATA_ORIGIN_RADIO);
                }
            } else {
                switch (result.res) {
                    case FASTMAVLINK_PARSE_RESULT_MSGID_UNKNOWN:
                        ESP_LOGD(TAG, "Forwarding custom MAVLink message with unknown msgID: %lu", result.msgid);
                        break;
                    case FASTMAVLINK_PARSE_RESULT_LENGTH_ERROR:
                        ESP_LOGW(TAG, "fastmavlink parser had an error FASTMAVLINK_PARSE_RESULT_LENGTH_ERROR msgID: %lu", result.msgid);
                        break;
                    case FASTMAVLINK_PARSE_RESULT_CRC_ERROR:
                        ESP_LOGW(TAG, "fastmavlink parser had an error FASTMAVLINK_PARSE_RESULT_CRC_ERROR msgID: %lu", result.msgid);
                        break;
                    case FASTMAVLINK_PARSE_RESULT_SIGNATURE_ERROR:
                        ESP_LOGW(TAG, "fastmavlink parser had an error FASTMAVLINK_PARSE_RESULT_SIGNATURE_ERROR msgID: %lu", result.msgid);
                        break;
                    default:
                        ESP_LOGW(TAG, "fastmavlink parser had an error parsing the message: %i", result.res);
                        break;
                }

            }
        } else {
            // do nothing since parser did not detect a message
        }
    }
    // done parsing all received data via radio link
}

/**
 * Decide whether one complete MAVLink frame read from the serial port must leave on its own, and
 * where to (decision doc 2026-11-10, Steps 4 and 5).
 *
 * Only ESPNOW_UNICAST mode 1 on an ESP-NOW role ever says yes; in every other configuration this
 * returns false before decoding anything, so modes 0 and 2 and every WiFi/BLE mode run the
 * aggregation path exactly as before. The serial port of a GND carries the GCS (frames travel
 * GND->AIR) and that of an AIR the flight controller (AIR->GND), which picks the allowlist. The
 * GPS beacon never comes through here - it has its own UBX path and emits only telemetry - so it
 * stays broadcast. A frame whose CRC did not check (or whose id fastmavlink does not know) is
 * never a control frame.
 *
 * On the GND the frame's target vehicle is resolved here too (2026-11-14): fastmavlink has
 * already put the frame's target_system in result->target_sysid (fmav_check_frame_buf() reads it
 * generically from the message entry's target_system_ofs, so no per-message code is needed), and
 * db_espnow_sysid_destination() turns it into the MAC of a registered peer when the GND has heard
 * that system id. db_espnow_route_frame_targeted() applies the priority. The AIR side passes no
 * target: it has one destination and its frames mostly carry no target_system at all.
 *
 * @param result Parser result of the frame just completed (not modified; non-const only because fastmavlink's
 *               fmav_frame_buf_to_msg() is declared that way)
 * @param frame_buf The frame's bytes (the parser's frame buffer; not modified)
 * @param route Receives the routing decision when the function returns true
 * @return true if the frame must flush the accumulation buffer and travel alone
 */
static bool db_serial_espnow_route_frame(fmav_result_t *result, uint8_t *frame_buf,
                                         db_espnow_frame_route_t *route) {
    if (DB_PARAM_ESPNOW_UNICAST != DB_ESPNOW_UNICAST_CONTROL) {
        return false;
    }
    if (DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_GND && DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_AIR) {
        return false;
    }
    if (result->res != FASTMAVLINK_PARSE_RESULT_OK) {
        return false;
    }
    /* Decoded here for the TUNNEL payload type and destination MAC. fmav_frame_buf_to_msg()
     * zero-fills msg.payload past msg.len, but the classifier reads only msg.len bytes anyway. */
    fmav_frame_buf_to_msg(&msg, result, frame_buf);
    const db_espnow_link_dir_t dir = DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND ?
                                     DB_ESPNOW_LINK_GND_TO_AIR : DB_ESPNOW_LINK_AIR_TO_GND;
    const db_espnow_frame_target_t target = {
            .target_sysid = result->target_sysid,
            .sysid_mac = db_espnow_sysid_destination(result->target_sysid),
    };
    *route = db_espnow_route_frame_targeted(DB_PARAM_ESPNOW_UNICAST, dir, result->msgid, msg.payload, msg.len,
                                            result->frame_len, DB_ESPNOW_PAYLOAD_MAXSIZE,
                                            dir == DB_ESPNOW_LINK_GND_TO_AIR ? &target : NULL);
    return route->travel_alone;
}

/**
 * Parses MAVLink messages and sends them via the radio link.
 * This function reads data from the serial interface, parses it for complete MAVLink messages, and sends those messages in a buffer.
 * It ensures that only complete messages are sent and that the buffer does not exceed TRANS_BUFF_SIZE.
 * Checks for a serial read timeout. In case timeout is reached all data read from serial so far will be flushed to radio interface
 * The parsing is done semi-transparent as in: parser understands the MavLink frame format but performs no further checks
 *
 * In ESPNOW_UNICAST mode 1 a control frame (db_espnow_frame_is_control()) is the one exception to aggregation: it
 * flushes the buffer and is queued on its own with its own destination - see db_serial_espnow_route_frame(). In every
 * other mode this function behaves exactly as it did before classification existed.
 *
 * @param tcp_clients Array of connected TCP clients
 * @param up_conns Structure containing all UDP connection data including the sockets
 * @param serial_buffer Buffer that gets filled with data and then sent via radio, shall be >x2 the max payload
 * @param serial_buff_pos Number of bytes already read for the current packet
 */
void db_read_serial_parse_mavlink(int *tcp_clients, udp_conn_list_t *udp_conns, uint8_t *serial_buffer,
                                  unsigned int *serial_buff_pos) {
    static uint8_t mav_parser_rx_buf[296];  // at least 280 bytes which is the max len for a MAVLink v2 packet
    uint8_t uart_read_buf[DB_SERIAL_PACK_SIZE_MAX];
    uint16_t packet_size = DB_PARAM_SERIAL_PACK_SIZE;
    // Effective pack size for MAVLink framing. Below one full MAVLink v2 frame
    // (280 bytes incl. signature) the configured trans_pack_size would force
    // needless frame splitting, so on WiFi links treat it as lower-bounded.
    // ESP-NOW is excluded on purpose: there the parameter was pinned to the
    // radio's payload limit (215) at init and raising it here would only
    // re-introduce splitting at the radio layer. Runtime-only; the persisted
    // parameter value is untouched. JONOKR addition - applied before upstream's
    // clamp below so it can never exceed DB_SERIAL_PACK_SIZE_MAX.
    if (DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_AIR && DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_GND &&
        packet_size < 280) {
        packet_size = 280;    // fits any complete MAVLink v2 frame
    }
    if (packet_size < 1U) {
        packet_size = 1U;
    } else if (packet_size > DB_SERIAL_PACK_SIZE_MAX) {
        packet_size = DB_SERIAL_PACK_SIZE_MAX;
    }

    // Flush data accumulated with a larger previous packet size before using the new limit.
    if (*serial_buff_pos >= packet_size) {
        db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
        *serial_buff_pos = 0;
    }

    // timeout variables
    static TickType_t last_tick = 0;    // time when we received something from the serial interface for the last time
    static TickType_t current_tick = 0;
    current_tick = xTaskGetTickCount(); // get current time

    // Read bytes from serial link (UART or USB/JTAG interface)
    int bytes_read = db_read_serial(uart_read_buf, packet_size);

    if (bytes_read == 0) {
        // did not read anything this cycle -> check serial read timeout
        if (current_tick - last_tick >= pdMS_TO_TICKS(DB_SERIAL_READ_TIMEOUT_MS)) {
            // serial read timeout detected
            last_tick = current_tick;   // reset timeout
            // flush buffer to air interface -> send what we have in the buffer (already parsed)
            if (*serial_buff_pos > 0) {
                db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                *serial_buff_pos = 0;
            } else {
                // do nothing since buffer is empty anyway
            }
        } else {
            // nothing received but no timeout yet -> do nothing
        }
    } else {
        // have received something -> reset timeout
        last_tick = current_tick;
    }

    serial_total_byte_count += bytes_read; // increase total bytes read via serial interface
    // Parse each byte received
    for (int i = 0; i < bytes_read; ++i) {
        fmav_result_t result = {0};

        if (fmav_parse_and_check_to_frame_buf(&result, mav_parser_rx_buf, &fmav_status_serial, uart_read_buf[i])) {
            ESP_LOGD(TAG, "Parser detected a full message (%lu total): result.frame_len %i", serial_total_decoded_mav_msgs,
                     result.frame_len);
            db_espnow_frame_route_t route;
            if (db_serial_espnow_route_frame(&result, mav_parser_rx_buf, &route)) {
                /* ESPNOW_UNICAST mode 1, control frame. One ESP-NOW packet has one destination,
                 * so a control frame cannot share a packet with telemetry (Trap 2): send what
                 * has accumulated first - routed AUTO, i.e. broadcast in this mode - then this
                 * frame alone. Both go through the same FIFO queue and the single-flight send
                 * path, so the order on air is the order read from serial. No retry here and
                 * no broadcast copy: a dropped or failed frame is counted and left to the
                 * protocol above, exactly as for every other frame. */
                if (*serial_buff_pos > 0) {
                    db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                    *serial_buff_pos = 0;
                }
                (void) db_send_to_espnow_addressed(mav_parser_rx_buf, result.frame_len, route.dest_mode,
                                                   route.dest_mac);
            } else if (result.frame_len > packet_size) {    // otherwise: check if the new message will fit in the buffer
                if (*serial_buff_pos > 0) {
                    db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                    *serial_buff_pos = 0;
                }
                // frame_len is bigger than DB_PARAM_SERIAL_PACK_SIZE -> Split into multiple messages since
                // e.g. ESP-NOW can only handle DB_ESPNOW_PAYLOAD_MAXSIZE bytes which is less than MAVLink max msg length
                uint16_t sent_bytes = 0;
                uint16_t next_chunk_len = 0;
                do {
                    next_chunk_len = result.frame_len - sent_bytes;
                    if (next_chunk_len > packet_size) {
                        next_chunk_len = packet_size;
                    } else {}
                    db_send_to_all_clients(tcp_clients, udp_conns, &mav_parser_rx_buf[sent_bytes], next_chunk_len);
                    sent_bytes += next_chunk_len;
                } while (sent_bytes < result.frame_len);
            } else if (*serial_buff_pos + result.frame_len > packet_size) {
                // New message won't fit into the buffer, send buffer first
                db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                *serial_buff_pos = 0;
                // copy the new message to the uart send buffer and set buffer position
                memcpy(&serial_buffer[*serial_buff_pos], mav_parser_rx_buf, result.frame_len);
                *serial_buff_pos += result.frame_len;
            } else {
                // copy the new message to the uart send buffer and set buffer position
                memcpy(&serial_buffer[*serial_buff_pos], mav_parser_rx_buf, result.frame_len);
                *serial_buff_pos += result.frame_len;
            }

            // Decode message and react to it if it was for us
            fmav_frame_buf_to_msg(&msg, &result, mav_parser_rx_buf);
            if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                db_status_led_mark_serial_mavlink_rx();
                serial_total_decoded_mav_msgs++;
                if (fmav_msg_is_for_me(db_get_mav_sys_id(), db_get_mav_comp_id(), &msg)) {
                    // This will also instantly send a response. That is OK at this position since we buffer and send
                    // out only full packets and this "MAVLink packet injection" into the stream will not mess with the
                    // main MAVLink packet stream.
                    handle_mavlink_message(&msg, tcp_clients, udp_conns, &fmav_status_serial,
                                           DB_MAVLINK_DATA_ORIGIN_SERIAL);
                } else {
                    // message was not for us so ignore it
                }
            } else {
                // message had a parsing error - we cannot decode it so skip
            }
        } else {
            // do nothing since parser had a now new message, LENGTH_ERROR, CRC_ERROR or SIGNATURE_ERROR
        }
    }
    // done parsing all received data via UART
}

/**
 * Reads TRANS_RD_BYTES_NUM bytes from serial interface and checks if we already got enough bytes to send them out.
 * Timeout ensures that no data is getting stuck in the buffer. Once serial read timeout is reached, the buffer will be
 * flushed to the radio interface (send what we have)
 *
 * @param tcp_clients Array of connected TCP clients
 * @param udp_connection Structure containing all UDP connection data including the sockets
 * @param serial_buffer Buffer that gets filled with data and then sent via radio
 * @param serial_read_bytes Number of bytes already read for the current packet
 */
void db_read_serial_parse_transparent(int tcp_clients[], udp_conn_list_t *udp_connection, uint8_t serial_buffer[],
                                      unsigned int *serial_read_bytes) {
    uint16_t read;
    uint16_t packet_size = DB_PARAM_SERIAL_PACK_SIZE;
    if (packet_size < 1U) {
        packet_size = 1U;
    } else if (packet_size > DB_SERIAL_PACK_SIZE_MAX) {
        packet_size = DB_SERIAL_PACK_SIZE_MAX;
    }

    static bool serial_read_timeout_reached = false;
    static TickType_t last_tick = 0;    // time when we received something from the serial interface for the last time
    static TickType_t current_tick = 0;
    current_tick = xTaskGetTickCount(); // get current time

    // A runtime decrease can leave bytes buffered past the new packet limit. Flush them before subtracting.
    if (*serial_read_bytes >= packet_size) {
        db_send_to_all_clients(tcp_clients, udp_connection, serial_buffer, *serial_read_bytes);
        *serial_read_bytes = 0;
    }

    // read from UART directly into TCP & UDP send buffer
    if ((read = db_read_serial(&serial_buffer[*serial_read_bytes], (packet_size - *serial_read_bytes))) > 0) {
        serial_total_byte_count += read;    // increase total bytes read via UART
        *serial_read_bytes += read; // set new buffer position
        serial_read_timeout_reached = false;    // reset serial read timeout
        last_tick = current_tick;               // reset time for serial read timeout
    } else {
        /* did not read anything this cycle -> check serial read timeout */
        if (current_tick - last_tick >= pdMS_TO_TICKS(DB_SERIAL_READ_TIMEOUT_MS)) {
            serial_read_timeout_reached = true;
            last_tick = current_tick;
        } else {
            // no timeout detected
        }
    }
    // send serial data over the air interface
    if (*serial_read_bytes >= packet_size || (serial_read_timeout_reached && *serial_read_bytes > 0)) {
        db_send_to_all_clients(tcp_clients, udp_connection, serial_buffer, *serial_read_bytes);
        *serial_read_bytes = 0; // reset buffer position
        serial_read_timeout_reached = false;    // reset serial read timeout
    }
}
