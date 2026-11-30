/*
 * csi_test_protocol.h - test packet shared by the CSI test access point and
 * the Multi_Ant transceivers.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * The access point broadcasts one ESP-NOW packet every 1/CONFIG_CSIT_RATE_HZ
 * seconds from a fixed, locally administered MAC address (CSIT_SENDER_MAC),
 * at HT20 MCS0 so that every packet carries an HT-LTF and produces CSI.
 * Each packet holds a 32-bit sequence number, so every transceiver can tell
 * exactly which packets it received CSI for and which it missed, and CSI
 * from different transceivers can be matched packet-for-packet.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CSIT_MAGIC      0x54495343u     /* "CSIT" in memory order */
#define CSIT_VERSION    1u
#define CSIT_FW_VERSION 1u

/* Sender MAC: bit 1 of the first byte set (locally administered), bit 0
 * clear (unicast), as esp_wifi_set_mac() requires. */
#define CSIT_SENDER_MAC_INIT { 0x1a, 0x00, 0x4d, 0x41, 0x4e, 0x54 }

typedef struct __attribute__((packed)) {
    uint32_t magic;         /* CSIT_MAGIC */
    uint8_t  version;       /* CSIT_VERSION */
    uint8_t  channel;       /* Wi-Fi channel the AP is on */
    uint16_t rate_hz;       /* packets per second the AP is sending */
    uint32_t seq;           /* increments by 1 per packet, starts at 0 at AP boot */
    uint64_t tx_time_us;    /* AP's esp_timer time when the packet was queued */
    uint8_t  pad[12];       /* fixed known content, keeps the frame a stable size */
} csit_packet_t;

_Static_assert(sizeof(csit_packet_t) == 32, "csit_packet_t must be 32 bytes");

#ifdef __cplusplus
}
#endif
