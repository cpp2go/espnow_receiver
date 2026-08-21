/*
 * ESP-NOW RC protocol - shared with the EdgeTX openx1 transmitter
 * (radio/src/targets/common/esp32/esprc_packet.h + pulses_espnow.cpp)
 *
 * Packet layout must match the TX exactly (bitfields, packing, CRC-16/ARC).
 */
#ifndef ESPRC_PROTOCOL_H
#define ESPRC_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define ESPNOW_ETH_ALEN 6
#define MAX_OUTPUT_CHANNELS 32
#define BIND_CH 1

/* EdgeTX channelOutputs range (openx1) and the servo pulse range we map to */
#define CH_OUT_MIN (-1024)
#define CH_OUT_MAX (1024)
#define RC_MIN_US (1000)
#define RC_CENTER_US (1500)
#define RC_MAX_US (2000)

enum PacketType_t {
    DATA = 0,
    TELE = 1,
    BIND = 2,
    FSAFE = 3,
    ACK = 4
};

/* TX -> RX (67 bytes, well under the 250 byte ESP-NOW limit) */
typedef struct {
    uint8_t type : 4;
    uint8_t idx : 4;            /* bind: target channel number; data: seq     */
    uint16_t crc;               /* crc16 over whole struct with crc == 0      */
    uint16_t ch[MAX_OUTPUT_CHANNELS];
} __attribute__((packed)) TXPacket_t;

/* RX -> TX (3 bytes) - BIND reply or ACK */
typedef struct {
    uint8_t type : 4;
    uint8_t idx : 4;
    uint16_t crc;               /* ACK: echoes the DATA packet idx + crc      */
} __attribute__((packed)) RXPacket_t;

/* CRC-16/X-25 (reflected poly 0x8408, init/xorout 0xFFFF) - matches rom/crc.h
 * crc16_le on the TX: esp_rom_crc16_le inverts the seed, runs the reflected
 * CCITT (0x8408) table over the data, then inverts the result. */
static inline uint16_t crc16_le(uint16_t crc, const uint8_t *buf, size_t len)
{
    crc = (uint16_t)~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : (crc >> 1);
        }
    }
    return (uint16_t)~crc;
}

/* Validate a TX packet: crc is computed over the whole struct with crc == 0 */
static inline bool tx_packet_valid(const TXPacket_t *p)
{
    TXPacket_t copy;
    memcpy(&copy, p, sizeof(copy));
    copy.crc = 0;
    return crc16_le(0, (const uint8_t *)&copy, sizeof(copy)) == p->crc;
}

/* Compute the CRC field of an RX packet (used for the BIND reply) */
static inline uint16_t rx_packet_crc(const RXPacket_t *p)
{
    RXPacket_t copy = *p;
    copy.crc = 0;
    return crc16_le(0, (const uint8_t *)&copy, sizeof(copy));
}

/* Map an EdgeTX channel output (-1024..1024) to a servo pulse width (us) */
static inline uint16_t channel_to_us(int16_t v)
{
    int32_t us = RC_CENTER_US + ((int32_t)v * (RC_MAX_US - RC_CENTER_US)) / CH_OUT_MAX;
    if (us < RC_MIN_US) us = RC_MIN_US;
    if (us > RC_MAX_US) us = RC_MAX_US;
    return (uint16_t)us;
}

#endif /* ESPRC_PROTOCOL_H */
