#ifndef BRIDGE_CODEC_H
#define BRIDGE_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static constexpr uint8_t BRIDGE_MAGIC       = 0xA5U;
static constexpr uint8_t BRIDGE_TYPE_TELEM  = 0x01U;
static constexpr uint8_t BRIDGE_TYPE_CMD    = 0x02U;
static constexpr size_t  BRIDGE_HEADER_SIZE = 4U;
static constexpr size_t  BRIDGE_MAX_PAYLOAD = 246U;
static constexpr size_t  BRIDGE_MAX_WIRE    = BRIDGE_HEADER_SIZE + BRIDGE_MAX_PAYLOAD;
static constexpr size_t  BRIDGE_MAX_RAW_CMD = 64U;

struct BridgePacket {
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[BRIDGE_MAX_PAYLOAD];
};

/* CRC-8 (poly 0x07, init 0x00, no reflect/xorout) — bit-identical to MCXN947 telem_crc8() */
static inline uint8_t bridge_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00U;
    if (data == nullptr) {
        return crc;
    }
    for (size_t i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = static_cast<uint8_t>((crc << 1U) ^ 0x07U);
            } else {
                crc = static_cast<uint8_t>(crc << 1U);
            }
        }
    }
    return crc;
}

static inline char bridge_hex_nibble(uint8_t v) {
    static constexpr char kHex[] = "0123456789ABCDEF";
    return kHex[v & 0x0FU];
}

static inline bool bridge_is_trim_ws(char c) {
    return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}

/* Trims leading/trailing whitespace & CR/LF, rejects empty or >64 chars,
 * and formats "$<trimmed>*<CRC8_HEX>\n" with NUL terminator.
 * Returns formatted length (excluding NUL), or 0 on rejection/insufficient capacity. */
static inline size_t bridge_frame_command(const char *raw_line, char *out, size_t out_cap) {
    if ((raw_line == nullptr) || (out == nullptr)) {
        return 0U;
    }

    size_t start = 0U;
    while ((raw_line[start] != '\0') && bridge_is_trim_ws(raw_line[start])) {
        ++start;
    }

    size_t end = start;
    while (raw_line[end] != '\0') {
        ++end;
    }
    while ((end > start) && bridge_is_trim_ws(raw_line[end - 1U])) {
        --end;
    }

    const size_t cmd_len = end - start;
    if ((cmd_len == 0U) || (cmd_len > BRIDGE_MAX_RAW_CMD)) {
        return 0U;
    }

    /* Reject framing delimiters or control characters inside command body */
    for (size_t i = start; i < end; ++i) {
        const char ch = raw_line[i];
        if ((ch == '$') || (ch == '*') || (ch == '\r') || (ch == '\n')) {
            return 0U;
        }
    }

    const size_t total = cmd_len + 5U; /* '$' + cmd + '*' + 2 hex + '\n' */
    if (out_cap < (total + 1U)) {
        return 0U;
    }

    const uint8_t crc = bridge_crc8(reinterpret_cast<const uint8_t *>(raw_line + start), cmd_len);
    out[0] = '$';
    memcpy(out + 1U, raw_line + start, cmd_len);
    out[1U + cmd_len] = '*';
    out[2U + cmd_len] = bridge_hex_nibble(static_cast<uint8_t>(crc >> 4U));
    out[3U + cmd_len] = bridge_hex_nibble(crc);
    out[4U + cmd_len] = '\n';
    out[5U + cmd_len] = '\0';
    return total;
}

static inline size_t bridge_pack_envelope(uint8_t type,
                                          uint8_t seq,
                                          const uint8_t *payload,
                                          size_t len,
                                          uint8_t *out,
                                          size_t out_cap) {
    if ((payload == nullptr) || (out == nullptr)) {
        return 0U;
    }
    if ((type != BRIDGE_TYPE_TELEM) && (type != BRIDGE_TYPE_CMD)) {
        return 0U;
    }
    if ((len == 0U) || (len > BRIDGE_MAX_PAYLOAD)) {
        return 0U;
    }
    if (out_cap < (BRIDGE_HEADER_SIZE + len)) {
        return 0U;
    }

    out[0] = BRIDGE_MAGIC;
    out[1] = type;
    out[2] = seq;
    out[3] = static_cast<uint8_t>(len);
    memcpy(out + BRIDGE_HEADER_SIZE, payload, len);
    return BRIDGE_HEADER_SIZE + len;
}

static inline bool bridge_unpack_envelope(const uint8_t *raw, size_t raw_len, BridgePacket *pkt) {
    if ((raw == nullptr) || (pkt == nullptr) || (raw_len < BRIDGE_HEADER_SIZE)) {
        return false;
    }
    if (raw[0] != BRIDGE_MAGIC) {
        return false;
    }
    const uint8_t type = raw[1];
    if ((type != BRIDGE_TYPE_TELEM) && (type != BRIDGE_TYPE_CMD)) {
        return false;
    }
    const uint8_t len = raw[3];
    if ((len == 0U) || (len > BRIDGE_MAX_PAYLOAD)) {
        return false;
    }
    if (raw_len < (BRIDGE_HEADER_SIZE + static_cast<size_t>(len))) {
        return false;
    }

    pkt->type = type;
    pkt->seq  = raw[2];
    pkt->len  = len;
    memcpy(pkt->payload, raw + BRIDGE_HEADER_SIZE, len);
    return true;
}

#endif /* BRIDGE_CODEC_H */
