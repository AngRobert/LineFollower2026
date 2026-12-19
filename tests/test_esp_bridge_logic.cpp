#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "bridge_codec.h"

static void test_crc8_parity_with_mcu(void) {
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("123456789"), 9U) == 0xF4U);
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("ping"), 4U)      == 0xDCU);
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("stop"), 4U)      == 0xA5U);
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("start"), 5U)     == 0x3FU);
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("kp 28.5"), 7U)   == 0x19U);
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("kd 0.8"), 6U)    == 0xA5U);
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("spd 80"), 6U)    == 0xB9U);
    assert(bridge_crc8(reinterpret_cast<const uint8_t *>("rate 25"), 7U)   == 0xFBU);
}

static void test_frame_command_trim_crlf_and_bounds(void) {
    char out[96];

    size_t n = bridge_frame_command("  kp 28.5 \r\n", out, sizeof(out));
    assert(n == std::strlen("$kp 28.5*19\n"));
    assert(std::strcmp(out, "$kp 28.5*19\n") == 0);

    n = bridge_frame_command("stop\r\n", out, sizeof(out));
    assert(n == std::strlen("$stop*A5\n"));
    assert(std::strcmp(out, "$stop*A5\n") == 0);

    n = bridge_frame_command("\tping", out, sizeof(out));
    assert(n == std::strlen("$ping*DC\n"));
    assert(std::strcmp(out, "$ping*DC\n") == 0);

    /* Reject empty / whitespace-only lines */
    assert(bridge_frame_command("", out, sizeof(out)) == 0U);
    assert(bridge_frame_command("   \t \r\n", out, sizeof(out)) == 0U);
    assert(bridge_frame_command(nullptr, out, sizeof(out)) == 0U);

    /* Max length = 64 accepted, 65 rejected */
    char max_cmd[65];
    std::memset(max_cmd, 'a', 64U);
    max_cmd[64] = '\0';
    n = bridge_frame_command(max_cmd, out, sizeof(out));
    assert(n == 64U + 5U); /* '$' + 64 + '*' + 2 hex + '\n' */
    assert(out[0] == '$');
    assert(out[65] == '*');
    assert(out[68] == '\n');
    assert(out[69] == '\0');

    char too_long[66];
    std::memset(too_long, 'a', 65U);
    too_long[65] = '\0';
    assert(bridge_frame_command(too_long, out, sizeof(out)) == 0U);

    /* Output buffer too small */
    assert(bridge_frame_command("stop", out, 9U) == 0U); /* needs 9 + NUL = 10 */
    assert(bridge_frame_command("stop", out, 10U) == 9U);
}

static void test_envelope_pack_and_unpack(void) {
    const char *payload_str = "$stop*A5\n";
    const size_t plen = std::strlen(payload_str);
    uint8_t wire[250];

    size_t wlen = bridge_pack_envelope(
        BRIDGE_TYPE_CMD,
        7U,
        reinterpret_cast<const uint8_t *>(payload_str),
        plen,
        wire,
        sizeof(wire));
    assert(wlen == 4U + plen);
    assert(wire[0] == BRIDGE_MAGIC);
    assert(wire[1] == BRIDGE_TYPE_CMD);
    assert(wire[2] == 7U);
    assert(wire[3] == plen);

    BridgePacket pkt;
    assert(bridge_unpack_envelope(wire, wlen, &pkt));
    assert(pkt.type == BRIDGE_TYPE_CMD);
    assert(pkt.seq == 7U);
    assert(pkt.len == plen);
    assert(std::memcmp(pkt.payload, payload_str, plen) == 0);

    /* Bad magic rejected */
    wire[0] = 0x5AU;
    assert(!bridge_unpack_envelope(wire, wlen, &pkt));
    wire[0] = BRIDGE_MAGIC;

    /* Bad type rejected */
    wire[1] = 0x99U;
    assert(!bridge_unpack_envelope(wire, wlen, &pkt));
    wire[1] = BRIDGE_TYPE_CMD;

    /* Zero payload length rejected */
    wire[3] = 0U;
    assert(!bridge_unpack_envelope(wire, 4U, &pkt));

    /* Payload length > BRIDGE_MAX_PAYLOAD rejected */
    wire[3] = static_cast<uint8_t>(BRIDGE_MAX_PAYLOAD + 1U);
    assert(!bridge_unpack_envelope(wire, 250U, &pkt));

    /* Truncated wire buffer rejected */
    wire[3] = static_cast<uint8_t>(plen);
    assert(!bridge_unpack_envelope(wire, wlen - 1U, &pkt));

    /* Pack rejects 0 or > BRIDGE_MAX_PAYLOAD or insufficient out_cap */
    uint8_t big[BRIDGE_MAX_PAYLOAD + 1U];
    std::memset(big, 'X', sizeof(big));
    assert(bridge_pack_envelope(BRIDGE_TYPE_TELEM, 0U, big, 0U, wire, sizeof(wire)) == 0U);
    assert(bridge_pack_envelope(BRIDGE_TYPE_TELEM, 0U, big, BRIDGE_MAX_PAYLOAD + 1U, wire, sizeof(wire)) == 0U);
    assert(bridge_pack_envelope(BRIDGE_TYPE_TELEM, 0U, big, BRIDGE_MAX_PAYLOAD, wire, 249U) == 0U);
    assert(bridge_pack_envelope(BRIDGE_TYPE_TELEM, 0U, big, BRIDGE_MAX_PAYLOAD, wire, 250U) == 250U);
}

int main(void) {
    test_crc8_parity_with_mcu();
    test_frame_command_trim_crlf_and_bounds();
    test_envelope_pack_and_unpack();
    std::printf("test_esp_bridge_logic: ALL PASSED\n");
    return 0;
}
