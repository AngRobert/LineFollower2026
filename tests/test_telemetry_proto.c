#include "telemetry_proto.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static bool float_near(float a, float b, float eps)
{
    return fabsf(a - b) <= eps;
}

static void test_crc8_vectors(void)
{
    assert(telem_crc8((const uint8_t *)"123456789", 9U) == 0xF4U);
    assert(telem_crc8((const uint8_t *)"ping", 4U)      == 0xDCU);
    assert(telem_crc8((const uint8_t *)"stop", 4U)      == 0xA5U);
    assert(telem_crc8((const uint8_t *)"start", 5U)     == 0x3FU);
    assert(telem_crc8((const uint8_t *)"kp 28.5", 7U)   == 0x19U);
    assert(telem_crc8((const uint8_t *)"", 0U)          == 0x00U);
}

static telem_rx_status_t feed_str(telem_rx_parser_t *p, const char *s,
                                  char *out_cmd, size_t out_cap)
{
    telem_rx_status_t last = TELEM_RX_NONE;
    for (size_t i = 0U; s[i] != '\0'; i++) {
        telem_rx_status_t st = telem_rx_parser_feed(p, (uint8_t)s[i], out_cmd, out_cap);
        if (st != TELEM_RX_NONE) {
            last = st;
        }
    }
    return last;
}

static void test_rx_parser_valid_crlf_resync_and_crc_err(void)
{
    telem_rx_parser_t p;
    char cmd[TELEM_MAX_CMD_LEN + 1U];

    telem_rx_parser_init(&p);

    /* 1. Pre-$ boot noise ignored silently; LF and CRLF both accepted */
    memset(cmd, 0, sizeof(cmd));
    assert(feed_str(&p, "boot junk$stop*A5\r\n", cmd, sizeof(cmd)) == TELEM_RX_FRAME_OK);
    assert(strcmp(cmd, "stop") == 0);

    memset(cmd, 0, sizeof(cmd));
    assert(feed_str(&p, "$ping*DC\n", cmd, sizeof(cmd)) == TELEM_RX_FRAME_OK);
    assert(strcmp(cmd, "ping") == 0);

    /* Lowercase hex CRC and command with spaces */
    memset(cmd, 0, sizeof(cmd));
    assert(feed_str(&p, "$kp 28.5*19\r\n", cmd, sizeof(cmd)) == TELEM_RX_FRAME_OK);
    assert(strcmp(cmd, "kp 28.5") == 0);

    memset(cmd, 0, sizeof(cmd));
    assert(feed_str(&p, "$ping*dc\n", cmd, sizeof(cmd)) == TELEM_RX_FRAME_OK);
    assert(strcmp(cmd, "ping") == 0);

    /* 2. Nested $ mid-frame resyncs so emergency stop executes */
    memset(cmd, 0, sizeof(cmd));
    assert(feed_str(&p, "$corrupt$stop*A5\n", cmd, sizeof(cmd)) == TELEM_RX_FRAME_OK);
    assert(strcmp(cmd, "stop") == 0);

    /* Nested $ after overflow also resyncs cleanly */
    assert(telem_rx_parser_feed(&p, (uint8_t)'$', cmd, sizeof(cmd)) == TELEM_RX_NONE);
    for (size_t i = 0U; i < TELEM_MAX_CMD_LEN + 10U; i++) {
        assert(telem_rx_parser_feed(&p, (uint8_t)'a', cmd, sizeof(cmd)) == TELEM_RX_NONE);
    }
    memset(cmd, 0, sizeof(cmd));
    assert(feed_str(&p, "$stop*A5\n", cmd, sizeof(cmd)) == TELEM_RX_FRAME_OK);
    assert(strcmp(cmd, "stop") == 0);

    /* 3. Bad CRC and malformed hex */
    assert(feed_str(&p, "$stop*00\n", cmd, sizeof(cmd)) == TELEM_RX_CRC_ERR);
    assert(feed_str(&p, "$stop*ZZ\n", cmd, sizeof(cmd)) == TELEM_RX_CRC_ERR);
    assert(feed_str(&p, "$stop*A\n", cmd, sizeof(cmd)) == TELEM_RX_CRC_ERR);
    assert(feed_str(&p, "$stop*A5F\n", cmd, sizeof(cmd)) == TELEM_RX_CRC_ERR);

    /* 4. Missing *XX and empty frame */
    assert(feed_str(&p, "$stop\n", cmd, sizeof(cmd)) == TELEM_RX_CRC_ERR);
    assert(feed_str(&p, "$\n", cmd, sizeof(cmd)) == TELEM_RX_CRC_ERR);

    /* 5. Overflow > TELEM_MAX_CMD_LEN returns TELEM_RX_CRC_ERR on \n, then recovers */
    assert(telem_rx_parser_feed(&p, (uint8_t)'$', cmd, sizeof(cmd)) == TELEM_RX_NONE);
    for (size_t i = 0U; i < TELEM_MAX_CMD_LEN + 5U; i++) {
        assert(telem_rx_parser_feed(&p, (uint8_t)'x', cmd, sizeof(cmd)) == TELEM_RX_NONE);
    }
    assert(telem_rx_parser_feed(&p, (uint8_t)'\n', cmd, sizeof(cmd)) == TELEM_RX_CRC_ERR);

    memset(cmd, 0, sizeof(cmd));
    assert(feed_str(&p, "$ping*DC\n", cmd, sizeof(cmd)) == TELEM_RX_FRAME_OK);
    assert(strcmp(cmd, "ping") == 0);

    /* 6. Output buffer too small does not overflow */
    char tiny[4];
    assert(feed_str(&p, "$stop*A5\n", tiny, sizeof(tiny)) == TELEM_RX_CRC_ERR);
}

static void test_ringbuf_wrap_and_atomic_write_all(void)
{
    uint8_t storage[16];
    telem_ringbuf_t rb;
    uint8_t out = 0U;

    telem_rb_init(&rb, storage, (uint16_t)sizeof(storage));
    assert(telem_rb_free(&rb) == 15U);
    assert(!telem_rb_pop(&rb, &out));

    /* Fill 10 bytes */
    for (uint8_t i = 0U; i < 10U; i++) {
        assert(telem_rb_push(&rb, i));
    }
    assert(telem_rb_free(&rb) == 5U);

    /* Try write_all 6 when only 5 free -> returns false, zero bytes added */
    const uint8_t six[6] = { 0xA0U, 0xA1U, 0xA2U, 0xA3U, 0xA4U, 0xA5U };
    assert(!telem_rb_write_all(&rb, six, sizeof(six)));
    assert(telem_rb_free(&rb) == 5U);

    /* Pop 6 bytes */
    for (uint8_t i = 0U; i < 6U; i++) {
        assert(telem_rb_pop(&rb, &out));
        assert(out == i);
    }
    assert(telem_rb_free(&rb) == 11U);

    /* write_all 10 bytes (wraps around) -> true, 1 byte free */
    const uint8_t ten[10] = { 10U, 11U, 12U, 13U, 14U, 15U, 16U, 17U, 18U, 19U };
    assert(telem_rb_write_all(&rb, ten, sizeof(ten)));
    assert(telem_rb_free(&rb) == 1U);

    /* Atomic failure when 2 bytes requested with 1 free */
    const uint8_t two[2] = { 0xEEU, 0xFFU };
    assert(!telem_rb_write_all(&rb, two, sizeof(two)));
    assert(telem_rb_free(&rb) == 1U);

    /* Zero-length write_all succeeds */
    assert(telem_rb_write_all(&rb, two, 0U));
    assert(telem_rb_free(&rb) == 1U);

    /* Pop remaining 14 bytes in exact FIFO order (6..19) */
    for (uint8_t expected = 6U; expected < 20U; expected++) {
        assert(telem_rb_pop(&rb, &out));
        assert(out == expected);
    }
    assert(telem_rb_free(&rb) == 15U);
    assert(!telem_rb_pop(&rb, &out));

    /* Full capacity push check (15 succeeds, 16th fails) */
    for (uint8_t i = 0U; i < 15U; i++) {
        assert(telem_rb_push(&rb, i));
    }
    assert(telem_rb_free(&rb) == 0U);
    assert(!telem_rb_push(&rb, 99U));
}

static void test_fixed_point_parse_and_format(void)
{
    float f = 0.0f;
    uint32_t u = 0U;

    /* Parse valid floats */
    assert(telem_parse_float("28.5", &f) && float_near(f, 28.5f, 1e-4f));
    assert(telem_parse_float("0.01", &f) && float_near(f, 0.01f, 1e-5f));
    assert(telem_parse_float("-3.5", &f) && float_near(f, -3.5f, 1e-4f));
    assert(telem_parse_float("+12.345", &f) && float_near(f, 12.345f, 1e-4f));
    assert(telem_parse_float("100", &f) && float_near(f, 100.0f, 1e-4f));
    assert(telem_parse_float("0", &f) && float_near(f, 0.0f, 1e-5f));
    assert(telem_parse_float("-0.000", &f) && float_near(f, 0.0f, 1e-5f));

    /* Reject junk floats */
    assert(!telem_parse_float(NULL, &f));
    assert(!telem_parse_float("", &f));
    assert(!telem_parse_float("+", &f));
    assert(!telem_parse_float("-", &f));
    assert(!telem_parse_float(".", &f));
    assert(!telem_parse_float(".5", &f));
    assert(!telem_parse_float("5.", &f));
    assert(!telem_parse_float("25abc", &f));
    assert(!telem_parse_float("1.2.3", &f));
    assert(!telem_parse_float("1.2345", &f));
    assert(!telem_parse_float(" 25", &f));
    assert(!telem_parse_float("25 ", &f));

    /* Parse valid u32 */
    assert(telem_parse_u32("0", &u) && u == 0U);
    assert(telem_parse_u32("25", &u) && u == 25U);
    assert(telem_parse_u32("4294967295", &u) && u == 4294967295U);

    /* Reject junk u32 */
    assert(!telem_parse_u32(NULL, &u));
    assert(!telem_parse_u32("", &u));
    assert(!telem_parse_u32("25.5", &u));
    assert(!telem_parse_u32("-5", &u));
    assert(!telem_parse_u32("+5", &u));
    assert(!telem_parse_u32("25abc", &u));
    assert(!telem_parse_u32("4294967296", &u));
    assert(!telem_parse_u32(" 25", &u));

    /* Format status: normal running frame */
    char buf[128];
    size_t n = telem_format_status(buf, sizeof(buf),
                                   12450U, true, 1U, 0x18U,
                                   true, 0.0f, 0.0f, 100.0f, 100.0f);
    const char *exp_run =
        "T,ms=12450,st=RUN,p=1,s=00011000,pos=0.00,cmd=0.00,L=100.0,R=100.0\n";
    assert(n == strlen(exp_run));
    assert(strcmp(buf, exp_run) == 0);

    /* Bit-order check: norm_mask=0x01 (bit 0 = leftmost) -> "s=10000000" */
    n = telem_format_status(buf, sizeof(buf),
                            1U, true, 2U, 0x01U,
                            true, -2.346f, 12.05f, -0.04f, -0.06f);
    const char *exp_bits =
        "T,ms=1,st=RUN,p=2,s=10000000,pos=-2.35,cmd=12.05,L=0.0,R=-0.1\n";
    assert(n == strlen(exp_bits));
    assert(strcmp(buf, exp_bits) == 0);

    /* Lost-line & rounding-carry & neg-zero check */
    n = telem_format_status(buf, sizeof(buf),
                            12530U, false, 1U, 0x00U,
                            false, -0.004f, -0.004f, 99.996f, -99.96f);
    const char *exp_lost =
        "T,ms=12530,st=IDLE,p=1,s=00000000,pos=LOST,cmd=0.00,L=100.0,R=-100.0\n";
    assert(n == strlen(exp_lost));
    assert(strcmp(buf, exp_lost) == 0);

    /* Small buffer and exact-fit / off-by-one boundary checks */
    char small_buf[16];
    assert(telem_format_status(small_buf, sizeof(small_buf),
                               12450U, true, 1U, 0x18U,
                               true, 0.0f, 0.0f, 100.0f, 100.0f) == 0U);
    assert(small_buf[0] == '\0');
    assert(telem_format_status(buf, strlen(exp_run),
                               12450U, true, 1U, 0x18U,
                               true, 0.0f, 0.0f, 100.0f, 100.0f) == 0U);
    assert(telem_format_status(buf, strlen(exp_run) + 1U,
                               12450U, true, 1U, 0x18U,
                               true, 0.0f, 0.0f, 100.0f, 100.0f) == strlen(exp_run));
    assert(strcmp(buf, exp_run) == 0);

    /* Format cfg */
    n = telem_format_cfg(buf, sizeof(buf),
                         false, 1U, 80.0f, 28.5f, 0.8f, 0.2f, 1.0f, 25U, 3U);
    const char *exp_cfg =
        "CFG st=IDLE p=1 spd=80.00 kp=28.50 kd=0.80 a=0.20 sc=1.00 rate=25 drop=3\n";
    assert(n == strlen(exp_cfg));
    assert(strcmp(buf, exp_cfg) == 0);

    /* Format cfg rounding carry + neg zero + RUN */
    n = telem_format_cfg(buf, sizeof(buf),
                         true, 2U, 99.996f, -0.004f, 0.006f, 0.25f, 1.0f, 50U, 0U);
    const char *exp_cfg2 =
        "CFG st=RUN p=2 spd=100.00 kp=0.00 kd=0.01 a=0.25 sc=1.00 rate=50 drop=0\n";
    assert(n == strlen(exp_cfg2));
    assert(strcmp(buf, exp_cfg2) == 0);

    assert(telem_format_cfg(small_buf, sizeof(small_buf),
                            false, 1U, 80.0f, 28.5f, 0.8f, 0.2f, 1.0f, 25U, 3U) == 0U);
    assert(telem_format_cfg(buf, strlen(exp_cfg),
                            false, 1U, 80.0f, 28.5f, 0.8f, 0.2f, 1.0f, 25U, 3U) == 0U);
    assert(telem_format_cfg(buf, strlen(exp_cfg) + 1U,
                            false, 1U, 80.0f, 28.5f, 0.8f, 0.2f, 1.0f, 25U, 3U) == strlen(exp_cfg));
    assert(strcmp(buf, exp_cfg) == 0);
}

int main(void)
{
    test_crc8_vectors();
    test_rx_parser_valid_crlf_resync_and_crc_err();
    test_ringbuf_wrap_and_atomic_write_all();
    test_fixed_point_parse_and_format();
    puts("test_telemetry_proto: ALL PASSED");
    return 0;
}
