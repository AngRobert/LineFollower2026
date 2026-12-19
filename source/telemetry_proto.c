#include "telemetry_proto.h"

/* -------------------------------------------------------------------------
 * Ring buffer (1-slot sentinel; usable capacity = size - 1)
 * ------------------------------------------------------------------------- */

void telem_rb_init(telem_ringbuf_t *rb, uint8_t *storage, uint16_t size)
{
    if (rb == NULL) {
        return;
    }
    rb->buf = storage;
    rb->size = (storage != NULL) ? size : 0U;
    rb->head = 0U;
    rb->tail = 0U;
}

uint16_t telem_rb_free(const telem_ringbuf_t *rb)
{
    if ((rb == NULL) || (rb->buf == NULL) || (rb->size < 2U)) {
        return 0U;
    }
    uint16_t head = rb->head;
    uint16_t tail = rb->tail;
    uint32_t size = (uint32_t)rb->size;
    return (uint16_t)(((uint32_t)tail + size - (uint32_t)head - 1U) % size);
}

bool telem_rb_push(telem_ringbuf_t *rb, uint8_t byte)
{
    if ((rb == NULL) || (rb->buf == NULL) || (rb->size < 2U)) {
        return false;
    }
    uint16_t head = rb->head;
    uint16_t next = (uint16_t)(head + 1U);
    if (next >= rb->size) {
        next = 0U;
    }
    if (next == rb->tail) {
        return false;
    }
    ((volatile uint8_t *)rb->buf)[head] = byte;
    rb->head = next;
    return true;
}

bool telem_rb_pop(telem_ringbuf_t *rb, uint8_t *out)
{
    if ((rb == NULL) || (rb->buf == NULL) || (rb->size < 2U) || (out == NULL)) {
        return false;
    }
    uint16_t tail = rb->tail;
    if (tail == rb->head) {
        return false;
    }
    uint8_t byte = ((const volatile uint8_t *)rb->buf)[tail];
    uint16_t next = (uint16_t)(tail + 1U);
    if (next >= rb->size) {
        next = 0U;
    }
    rb->tail = next;
    *out = byte;
    return true;
}

bool telem_rb_write_all(telem_ringbuf_t *rb, const uint8_t *data, size_t len)
{
    if ((rb == NULL) || (rb->buf == NULL) || (rb->size < 2U)) {
        return false;
    }
    if (len == 0U) {
        return true;
    }
    if (data == NULL) {
        return false;
    }
    if (len > (size_t)telem_rb_free(rb)) {
        return false;
    }

    volatile uint8_t *vbuf = (volatile uint8_t *)rb->buf;
    uint16_t head = rb->head;
    uint16_t size = rb->size;
    for (size_t i = 0U; i < len; i++) {
        vbuf[head] = data[i];
        head = (uint16_t)(head + 1U);
        if (head >= size) {
            head = 0U;
        }
    }
    rb->head = head;
    return true;
}

/* -------------------------------------------------------------------------
 * CRC-8 (poly 0x07, init 0x00, no reflect, no xorout)
 * ------------------------------------------------------------------------- */

uint8_t telem_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00U;
    if (data == NULL) {
        return 0x00U;
    }
    for (size_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((uint8_t)(crc << 1U) ^ 0x07U);
            } else {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return crc;
}

/* -------------------------------------------------------------------------
 * RX Frame Extractor: $<cmd>*<XX>\n (also accepts \r\n)
 * ------------------------------------------------------------------------- */

static bool parse_hex_nibble(char c, uint8_t *out)
{
    if ((c >= '0') && (c <= '9')) {
        *out = (uint8_t)(c - '0');
        return true;
    }
    if ((c >= 'A') && (c <= 'F')) {
        *out = (uint8_t)(10 + (c - 'A'));
        return true;
    }
    if ((c >= 'a') && (c <= 'f')) {
        *out = (uint8_t)(10 + (c - 'a'));
        return true;
    }
    return false;
}

void telem_rx_parser_init(telem_rx_parser_t *p)
{
    if (p == NULL) {
        return;
    }
    p->buf[0] = '\0';
    p->len = 0U;
    p->in_frame = false;
    p->overflow = false;
}

telem_rx_status_t telem_rx_parser_feed(telem_rx_parser_t *p, uint8_t byte,
                                       char *out_cmd, size_t out_cap)
{
    if (p == NULL) {
        return TELEM_RX_NONE;
    }

    if (byte == (uint8_t)'$') {
        p->len = 0U;
        p->in_frame = true;
        p->overflow = false;
        return TELEM_RX_NONE;
    }

    if (!p->in_frame) {
        return TELEM_RX_NONE;
    }

    if (byte == (uint8_t)'\r') {
        return TELEM_RX_NONE;
    }

    if (byte == (uint8_t)'\n') {
        bool overflow = p->overflow;
        uint8_t len = p->len;
        p->in_frame = false;
        p->len = 0U;
        p->overflow = false;

        if (overflow || (len < 3U)) {
            return TELEM_RX_CRC_ERR;
        }

        size_t star_idx = (size_t)(len - 3U);
        if (p->buf[star_idx] != '*') {
            return TELEM_RX_CRC_ERR;
        }

        uint8_t hi = 0U;
        uint8_t lo = 0U;
        if (!parse_hex_nibble(p->buf[star_idx + 1U], &hi) ||
            !parse_hex_nibble(p->buf[star_idx + 2U], &lo)) {
            return TELEM_RX_CRC_ERR;
        }

        uint8_t expected_crc = (uint8_t)((uint8_t)(hi << 4U) | lo);
        uint8_t actual_crc = telem_crc8((const uint8_t *)p->buf, star_idx);
        if (actual_crc != expected_crc) {
            return TELEM_RX_CRC_ERR;
        }

        if ((out_cmd == NULL) || (out_cap <= star_idx)) {
            return TELEM_RX_CRC_ERR;
        }

        for (size_t i = 0U; i < star_idx; i++) {
            out_cmd[i] = p->buf[i];
        }
        out_cmd[star_idx] = '\0';
        return TELEM_RX_FRAME_OK;
    }

    if (p->len < TELEM_MAX_CMD_LEN) {
        p->buf[p->len] = (char)byte;
        p->len = (uint8_t)(p->len + 1U);
    } else {
        p->overflow = true;
    }
    return TELEM_RX_NONE;
}

/* -------------------------------------------------------------------------
 * Fixed-point numeric parsers (no stdio / strtof / heap)
 * ------------------------------------------------------------------------- */

bool telem_parse_u32(const char *s, uint32_t *out)
{
    if ((s == NULL) || (out == NULL) || (*s == '\0')) {
        return false;
    }

    uint32_t val = 0U;
    for (const char *p = s; *p != '\0'; p++) {
        if ((*p < '0') || (*p > '9')) {
            return false;
        }
        uint32_t d = (uint32_t)(*p - '0');
        if (val > ((UINT32_MAX - d) / 10U)) {
            return false;
        }
        val = (val * 10U) + d;
    }

    *out = val;
    return true;
}

bool telem_parse_float(const char *s, float *out)
{
    if ((s == NULL) || (out == NULL) || (*s == '\0')) {
        return false;
    }

    const char *p = s;
    bool neg = false;
    if (*p == '-') {
        neg = true;
        p++;
    } else if (*p == '+') {
        p++;
    }

    if ((*p < '0') || (*p > '9')) {
        return false;
    }

    uint32_t int_part = 0U;
    while ((*p >= '0') && (*p <= '9')) {
        uint32_t d = (uint32_t)(*p - '0');
        if (int_part > ((UINT32_MAX - d) / 10U)) {
            return false;
        }
        int_part = (int_part * 10U) + d;
        p++;
    }

    uint32_t frac_part = 0U;
    uint32_t frac_div = 1U;
    if (*p == '.') {
        p++;
        uint8_t frac_digits = 0U;
        while ((*p >= '0') && (*p <= '9')) {
            if (frac_digits >= 3U) {
                return false;
            }
            uint32_t d = (uint32_t)(*p - '0');
            frac_part = (frac_part * 10U) + d;
            frac_div *= 10U;
            frac_digits++;
            p++;
        }
        if (frac_digits == 0U) {
            return false;
        }
    }

    if (*p != '\0') {
        return false;
    }

    float val = (float)int_part + ((float)frac_part / (float)frac_div);
    if (neg && (val != 0.0f)) {
        val = -val;
    }
    *out = val;
    return true;
}

/* -------------------------------------------------------------------------
 * Integer-only formatters (zero %f, zero stdio)
 * ------------------------------------------------------------------------- */

typedef struct {
    char *buf;
    size_t cap;
    size_t pos;
    bool err;
} fmt_writer_t;

static void fmt_char(fmt_writer_t *w, char c)
{
    if (w->err || (w->pos + 1U >= w->cap)) {
        w->err = true;
        return;
    }
    w->buf[w->pos] = c;
    w->pos++;
}

static void fmt_str(fmt_writer_t *w, const char *s)
{
    while (*s != '\0') {
        fmt_char(w, *s);
        s++;
    }
}

static void fmt_u32(fmt_writer_t *w, uint32_t val)
{
    char digits[10];
    size_t n = 0U;

    do {
        digits[n] = (char)('0' + (val % 10U));
        val /= 10U;
        n++;
    } while (val != 0U);

    while (n > 0U) {
        n--;
        fmt_char(w, digits[n]);
    }
}

static void fmt_fixed(fmt_writer_t *w, float val, uint8_t decimals)
{
    if (!(val == val)) {
        val = 0.0f;
    }

    bool neg = (val < 0.0f);
    float mag = neg ? -val : val;
    if (mag > 20000000.0f) {
        mag = 20000000.0f;
    }

    uint32_t scale = (decimals == 1U) ? 10U : 100U;
    uint32_t scaled = (uint32_t)((mag * (float)scale) + 0.5f);

    if (neg && (scaled != 0U)) {
        fmt_char(w, '-');
    }

    uint32_t whole = scaled / scale;
    uint32_t frac = scaled % scale;

    fmt_u32(w, whole);
    fmt_char(w, '.');
    if (decimals == 2U) {
        fmt_char(w, (char)('0' + (frac / 10U)));
        fmt_char(w, (char)('0' + (frac % 10U)));
    } else {
        fmt_char(w, (char)('0' + frac));
    }
}

static size_t fmt_finish(fmt_writer_t *w)
{
    if (w->err || (w->buf == NULL) || (w->cap == 0U)) {
        if ((w->buf != NULL) && (w->cap > 0U)) {
            w->buf[0] = '\0';
        }
        return 0U;
    }
    w->buf[w->pos] = '\0';
    return w->pos;
}

size_t telem_format_status(char *out, size_t cap,
                           uint32_t t_ms, bool running, uint8_t preset,
                           uint8_t norm_mask, bool line_seen,
                           float line_pos, float turn_cmd,
                           float speed_left, float speed_right)
{
    fmt_writer_t w = { out, cap, 0U, (out == NULL) || (cap == 0U) };

    fmt_str(&w, "T,ms=");
    fmt_u32(&w, t_ms);
    fmt_str(&w, ",st=");
    fmt_str(&w, running ? "RUN" : "IDLE");
    fmt_str(&w, ",p=");
    fmt_u32(&w, (uint32_t)preset);
    fmt_str(&w, ",s=");
    for (uint8_t i = 0U; i < 8U; i++) {
        fmt_char(&w, ((norm_mask & (uint8_t)(1U << i)) != 0U) ? '1' : '0');
    }
    fmt_str(&w, ",pos=");
    if (line_seen) {
        fmt_fixed(&w, line_pos, 2U);
    } else {
        fmt_str(&w, "LOST");
    }
    fmt_str(&w, ",cmd=");
    fmt_fixed(&w, turn_cmd, 2U);
    fmt_str(&w, ",L=");
    fmt_fixed(&w, speed_left, 1U);
    fmt_str(&w, ",R=");
    fmt_fixed(&w, speed_right, 1U);
    fmt_char(&w, '\n');

    return fmt_finish(&w);
}

size_t telem_format_cfg(char *out, size_t cap,
                        bool running, uint8_t preset,
                        float base_speed, float kp, float kd,
                        float d_alpha, float drive_scale,
                        uint8_t rate_hz, uint32_t tx_drops)
{
    fmt_writer_t w = { out, cap, 0U, (out == NULL) || (cap == 0U) };

    fmt_str(&w, "CFG st=");
    fmt_str(&w, running ? "RUN" : "IDLE");
    fmt_str(&w, " p=");
    fmt_u32(&w, (uint32_t)preset);
    fmt_str(&w, " spd=");
    fmt_fixed(&w, base_speed, 2U);
    fmt_str(&w, " kp=");
    fmt_fixed(&w, kp, 2U);
    fmt_str(&w, " kd=");
    fmt_fixed(&w, kd, 2U);
    fmt_str(&w, " a=");
    fmt_fixed(&w, d_alpha, 2U);
    fmt_str(&w, " sc=");
    fmt_fixed(&w, drive_scale, 2U);
    fmt_str(&w, " rate=");
    fmt_u32(&w, (uint32_t)rate_hz);
    fmt_str(&w, " drop=");
    fmt_u32(&w, tx_drops);
    fmt_char(&w, '\n');

    return fmt_finish(&w);
}
