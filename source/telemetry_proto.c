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

static void fmt_bits8_lsb_first(fmt_writer_t *w, uint8_t mask)
{
    for (uint8_t i = 0U; i < 8U; i++) {
        fmt_char(w, ((mask & (uint8_t)(1U << i)) != 0U) ? '1' : '0');
    }
}

static void fmt_path_tail(fmt_writer_t *w, const char *path, size_t max_chars)
{
    if ((path == NULL) || (path[0] == '\0')) {
        fmt_char(w, '-');
        return;
    }
    size_t len = 0U;
    while (path[len] != '\0') {
        len++;
    }
    size_t start = (len > max_chars) ? (len - max_chars) : 0U;
    if (start > 0U) {
        fmt_str(w, "..");
    }
    for (size_t i = start; i < len; i++) {
        fmt_char(w, path[i]);
    }
}

size_t telem_format_maze_status(char *out, size_t cap,
                                uint32_t t_ms, bool running,
                                const char *mode_str, const char *maze_state_str,
                                uint8_t preset,
                                uint8_t raw_mask, uint8_t norm_mask,
                                uint8_t active_bits, uint16_t flicker_cnt,
                                bool line_seen, float line_pos, float last_valid_pos,
                                float turn_cmd, float speed_left, float speed_right)
{
    fmt_writer_t w = { out, cap, 0U, (out == NULL) || (cap == 0U) };

    fmt_str(&w, "T,ms=");
    fmt_u32(&w, t_ms);
    fmt_str(&w, ",st=");
    fmt_str(&w, running ? "RUN" : "IDLE");
    fmt_str(&w, ",m=");
    fmt_str(&w, (mode_str != NULL) ? mode_str : "R1");
    fmt_str(&w, ",ms2=");
    fmt_str(&w, (maze_state_str != NULL) ? maze_state_str : "IDLE");
    fmt_str(&w, ",p=");
    fmt_u32(&w, (uint32_t)preset);
    fmt_str(&w, ",raw=");
    fmt_bits8_lsb_first(&w, raw_mask);
    fmt_str(&w, ",s=");
    fmt_bits8_lsb_first(&w, norm_mask);
    fmt_str(&w, ",n=");
    fmt_u32(&w, (uint32_t)active_bits);
    fmt_str(&w, ",flk=");
    fmt_u32(&w, (uint32_t)flicker_cnt);
    fmt_str(&w, ",pos=");
    if (line_seen) {
        fmt_fixed(&w, line_pos, 2U);
    } else {
        fmt_str(&w, "LOST");
    }
    fmt_str(&w, ",lp=");
    fmt_fixed(&w, last_valid_pos, 2U);
    fmt_str(&w, ",cmd=");
    fmt_fixed(&w, turn_cmd, 1U);
    fmt_str(&w, ",L=");
    fmt_fixed(&w, speed_left, 1U);
    fmt_str(&w, ",R=");
    fmt_fixed(&w, speed_right, 1U);
    fmt_char(&w, '\n');

    return fmt_finish(&w);
}

size_t telem_format_state_change(char *out, size_t cap,
                                 uint32_t t_ms,
                                 const char *from_state, const char *to_state,
                                 uint8_t raw_mask, uint8_t norm_mask,
                                 uint8_t active_bits, float last_valid_pos,
                                 bool saw_left, bool saw_right)
{
    fmt_writer_t w = { out, cap, 0U, (out == NULL) || (cap == 0U) };

    fmt_str(&w, "S,ms=");
    fmt_u32(&w, t_ms);
    fmt_char(&w, ',');
    fmt_str(&w, (from_state != NULL) ? from_state : "?");
    fmt_str(&w, "->");
    fmt_str(&w, (to_state != NULL) ? to_state : "?");
    fmt_str(&w, ",raw=");
    fmt_bits8_lsb_first(&w, raw_mask);
    fmt_str(&w, ",s=");
    fmt_bits8_lsb_first(&w, norm_mask);
    fmt_str(&w, ",n=");
    fmt_u32(&w, (uint32_t)active_bits);
    fmt_str(&w, ",lp=");
    fmt_fixed(&w, last_valid_pos, 2U);
    fmt_str(&w, ",sl=");
    fmt_u32(&w, saw_left ? 1U : 0U);
    fmt_str(&w, ",sr=");
    fmt_u32(&w, saw_right ? 1U : 0U);
    fmt_char(&w, '\n');

    return fmt_finish(&w);
}

size_t telem_format_junction_event(char *out, size_t cap,
                                   uint16_t idx, uint32_t t_ms,
                                   const char *node_str, char decision_ch,
                                   uint16_t cross_ms,
                                   uint8_t raw_mask, uint8_t norm_mask,
                                   const char *opt_path, const char *raw_path)
{
    fmt_writer_t w = { out, cap, 0U, (out == NULL) || (cap == 0U) };

    fmt_str(&w, "J,idx=");
    fmt_u32(&w, (uint32_t)idx);
    fmt_str(&w, ",ms=");
    fmt_u32(&w, t_ms);
    fmt_str(&w, ",node=");
    fmt_str(&w, (node_str != NULL) ? node_str : "?");
    fmt_str(&w, ",dec=");
    fmt_char(&w, (decision_ch != '\0') ? decision_ch : '?');
    fmt_str(&w, ",xms=");
    fmt_u32(&w, (uint32_t)cross_ms);
    fmt_str(&w, ",raw=");
    fmt_bits8_lsb_first(&w, raw_mask);
    fmt_str(&w, ",s=");
    fmt_bits8_lsb_first(&w, norm_mask);
    fmt_str(&w, ",opt=");
    fmt_path_tail(&w, opt_path, 24U);
    fmt_str(&w, ",rawp=");
    fmt_path_tail(&w, raw_path, 24U);
    fmt_char(&w, '\n');

    return fmt_finish(&w);
}

size_t telem_format_run_end(char *out, size_t cap,
                            uint32_t t_ms, const char *stop_reason,
                            const char *mode_str, bool solved, uint16_t event_total,
                            const char *opt_path, const char *raw_path)
{
    fmt_writer_t w = { out, cap, 0U, (out == NULL) || (cap == 0U) };

    fmt_str(&w, "E,ms=");
    fmt_u32(&w, t_ms);
    fmt_str(&w, ",stop=");
    fmt_str(&w, (stop_reason != NULL) ? stop_reason : "?");
    fmt_str(&w, ",m=");
    fmt_str(&w, (mode_str != NULL) ? mode_str : "R1");
    fmt_str(&w, ",solved=");
    fmt_u32(&w, solved ? 1U : 0U);
    fmt_str(&w, ",ev=");
    fmt_u32(&w, (uint32_t)event_total);
    fmt_str(&w, ",opt=");
    fmt_path_tail(&w, opt_path, 28U);
    fmt_str(&w, ",rawp=");
    fmt_path_tail(&w, raw_path, 28U);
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

/* -------------------------------------------------------------------------
 * Command Dispatcher & IDLE-Only Safety Interlocks
 * ------------------------------------------------------------------------- */

typedef enum {
    CMD_UNKNOWN = 0,
    CMD_STOP,
    CMD_START,
    CMD_KP,
    CMD_KD,
    CMD_ALPHA,
    CMD_SPD,
    CMD_SCALE,
    CMD_PRESET,
    CMD_RATE,
    CMD_GET,
    CMD_PING
} telem_cmd_id_t;

static bool is_cmd_space(char c)
{
    return (c == ' ') || (c == '\t');
}

static char ascii_tolower(char c)
{
    if ((c >= 'A') && (c <= 'Z')) {
        return (char)(c + ('a' - 'A'));
    }
    return c;
}

static bool tok_ieq(const char *tok, size_t len, const char *lit)
{
    size_t i = 0U;
    while (lit[i] != '\0') {
        if (i >= len) {
            return false;
        }
        if (ascii_tolower(tok[i]) != lit[i]) {
            return false;
        }
        i++;
    }
    return (i == len);
}

static telem_cmd_id_t match_cmd_verb(const char *verb, size_t len)
{
    if (tok_ieq(verb, len, "stop")) {
        return CMD_STOP;
    }
    if (tok_ieq(verb, len, "start")) {
        return CMD_START;
    }
    if (tok_ieq(verb, len, "kp")) {
        return CMD_KP;
    }
    if (tok_ieq(verb, len, "kd")) {
        return CMD_KD;
    }
    if (tok_ieq(verb, len, "alpha")) {
        return CMD_ALPHA;
    }
    if (tok_ieq(verb, len, "spd")) {
        return CMD_SPD;
    }
    if (tok_ieq(verb, len, "scale")) {
        return CMD_SCALE;
    }
    if (tok_ieq(verb, len, "preset")) {
        return CMD_PRESET;
    }
    if (tok_ieq(verb, len, "rate")) {
        return CMD_RATE;
    }
    if (tok_ieq(verb, len, "get")) {
        return CMD_GET;
    }
    if (tok_ieq(verb, len, "ping")) {
        return CMD_PING;
    }
    return CMD_UNKNOWN;
}

static bool cmd_requires_idle(telem_cmd_id_t id)
{
    switch (id) {
        case CMD_START:
        case CMD_KP:
        case CMD_KD:
        case CMD_ALPHA:
        case CMD_SPD:
        case CMD_SCALE:
        case CMD_PRESET:
            return true;
        default:
            return false;
    }
}

static bool cmd_takes_arg(telem_cmd_id_t id)
{
    switch (id) {
        case CMD_KP:
        case CMD_KD:
        case CMD_ALPHA:
        case CMD_SPD:
        case CMD_SCALE:
        case CMD_PRESET:
        case CMD_RATE:
            return true;
        default:
            return false;
    }
}

static size_t fmt_reply_str(char *reply, size_t reply_cap, const char *s)
{
    fmt_writer_t w = { reply, reply_cap, 0U, (reply == NULL) || (reply_cap == 0U) };
    fmt_str(&w, s);
    return fmt_finish(&w);
}

static size_t fmt_reply_ok_fixed(char *reply, size_t reply_cap, const char *key, float val)
{
    fmt_writer_t w = { reply, reply_cap, 0U, (reply == NULL) || (reply_cap == 0U) };
    fmt_str(&w, "OK ");
    fmt_str(&w, key);
    fmt_char(&w, '=');
    fmt_fixed(&w, val, 2U);
    fmt_char(&w, '\n');
    return fmt_finish(&w);
}

static size_t fmt_reply_ok_u32(char *reply, size_t reply_cap, const char *key, uint32_t val)
{
    fmt_writer_t w = { reply, reply_cap, 0U, (reply == NULL) || (reply_cap == 0U) };
    fmt_str(&w, "OK ");
    fmt_str(&w, key);
    fmt_char(&w, '=');
    fmt_u32(&w, val);
    fmt_char(&w, '\n');
    return fmt_finish(&w);
}

size_t telem_handle_command(const char *cmd_line,
                            telem_state_t *state,
                            telem_actions_t *actions,
                            char *reply, size_t reply_cap)
{
    if ((state == NULL) || (actions == NULL)) {
        if ((reply != NULL) && (reply_cap > 0U)) {
            reply[0] = '\0';
        }
        return 0U;
    }
    if (cmd_line == NULL) {
        return fmt_reply_str(reply, reply_cap, "ERR CMD\n");
    }

    const char *p = cmd_line;
    while (is_cmd_space(*p)) {
        p++;
    }
    if (*p == '\0') {
        return fmt_reply_str(reply, reply_cap, "ERR CMD\n");
    }

    const char *verb = p;
    while ((*p != '\0') && !is_cmd_space(*p)) {
        p++;
    }
    size_t verb_len = (size_t)(p - verb);

    while (is_cmd_space(*p)) {
        p++;
    }

    const char *arg = NULL;
    size_t arg_len = 0U;
    bool has_arg = false;
    bool has_extra = false;

    if (*p != '\0') {
        has_arg = true;
        arg = p;
        while ((*p != '\0') && !is_cmd_space(*p)) {
            p++;
        }
        arg_len = (size_t)(p - arg);

        while (is_cmd_space(*p)) {
            p++;
        }
        if (*p != '\0') {
            has_extra = true;
        }
    }

    telem_cmd_id_t cmd = match_cmd_verb(verb, verb_len);
    if (cmd == CMD_UNKNOWN) {
        return fmt_reply_str(reply, reply_cap, "ERR CMD\n");
    }

    if (state->running && cmd_requires_idle(cmd)) {
        return fmt_reply_str(reply, reply_cap, "ERR RUNNING\n");
    }

    char arg_buf[TELEM_MAX_CMD_LEN + 1U];
    if (cmd_takes_arg(cmd)) {
        if (!has_arg || has_extra || (arg_len >= sizeof(arg_buf))) {
            return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
        }
        for (size_t i = 0U; i < arg_len; i++) {
            arg_buf[i] = arg[i];
        }
        arg_buf[arg_len] = '\0';
    } else {
        if (has_arg) {
            return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
        }
    }

    switch (cmd) {
        case CMD_STOP:
            actions->req_stop = true;
            return fmt_reply_str(reply, reply_cap, "OK st=IDLE\n");

        case CMD_START:
            actions->req_start = true;
            return fmt_reply_str(reply, reply_cap, "OK st=RUN\n");

        case CMD_PING:
            return fmt_reply_str(reply, reply_cap, "PONG\n");

        case CMD_GET:
            return telem_format_cfg(reply, reply_cap,
                                    state->running, state->active_preset,
                                    state->base_speed, state->kp, state->kd,
                                    state->d_alpha, state->drive_scale,
                                    state->rate_hz, state->tx_drops);

        case CMD_KP: {
            float v = 0.0f;
            if (!telem_parse_float(arg_buf, &v) || (v < 0.0f) || (v > 200.0f)) {
                return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
            }
            state->kp = v;
            actions->params_changed = true;
            return fmt_reply_ok_fixed(reply, reply_cap, "kp", v);
        }

        case CMD_KD: {
            float v = 0.0f;
            if (!telem_parse_float(arg_buf, &v) || (v < 0.0f) || (v > 50.0f)) {
                return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
            }
            state->kd = v;
            actions->params_changed = true;
            return fmt_reply_ok_fixed(reply, reply_cap, "kd", v);
        }

        case CMD_ALPHA: {
            float v = 0.0f;
            if (!telem_parse_float(arg_buf, &v) || (v < 0.01f) || (v > 1.00f)) {
                return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
            }
            state->d_alpha = v;
            actions->params_changed = true;
            return fmt_reply_ok_fixed(reply, reply_cap, "a", v);
        }

        case CMD_SPD: {
            float v = 0.0f;
            if (!telem_parse_float(arg_buf, &v) || (v < 0.0f) || (v > 100.0f)) {
                return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
            }
            state->base_speed = v;
            actions->params_changed = true;
            return fmt_reply_ok_fixed(reply, reply_cap, "spd", v);
        }

        case CMD_SCALE: {
            float v = 0.0f;
            if (!telem_parse_float(arg_buf, &v) || (v < 0.10f) || (v > 1.00f)) {
                return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
            }
            state->drive_scale = v;
            actions->params_changed = true;
            return fmt_reply_ok_fixed(reply, reply_cap, "sc", v);
        }

        case CMD_PRESET: {
            uint32_t u = 0U;
            if (!telem_parse_u32(arg_buf, &u) || ((u != 1U) && (u != 2U))) {
                return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
            }
            actions->req_preset = (uint8_t)u;
            return fmt_reply_ok_u32(reply, reply_cap, "p", u);
        }

        case CMD_RATE: {
            uint32_t u = 0U;
            if (!telem_parse_u32(arg_buf, &u) || (u > 50U)) {
                return fmt_reply_str(reply, reply_cap, "ERR RANGE\n");
            }
            state->rate_hz = (uint8_t)u;
            actions->rate_changed = true;
            actions->new_rate_hz = (uint8_t)u;
            return fmt_reply_ok_u32(reply, reply_cap, "rate", u);
        }

        default:
            return fmt_reply_str(reply, reply_cap, "ERR CMD\n");
    }
}

void telem_arbitrate_tick(bool is_running,
                          bool sw2_stop,
                          bool sw2_start,
                          bool sw2_hold,
                          bool sw2_is_pressed,
                          const telem_actions_t *telem_act,
                          telem_decision_t *out)
{
    if (out == NULL) {
        return;
    }

    out->start_robot          = false;
    out->stop_robot           = false;
    out->consume_sw2_press    = false;
    out->switch_preset        = false;
    out->load_preset          = 0U;
    out->remote_start_blocked = false;

    const bool req_stop   = (telem_act != NULL) && telem_act->req_stop;
    const bool req_start  = (telem_act != NULL) && telem_act->req_start;
    const uint8_t req_pre = (telem_act != NULL) ? telem_act->req_preset : 0U;

    if (is_running) {
        if (sw2_stop || req_stop) {
            out->stop_robot        = true;
            out->consume_sw2_press = sw2_stop;
        }
        return;
    }

    if (sw2_hold) {
        out->switch_preset = true;
    } else if (req_pre != 0U) {
        out->load_preset = req_pre;
    }

    if (req_start && !req_stop && (sw2_is_pressed || sw2_hold)) {
        out->consume_sw2_press    = true;
        out->remote_start_blocked = true;
    }

    if (!req_stop && (sw2_start || (req_start && !sw2_is_pressed && !sw2_hold))) {
        out->start_robot = true;
    }
}
