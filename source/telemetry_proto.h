#ifndef TELEMETRY_PROTO_H
#define TELEMETRY_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TELEM_MAX_CMD_LEN 80U

typedef struct {
    uint8_t *buf;
    uint16_t size;
    volatile uint16_t head;
    volatile uint16_t tail;
} telem_ringbuf_t;

typedef enum {
    TELEM_RX_NONE = 0,
    TELEM_RX_FRAME_OK,
    TELEM_RX_CRC_ERR
} telem_rx_status_t;

typedef struct {
    char buf[TELEM_MAX_CMD_LEN + 1U];
    uint8_t len;
    bool in_frame;
    bool overflow;
} telem_rx_parser_t;

void telem_rb_init(telem_ringbuf_t *rb, uint8_t *storage, uint16_t size);
uint16_t telem_rb_free(const telem_ringbuf_t *rb);
bool telem_rb_push(telem_ringbuf_t *rb, uint8_t byte);
bool telem_rb_pop(telem_ringbuf_t *rb, uint8_t *out);
bool telem_rb_write_all(telem_ringbuf_t *rb, const uint8_t *data, size_t len);

uint8_t telem_crc8(const uint8_t *data, size_t len);

void telem_rx_parser_init(telem_rx_parser_t *p);
telem_rx_status_t telem_rx_parser_feed(telem_rx_parser_t *p, uint8_t byte,
                                       char *out_cmd, size_t out_cap);

bool telem_parse_float(const char *s, float *out);
bool telem_parse_u32(const char *s, uint32_t *out);

size_t telem_format_status(char *out, size_t cap,
                           uint32_t t_ms, bool running, uint8_t preset,
                           uint8_t norm_mask, bool line_seen,
                           float line_pos, float turn_cmd,
                           float speed_left, float speed_right);

size_t telem_format_cfg(char *out, size_t cap,
                        bool running, uint8_t preset,
                        float base_speed, float kp, float kd,
                        float d_alpha, float drive_scale,
                        uint8_t rate_hz, uint32_t tx_drops);

#endif /* TELEMETRY_PROTO_H */
