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

typedef struct {
    float drive_scale;
    float base_speed;
    float kp;
    float kd;
    float d_alpha;
    uint8_t active_preset;
    bool running;
    uint8_t rate_hz;
    uint32_t tx_drops;
} telem_state_t;

typedef struct {
    bool req_stop;
    bool req_start;
    uint8_t req_preset; /* 0=none, 1 or 2 */
    bool params_changed;
    bool rate_changed;
    uint8_t new_rate_hz;
} telem_actions_t;

size_t telem_handle_command(const char *cmd_line,
                            telem_state_t *state,
                            telem_actions_t *actions,
                            char *reply, size_t reply_cap);

typedef struct {
    bool    start_robot;
    bool    stop_robot;
    bool    consume_sw2_press;
    bool    switch_preset;
    uint8_t load_preset;        /* 0 = none, 1 or 2 */
    bool    remote_start_blocked;
} telem_decision_t;

void telem_arbitrate_tick(bool is_running,
                          bool sw2_stop,
                          bool sw2_start,
                          bool sw2_hold,
                          bool sw2_is_pressed,
                          const telem_actions_t *telem_act,
                          telem_decision_t *out);

#endif /* TELEMETRY_PROTO_H */
