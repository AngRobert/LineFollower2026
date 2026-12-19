#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "telemetry_proto.h"

void telemetry_init(void);
bool telemetry_send_line(const char *line, size_t len);
void telemetry_process_rx(telem_actions_t *actions);
void telemetry_emit_tick(uint32_t t_ms,
                         uint8_t norm_mask,
                         bool line_seen,
                         float line_pos,
                         float turn_cmd,
                         float speed_left,
                         float speed_right);
uint8_t telemetry_get_rate_hz(void);
uint32_t telemetry_get_tx_drops(void);

#endif /* TELEMETRY_H */
