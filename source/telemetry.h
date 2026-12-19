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
bool telemetry_emit_maze_tick(uint32_t t_ms,
                              const char *mode_str,
                              const char *maze_state_str,
                              uint8_t raw_mask,
                              uint8_t norm_mask,
                              uint8_t active_bits,
                              uint16_t flicker_cnt,
                              bool line_seen,
                              float line_pos,
                              float last_valid_pos,
                              float turn_cmd,
                              float speed_left,
                              float speed_right);
void telemetry_emit_state_change(uint32_t t_ms,
                                 const char *from_state,
                                 const char *to_state,
                                 uint8_t raw_mask,
                                 uint8_t norm_mask,
                                 uint8_t active_bits,
                                 float last_valid_pos,
                                 bool saw_left,
                                 bool saw_right);
void telemetry_emit_junction_event(uint16_t idx,
                                   uint32_t t_ms,
                                   const char *node_str,
                                   char decision_ch,
                                   uint16_t cross_ms,
                                   uint8_t raw_mask,
                                   uint8_t norm_mask,
                                   const char *opt_path,
                                   const char *raw_path);
void telemetry_emit_run_end(uint32_t t_ms,
                            const char *stop_reason,
                            const char *mode_str,
                            bool solved,
                            uint16_t event_total,
                            const char *opt_path,
                            const char *raw_path);
uint8_t telemetry_get_rate_hz(void);
uint32_t telemetry_get_tx_drops(void);

#endif /* TELEMETRY_H */
