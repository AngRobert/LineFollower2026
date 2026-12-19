#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "Config.h"
#include "maze.h"

/* Compact 16-byte telemetry sample stored in SRAM during STATE_RUNNING */
typedef struct {
    uint32_t t_ms;       /* Elapsed time since run start (ms) */
    uint8_t  raw_mask;   /* Raw S10..S17 GPIO bits */
    uint8_t  norm_mask;  /* Normalized sensor bits (1=black, bit0=left..bit7=right) */
    int16_t  pos_x100;   /* Line position * 100 (-350..+350), or LOG_POS_LOST */
    int16_t  turn_x10;   /* PID turn command * 10 */
    int16_t  speed_l;    /* Commanded left wheel speed (-100..+100) */
    int16_t  speed_r;    /* Commanded right wheel speed (-100..+100) */
    uint8_t  flags;      /* bit 0: line_seen, bit 1: lost_failsafe, bits 2..3: preset */
    uint8_t  maze_state; /* maze_state_t active on this tick */
} log_sample_t;

#define LOG_POS_LOST            ((int16_t)32767)

#define LOG_FLAG_LINE_SEEN      (1U << 0)
#define LOG_FLAG_LOST_FAILSAFE  (1U << 1)

typedef enum {
    LOG_STOP_NONE = 0,
    LOG_STOP_SW2,
    LOG_STOP_LOST_LINE,
    LOG_STOP_FINISH
} log_stop_reason_t;

typedef struct {
    uint32_t          magic;
    uint32_t          run_id;
    uint32_t          total_written; /* Total samples recorded in current/last run */
    uint32_t          write_idx;     /* Next ring-buffer write index */
    uint32_t          count;         /* Valid samples currently stored (<= LOG_MAX_SAMPLES) */
    float             base_speed;
    float             kp;
    float             kd;
    uint8_t           preset;
    uint8_t           stop_reason;
    uint8_t           wrapped;
    uint8_t           run_mode;      /* MAZE_MODE_RUN1_EXPLORE or MAZE_MODE_RUN2_SPEED */
    log_sample_t      samples[LOG_MAX_SAMPLES];
} flight_log_t;

/* Global SRAM flight recorder (also inspectable directly in MCUXpresso Memory Browser) */
extern flight_log_t g_flight_log;

/* Initializes MCU-Link VCOM UART (LPUART4 on PIO1_8/PIO1_9 @ 115200 8N1) and log state. */
void log_init(void);

/* Resets ring buffer and records run metadata at the start of STATE_RUNNING. */
void log_start_run(uint8_t run_mode, uint8_t preset, float base_speed, float kp, float kd);

/* Records one sample into SRAM (zero UART / zero blocking I/O; safe at 500 Hz). */
void log_record(uint32_t t_ms,
                uint8_t raw_mask,
                uint8_t norm_mask,
                bool line_seen,
                float line_pos,
                float turn_cmd,
                float speed_l,
                float speed_r,
                bool lost_failsafe,
                uint8_t maze_state);

/* Marks how the run ended (SW2 stop, lost-line failsafe, or finish pad). */
void log_end_run(log_stop_reason_t reason);

/* Polls LPUART4 for PC commands strictly in STATE_IDLE:
 *   'd' / 'D' : Dump recorded run as CSV over USB VCOM (with maze path & segment metadata)
 *   'j' / 'J' : Dump SRAM junction event table + raw/simplified path + segment buckets
 *   's' / 'S' : Print one live sensor snapshot (raw, norm, pos)
 *   '?'       : Print status & current configuration
 *   'c' / 'C' : Clear recorded telemetry buffer (keeps solved maze path)
 *   'x' / 'X' : Clear solved maze path and return to Run 1 Explore mode
 */
void log_poll_uart(uint8_t live_raw,
                   uint8_t live_norm,
                   bool live_seen,
                   float live_pos,
                   maze_solver_t *maze);

#endif /* LOGGER_H */
