#include "logger.h"
#include "board.h"
#include "fsl_clock.h"
#include "fsl_lpflexcomm.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_reset.h"
#include <stdio.h>
#include <string.h>

#define LOG_MAGIC 0x4C464C47UL /* "LFLG" */

flight_log_t g_flight_log;

static void uart_puts(const char *s)
{
    size_t len = strlen(s);
    if (len > 0U) {
        (void)LPUART_WriteBlocking(LPUART4, (const uint8_t *)s, len);
    }
}

static void format_bin8(uint8_t v, char out[9])
{
    for (uint8_t i = 0U; i < 8U; i++) {
        out[i] = (v & (1U << (7U - i))) ? '1' : '0';
    }
    out[8] = '\0';
}

static const char *stop_reason_str(uint8_t reason)
{
    switch ((log_stop_reason_t)reason) {
        case LOG_STOP_SW2:       return "SW2";
        case LOG_STOP_LOST_LINE: return "LOST_LINE";
        case LOG_STOP_FINISH:    return "FINISH";
        default:                 return "NONE";
    }
}

void log_init(void)
{
    /* Configure MCU-Link USB VCOM pins (PIO1_8 = FC4_P0 RX, PIO1_9 = FC4_P1 TX, Alt2).
     * These pins are dedicated on-board to MCU-Link VCOM and free on the shield. */
    CLOCK_EnableClock(kCLOCK_Port1);

    const port_pin_config_t uart_pin_cfg = {
        .pullSelect          = kPORT_PullDisable,
        .pullValueSelect     = kPORT_LowPullResistor,
        .slewRate            = kPORT_FastSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable     = kPORT_OpenDrainDisable,
        .driveStrength       = kPORT_LowDriveStrength,
        .mux                 = kPORT_MuxAlt2,
        .inputBuffer         = kPORT_InputBufferEnable,
        .invertInput         = kPORT_InputNormal,
        .lockRegister        = kPORT_UnlockRegister
    };
    PORT_SetPinConfig(PORT1, 8U, &uart_pin_cfg);
    PORT_SetPinConfig(PORT1, 9U, &uart_pin_cfg);

    /* Attach 12 MHz FRO to FLEXCOMM4 and initialize LPUART4 @ 115200 8N1 */
    CLOCK_SetClkDiv(kCLOCK_DivFlexcom4Clk, 1U);
    CLOCK_AttachClk(BOARD_DEBUG_UART_CLK_ATTACH);
    RESET_ClearPeripheralReset(BOARD_DEBUG_UART_RST);
    (void)LP_FLEXCOMM_Init(BOARD_DEBUG_UART_INSTANCE, LP_FLEXCOMM_PERIPH_LPUART);

    lpuart_config_t uart_cfg;
    LPUART_GetDefaultConfig(&uart_cfg);
    uart_cfg.baudRate_Bps = BOARD_DEBUG_UART_BAUDRATE;
    uart_cfg.enableTx     = true;
    uart_cfg.enableRx     = true;
    (void)LPUART_Init(LPUART4, &uart_cfg, BOARD_DEBUG_UART_CLK_FREQ);

    memset(&g_flight_log, 0, sizeof(g_flight_log));
    g_flight_log.magic = LOG_MAGIC;
}

void log_start_run(uint8_t run_mode, uint8_t preset, float base_speed, float kp, float kd)
{
    g_flight_log.run_id++;
    g_flight_log.total_written = 0U;
    g_flight_log.write_idx     = 0U;
    g_flight_log.count         = 0U;
    g_flight_log.base_speed    = base_speed;
    g_flight_log.kp            = kp;
    g_flight_log.kd            = kd;
    g_flight_log.preset        = preset;
    g_flight_log.run_mode      = run_mode;
    g_flight_log.stop_reason   = (uint8_t)LOG_STOP_NONE;
    g_flight_log.wrapped       = 0U;
}

void log_record(uint32_t t_ms,
                uint8_t raw_mask,
                uint8_t norm_mask,
                bool line_seen,
                float line_pos,
                float turn_cmd,
                float speed_l,
                float speed_r,
                bool lost_failsafe,
                uint8_t maze_state)
{
    log_sample_t *s = &g_flight_log.samples[g_flight_log.write_idx];

    s->t_ms      = t_ms;
    s->raw_mask  = raw_mask;
    s->norm_mask = norm_mask;

    if (line_seen) {
        float scaled_pos = line_pos * 100.0f;
        s->pos_x100 = (int16_t)((scaled_pos >= 0.0f) ? (scaled_pos + 0.5f) : (scaled_pos - 0.5f));
    } else {
        s->pos_x100 = LOG_POS_LOST;
    }

    float scaled_turn = turn_cmd * 10.0f;
    s->turn_x10 = (int16_t)((scaled_turn >= 0.0f) ? (scaled_turn + 0.5f) : (scaled_turn - 0.5f));
    s->speed_l  = (int16_t)((speed_l >= 0.0f) ? (speed_l + 0.5f) : (speed_l - 0.5f));
    s->speed_r  = (int16_t)((speed_r >= 0.0f) ? (speed_r + 0.5f) : (speed_r - 0.5f));

    uint8_t flags = (uint8_t)((g_flight_log.preset & 0x03U) << 2);
    if (line_seen) {
        flags |= LOG_FLAG_LINE_SEEN;
    }
    if (lost_failsafe) {
        flags |= LOG_FLAG_LOST_FAILSAFE;
    }
    s->flags      = flags;
    s->maze_state = maze_state;

    g_flight_log.write_idx++;
    if (g_flight_log.write_idx >= LOG_MAX_SAMPLES) {
        g_flight_log.write_idx = 0U;
        g_flight_log.wrapped   = 1U;
    }
    if (g_flight_log.count < LOG_MAX_SAMPLES) {
        g_flight_log.count++;
    }
    g_flight_log.total_written++;
}

void log_end_run(log_stop_reason_t reason)
{
    g_flight_log.stop_reason = (uint8_t)reason;
}

static void log_dump_maze_summary_comments(const maze_solver_t *maze)
{
    if (maze == NULL) {
        return;
    }

    char buf[160];
    snprintf(buf, sizeof(buf),
             "# maze: mode=%s solved=%u rule=%s events=%u/%u raw_len=%u opt_len=%u run1_ms=%lu run2_ms=%lu\r\n",
             (maze->run_mode == (uint8_t)MAZE_MODE_RUN2_SPEED) ? "RUN2_SPEED" : "RUN1_EXPLORE",
             (unsigned)(maze->has_solved_path ? 1U : 0U),
             MAZE_RULE_RIGHT_HAND ? "RSLB" : "LSRB",
             (unsigned)maze->event_count,
             (unsigned)maze->event_total,
             (unsigned)maze->raw_len,
             (unsigned)maze->path_len,
             (unsigned long)maze->run1_time_ms,
             (unsigned long)maze->run2_time_ms);
    uart_puts(buf);

    uart_puts("# path_raw=");
    uart_puts((maze->raw_len > 0U) ? maze->raw_path : "(empty)");
    uart_puts("\r\n# path_opt=");
    uart_puts((maze->path_len > 0U) ? maze->path : "(empty)");
    uart_puts("\r\n# segments=");

    for (uint16_t i = 0U; i < maze->path_len; i++) {
        snprintf(buf, sizeof(buf), "%c[%c:%u] ",
                 maze->path[i],
                 maze_seg_bucket_char(maze->seg_ms[i]),
                 (unsigned)maze->seg_ms[i]);
        uart_puts(buf);
    }
    snprintf(buf, sizeof(buf), "FIN[%c:%u]\r\n",
             maze_seg_bucket_char(maze->finish_seg_ms),
             (unsigned)maze->finish_seg_ms);
    uart_puts(buf);
}

static void log_dump_maze_events(const maze_solver_t *maze)
{
    char buf[160];
    uart_puts("---MAZE_BEGIN---\r\n");
    log_dump_maze_summary_comments(maze);
    uart_puts("idx,t_ms,raw_bin,norm_bin,node,dec,cross_ms,raw_len,opt_len\r\n");

    if (maze != NULL) {
        for (uint16_t i = 0U; i < maze->event_count; i++) {
            const maze_junc_event_t *ev = &maze->events[i];
            char raw_str[9];
            char norm_str[9];
            format_bin8(ev->raw_mask, raw_str);
            format_bin8(ev->norm_mask, norm_str);

            snprintf(buf, sizeof(buf),
                     "%u,%lu,%s,%s,%s,%c,%u,%u,%u\r\n",
                     (unsigned)i,
                     (unsigned long)ev->t_ms,
                     raw_str,
                     norm_str,
                     maze_node_str(ev->node_type),
                     maze_decision_char(ev->decision),
                     (unsigned)ev->cross_ms,
                     (unsigned)ev->raw_len,
                     (unsigned)ev->path_len);
            uart_puts(buf);
        }
    }

    uart_puts("---MAZE_END---\r\n");
}

static void log_dump_csv(const maze_solver_t *maze)
{
    char buf[160];
    int kp_x10  = (int)(g_flight_log.kp * 10.0f + 0.5f);
    int kd_x100 = (int)(g_flight_log.kd * 100.0f + 0.5f);
    int spd_x10 = (int)(g_flight_log.base_speed * 10.0f + 0.5f);

    uart_puts("---LOG_BEGIN---\r\n");
    snprintf(buf, sizeof(buf),
             "# run=%lu mode=%s samples=%lu total=%lu wrapped=%u preset=%u base=%d.%d kp=%d.%d kd=%d.%02d stop=%s\r\n",
             (unsigned long)g_flight_log.run_id,
             (g_flight_log.run_mode == (uint8_t)MAZE_MODE_RUN2_SPEED) ? "RUN2" : "RUN1",
             (unsigned long)g_flight_log.count,
             (unsigned long)g_flight_log.total_written,
             (unsigned)g_flight_log.wrapped,
             (unsigned)g_flight_log.preset,
             spd_x10 / 10, spd_x10 % 10,
             kp_x10 / 10, kp_x10 % 10,
             kd_x100 / 100, kd_x100 % 100,
             stop_reason_str(g_flight_log.stop_reason));
    uart_puts(buf);

    snprintf(buf, sizeof(buf),
             "# cfg: sensor_inv=%u sensor_rev=%u motor_swap=%u motor_l_inv=%u motor_r_inv=%u\r\n",
             (unsigned)SENSOR_INVERT_POLARITY,
             (unsigned)SENSOR_REVERSE_ORDER,
             (unsigned)MOTOR_SWAP_LR,
             (unsigned)MOTOR_LEFT_INVERT,
             (unsigned)MOTOR_RIGHT_INVERT);
    uart_puts(buf);

    log_dump_maze_summary_comments(maze);

    uart_puts("t_ms,raw_bin,norm_bin,pos,turn_cmd,speed_l,speed_r,flags,state\r\n");

    uint32_t start_idx = g_flight_log.wrapped ? g_flight_log.write_idx : 0U;
    for (uint32_t i = 0U; i < g_flight_log.count; i++) {
        uint32_t idx = (start_idx + i) % LOG_MAX_SAMPLES;
        const log_sample_t *s = &g_flight_log.samples[idx];

        char raw_str[9];
        char norm_str[9];
        format_bin8(s->raw_mask, raw_str);
        format_bin8(s->norm_mask, norm_str);

        char pos_str[12];
        if (s->pos_x100 == LOG_POS_LOST) {
            strcpy(pos_str, "LOST");
        } else {
            int p = (int)s->pos_x100;
            const char *sign = (p < 0) ? "-" : "";
            int mag = (p < 0) ? -p : p;
            snprintf(pos_str, sizeof(pos_str), "%s%d.%02d", sign, mag / 100, mag % 100);
        }

        int t = (int)s->turn_x10;
        const char *tsign = (t < 0) ? "-" : "";
        int tmag = (t < 0) ? -t : t;

        snprintf(buf, sizeof(buf),
                 "%lu,%s,%s,%s,%s%d.%d,%d,%d,%u,%s\r\n",
                 (unsigned long)s->t_ms,
                 raw_str,
                 norm_str,
                 pos_str,
                 tsign, tmag / 10, tmag % 10,
                 (int)s->speed_l,
                 (int)s->speed_r,
                 (unsigned)s->flags,
                 maze_state_str(s->maze_state));
        uart_puts(buf);
    }

    uart_puts("---LOG_END---\r\n");
}

static void log_print_live(uint8_t live_raw, uint8_t live_norm, bool live_seen, float live_pos)
{
    char buf[128];
    char raw_str[9];
    char norm_str[9];
    format_bin8(live_raw, raw_str);
    format_bin8(live_norm, norm_str);

    if (live_seen) {
        const char *sign = (live_pos < 0.0f) ? "-" : "";
        float mag = (live_pos < 0.0f) ? -live_pos : live_pos;
        int whole = (int)mag;
        int frac = (int)((mag - (float)whole) * 100.0f + 0.5f);
        if (frac >= 100) {
            whole++;
            frac -= 100;
        }
        snprintf(buf, sizeof(buf),
                 "LIVE P%u RAW=%s NORM=%s POS=%s%d.%02d\r\n",
                 (unsigned)g_params.active_preset, raw_str, norm_str, sign, whole, frac);
    } else {
        snprintf(buf, sizeof(buf),
                 "LIVE P%u RAW=%s NORM=%s POS=LOST\r\n",
                 (unsigned)g_params.active_preset, raw_str, norm_str);
    }
    uart_puts(buf);
}

static void log_print_status(const maze_solver_t *maze)
{
    char buf[224];
    int kp_x10  = (int)(g_params.kp * 10.0f + 0.5f);
    int kd_x100 = (int)(g_params.kd * 100.0f + 0.5f);
    int spd_x10 = (int)(g_params.base_speed * 10.0f + 0.5f);
    unsigned ev_cnt   = (maze != NULL) ? (unsigned)maze->event_count : 0U;
    unsigned opt_len  = (maze != NULL) ? (unsigned)maze->path_len : 0U;
    const char *armed = (maze != NULL && maze->has_solved_path) ? "RUN2_ARMED" : "RUN1_EXPLORE";
    unsigned long r1  = (maze != NULL) ? (unsigned long)maze->run1_time_ms : 0UL;
    unsigned long r2  = (maze != NULL) ? (unsigned long)maze->run2_time_ms : 0UL;

    snprintf(buf, sizeof(buf),
             "STATUS %s run=%lu samples=%lu/%lu preset=%u base=%d.%d kp=%d.%d kd=%d.%02d stop=%s junc=%u opt=%u r1=%lums r2=%lums [d=dump j=maze s=sensors c=clr x=reset_path]\r\n",
             armed,
             (unsigned long)g_flight_log.run_id,
             (unsigned long)g_flight_log.count,
             (unsigned long)LOG_MAX_SAMPLES,
             (unsigned)g_params.active_preset,
             spd_x10 / 10, spd_x10 % 10,
             kp_x10 / 10, kp_x10 % 10,
             kd_x100 / 100, kd_x100 % 100,
             stop_reason_str(g_flight_log.stop_reason),
             ev_cnt,
             opt_len,
             r1,
             r2);
    uart_puts(buf);
}

void log_poll_uart(uint8_t live_raw,
                   uint8_t live_norm,
                   bool live_seen,
                   float live_pos,
                   maze_solver_t *maze)
{
    uint32_t flags = LPUART_GetStatusFlags(LPUART4);

    /* Clear any framing/overrun errors caused by plugging/unplugging USB */
    uint32_t err_mask = (uint32_t)(kLPUART_RxOverrunFlag |
                                   kLPUART_NoiseErrorFlag |
                                   kLPUART_FramingErrorFlag |
                                   kLPUART_ParityErrorFlag);
    if (flags & err_mask) {
        (void)LPUART_ClearStatusFlags(LPUART4, flags & err_mask);
    }

    if (flags & (uint32_t)kLPUART_RxDataRegFullFlag) {
        uint8_t ch = LPUART_ReadByte(LPUART4);
        if (ch == 'd' || ch == 'D') {
            log_dump_csv(maze);
        } else if (ch == 'j' || ch == 'J') {
            log_dump_maze_events(maze);
        } else if (ch == 's' || ch == 'S') {
            log_print_live(live_raw, live_norm, live_seen, live_pos);
        } else if (ch == 'c' || ch == 'C') {
            g_flight_log.count         = 0U;
            g_flight_log.write_idx     = 0U;
            g_flight_log.total_written = 0U;
            g_flight_log.wrapped       = 0U;
            g_flight_log.stop_reason   = (uint8_t)LOG_STOP_NONE;
            uart_puts("OK log cleared (path preserved)\r\n");
        } else if (ch == 'x' || ch == 'X') {
            if (maze != NULL) {
                maze_clear_solved_path(maze);
            }
            uart_puts("OK path cleared -> RUN1_EXPLORE\r\n");
        } else if (ch == '?' || ch == 'h' || ch == 'H') {
            log_print_status(maze);
        }
    }
}
