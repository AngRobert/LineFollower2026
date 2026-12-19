#include "telemetry.h"

#include "Config.h"
#include "fsl_lpflexcomm.h"
#include "fsl_lpuart.h"

#define TELEM_TX_RB_SIZE 512U
#define TELEM_RX_RB_SIZE 128U

static uint8_t s_tx_storage[TELEM_TX_RB_SIZE];
static uint8_t s_rx_storage[TELEM_RX_RB_SIZE];
static telem_ringbuf_t s_tx_rb;
static telem_ringbuf_t s_rx_rb;
static telem_rx_parser_t s_rx_parser;

static uint8_t s_rate_hz = TELEM_DEFAULT_RATE_HZ;
static uint16_t s_tick_div = 0U;
static uint32_t s_tx_drops = 0U;

static void telemetry_lpuart_isr(uint32_t instance, void *handle)
{
    (void)instance;
    (void)handle;

    const uint32_t rx_err_mask = (uint32_t)kLPUART_RxOverrunFlag |
                                 (uint32_t)kLPUART_FramingErrorFlag |
                                 (uint32_t)kLPUART_NoiseErrorFlag |
                                 (uint32_t)kLPUART_ParityErrorFlag;

    /* Drain all available RX bytes so the hardware FIFO never stalls. */
    while ((LPUART_GetStatusFlags(TELEM_LPUART_BASE) &
            (uint32_t)kLPUART_RxDataRegFullFlag) != 0U) {
        uint8_t byte = LPUART_ReadByte(TELEM_LPUART_BASE);
        (void)telem_rb_push(&s_rx_rb, byte);
    }

    /* Clear any active RX error flags (OR/FE/NF/PF) to prevent permanent RX lockup. */
    uint32_t active_err = LPUART_GetStatusFlags(TELEM_LPUART_BASE) & rx_err_mask;
    if (active_err != 0U) {
        (void)LPUART_ClearStatusFlags(TELEM_LPUART_BASE, active_err);
    }

    /* Feed TX data register from ring buffer when TX-empty IRQ is active. */
    if (((LPUART_GetEnabledInterrupts(TELEM_LPUART_BASE) &
          (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) != 0U) &&
        ((LPUART_GetStatusFlags(TELEM_LPUART_BASE) &
          (uint32_t)kLPUART_TxDataRegEmptyFlag) != 0U)) {
        uint8_t tx_byte = 0U;
        if (telem_rb_pop(&s_tx_rb, &tx_byte)) {
            LPUART_WriteByte(TELEM_LPUART_BASE, tx_byte);
        } else {
            LPUART_DisableInterrupts(TELEM_LPUART_BASE,
                                     (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable);
        }
    }
}

void telemetry_init(void)
{
    telem_rb_init(&s_tx_rb, s_tx_storage, (uint16_t)sizeof(s_tx_storage));
    telem_rb_init(&s_rx_rb, s_rx_storage, (uint16_t)sizeof(s_rx_storage));
    telem_rx_parser_init(&s_rx_parser);

    s_rate_hz = TELEM_DEFAULT_RATE_HZ;
    s_tick_div = 0U;
    s_tx_drops = 0U;

    lpuart_config_t cfg;
    LPUART_GetDefaultConfig(&cfg);
    cfg.baudRate_Bps = TELEM_UART_BAUD;
    cfg.enableTx = true;
    cfg.enableRx = true;

    (void)LPUART_Init(TELEM_LPUART_BASE, &cfg, TELEM_LPUART_CLK_HZ);

    LP_FLEXCOMM_SetIRQHandler(TELEM_LPUART_INSTANCE,
                              telemetry_lpuart_isr,
                              NULL,
                              LP_FLEXCOMM_PERIPH_LPUART);

    LPUART_EnableInterrupts(TELEM_LPUART_BASE,
                            (uint32_t)kLPUART_RxDataRegFullInterruptEnable |
                            (uint32_t)kLPUART_RxOverrunInterruptEnable |
                            (uint32_t)kLPUART_FramingErrorInterruptEnable |
                            (uint32_t)kLPUART_NoiseErrorInterruptEnable |
                            (uint32_t)kLPUART_ParityErrorInterruptEnable);

    NVIC_SetPriority(TELEM_LPUART_IRQN, TELEM_LPUART_IRQ_PRIORITY);
    (void)EnableIRQ(TELEM_LPUART_IRQN);
}

bool telemetry_send_line(const char *line, size_t len)
{
    if (len == 0U) {
        return true;
    }
    if (line == NULL) {
        return false;
    }

    bool was_tx_ie = (LPUART_GetEnabledInterrupts(TELEM_LPUART_BASE) &
                      (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) != 0U;

    LPUART_DisableInterrupts(TELEM_LPUART_BASE,
                             (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable);

    bool ok = telem_rb_write_all(&s_tx_rb, (const uint8_t *)line, len);
    if (ok) {
        LPUART_EnableInterrupts(TELEM_LPUART_BASE,
                                (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable);
    } else {
        s_tx_drops++;
        if (was_tx_ie) {
            LPUART_EnableInterrupts(TELEM_LPUART_BASE,
                                    (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable);
        }
    }

    return ok;
}

void telemetry_process_rx(telem_actions_t *actions)
{
    if (actions == NULL) {
        return;
    }

    actions->req_stop = false;
    actions->req_start = false;
    actions->req_preset = 0U;
    actions->params_changed = false;
    actions->rate_changed = false;
    actions->new_rate_hz = 0U;

    uint8_t byte = 0U;
    char cmd_buf[TELEM_MAX_CMD_LEN + 1U];
    char reply_buf[128];

    while (telem_rb_pop(&s_rx_rb, &byte)) {
        telem_rx_status_t status = telem_rx_parser_feed(&s_rx_parser,
                                                        byte,
                                                        cmd_buf,
                                                        sizeof(cmd_buf));
        if (status == TELEM_RX_CRC_ERR) {
            (void)telemetry_send_line("ERR CRC\n", 8U);
        } else if (status == TELEM_RX_FRAME_OK) {
            telem_state_t state;
            state.drive_scale = g_params.drive_scale;
            state.base_speed = g_params.base_speed;
            state.kp = g_params.kp;
            state.kd = g_params.kd;
            state.d_alpha = g_params.d_alpha;
            state.active_preset = g_params.active_preset;
            state.running = (g_params.state == STATE_RUNNING);
            state.rate_hz = s_rate_hz;
            state.tx_drops = s_tx_drops;

            telem_actions_t cmd_actions = { 0 };
            size_t reply_len = telem_handle_command(cmd_buf,
                                                    &state,
                                                    &cmd_actions,
                                                    reply_buf,
                                                    sizeof(reply_buf));

            if (cmd_actions.params_changed) {
                g_params.drive_scale = state.drive_scale;
                g_params.base_speed = state.base_speed;
                g_params.kp = state.kp;
                g_params.kd = state.kd;
                g_params.d_alpha = state.d_alpha;
                actions->params_changed = true;
            }
            if (cmd_actions.rate_changed) {
                s_rate_hz = cmd_actions.new_rate_hz;
                s_tick_div = 0U;
                actions->rate_changed = true;
                actions->new_rate_hz = cmd_actions.new_rate_hz;
            }
            if (cmd_actions.req_preset != 0U) {
                actions->req_preset = cmd_actions.req_preset;
            }
            if (cmd_actions.req_start) {
                actions->req_start = true;
            }
            if (cmd_actions.req_stop) {
                actions->req_stop = true;
            }

            if (reply_len > 0U) {
                (void)telemetry_send_line(reply_buf, reply_len);
            }
        }
    }

    /* Safety invariant: stop always takes precedence over start in the same tick. */
    if (actions->req_stop) {
        actions->req_start = false;
    }
}

void telemetry_emit_tick(uint32_t t_ms,
                         uint8_t norm_mask,
                         bool line_seen,
                         float line_pos,
                         float turn_cmd,
                         float speed_left,
                         float speed_right)
{
    if (s_rate_hz == 0U) {
        return;
    }

    uint16_t period_ticks = (uint16_t)(CONTROL_LOOP_HZ / (uint32_t)s_rate_hz);
    if (period_ticks == 0U) {
        period_ticks = 1U;
    }

    s_tick_div = (uint16_t)(s_tick_div + 1U);
    if (s_tick_div < period_ticks) {
        return;
    }
    s_tick_div = 0U;

    char line[128];
    size_t len = telem_format_status(line,
                                     sizeof(line),
                                     t_ms,
                                     (g_params.state == STATE_RUNNING),
                                     g_params.active_preset,
                                     norm_mask,
                                     line_seen,
                                     line_pos,
                                     turn_cmd,
                                     speed_left,
                                     speed_right);
    if (len > 0U) {
        (void)telemetry_send_line(line, len);
    }
}

uint8_t telemetry_get_rate_hz(void)
{
    return s_rate_hz;
}

uint32_t telemetry_get_tx_drops(void)
{
    return s_tx_drops;
}
