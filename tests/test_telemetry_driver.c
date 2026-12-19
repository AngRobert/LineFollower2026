#include "Config.h"
#include "fsl_lpflexcomm.h"
#include "fsl_lpuart.h"
#include "telemetry.h"
#include "telemetry_proto.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* -------------------------------------------------------------------------
 * Global robot parameters required by Config.h
 * ------------------------------------------------------------------------- */

robot_params_t g_params;

/* -------------------------------------------------------------------------
 * Mock NXP LPUART2 / LP_FLEXCOMM2 state & stub implementations
 * ------------------------------------------------------------------------- */

LPUART_Type g_mock_lpuart2;

typedef struct {
    bool init_called;
    LPUART_Type *init_base;
    lpuart_config_t init_cfg;
    uint32_t init_src_clk_hz;

    bool irq_registered;
    uint32_t irq_instance;
    lpflexcomm_irq_handler_t irq_handler;
    void *irq_handle;
    LP_FLEXCOMM_PERIPH_T irq_periph;

    bool nvic_prio_set;
    IRQn_Type nvic_prio_irqn;
    uint32_t nvic_priority;
    bool nvic_irq_enabled;
    IRQn_Type nvic_enabled_irqn;

    uint32_t enabled_irqs;
    uint32_t status_flags;
    uint32_t cleared_flags_history;

    uint8_t rx_fifo[256];
    size_t rx_head;
    size_t rx_tail;

    uint8_t tx_out[2048];
    size_t tx_len;
} mock_lpuart_state_t;

static mock_lpuart_state_t s_mock;

static void mock_reset(void)
{
    memset(&s_mock, 0, sizeof(s_mock));
    s_mock.status_flags = (uint32_t)kLPUART_TxDataRegEmptyFlag;
}

static void mock_clear_tx(void)
{
    s_mock.tx_len = 0U;
    s_mock.tx_out[0] = '\0';
}

static void mock_inject_rx_bytes(const char *s)
{
    /* Hardware LPUART blocks RX into FIFO while Overrun (OR) is set */
    assert((s_mock.status_flags & (uint32_t)kLPUART_RxOverrunFlag) == 0U);
    for (size_t i = 0U; s[i] != '\0'; i++) {
        assert(s_mock.rx_head < sizeof(s_mock.rx_fifo));
        s_mock.rx_fifo[s_mock.rx_head++] = (uint8_t)s[i];
    }
    if (s_mock.rx_tail < s_mock.rx_head) {
        s_mock.status_flags |= (uint32_t)kLPUART_RxDataRegFullFlag;
    }
}

static void mock_inject_framed_cmd(const char *cmd)
{
    uint8_t crc = telem_crc8((const uint8_t *)cmd, strlen(cmd));
    char frame[128];
    int n = snprintf(frame, sizeof(frame), "$%s*%02X\n", cmd, (unsigned int)crc);
    assert((n > 0) && ((size_t)n < sizeof(frame)));
    mock_inject_rx_bytes(frame);
}

static void mock_fire_isr(void)
{
    assert(s_mock.irq_handler != NULL);
    s_mock.irq_handler(s_mock.irq_instance, s_mock.irq_handle);
}

static void mock_drain_tx_isr(void)
{
    size_t guard = 0U;
    while ((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) != 0U) {
        s_mock.status_flags |= (uint32_t)kLPUART_TxDataRegEmptyFlag;
        mock_fire_isr();
        guard++;
        assert(guard < 4096U);
    }
    if (s_mock.tx_len < sizeof(s_mock.tx_out)) {
        s_mock.tx_out[s_mock.tx_len] = '\0';
    }
}

void NVIC_SetPriority(IRQn_Type IRQn, uint32_t priority)
{
    s_mock.nvic_prio_set = true;
    s_mock.nvic_prio_irqn = IRQn;
    s_mock.nvic_priority = priority;
}

status_t EnableIRQ(IRQn_Type interrupt)
{
    s_mock.nvic_irq_enabled = true;
    s_mock.nvic_enabled_irqn = interrupt;
    return kStatus_Success;
}

void LP_FLEXCOMM_SetIRQHandler(uint32_t instance,
                               lpflexcomm_irq_handler_t handler,
                               void *lpflexcommHandle,
                               LP_FLEXCOMM_PERIPH_T periph)
{
    s_mock.irq_registered = true;
    s_mock.irq_instance = instance;
    s_mock.irq_handler = handler;
    s_mock.irq_handle = lpflexcommHandle;
    s_mock.irq_periph = periph;
}

void LPUART_GetDefaultConfig(lpuart_config_t *config)
{
    assert(config != NULL);
    memset(config, 0, sizeof(*config));
    config->baudRate_Bps = 115200U;
    config->parityMode = kLPUART_ParityDisabled;
    config->dataBitsCount = kLPUART_EightDataBits;
    config->isMsb = false;
    config->stopBitCount = kLPUART_OneStopBit;
    config->txFifoWatermark = 0U;
    config->rxFifoWatermark = 0U;
    config->enableTx = false;
    config->enableRx = false;
}

status_t LPUART_Init(LPUART_Type *base, const lpuart_config_t *config, uint32_t srcClock_Hz)
{
    assert(base != NULL);
    assert(config != NULL);
    s_mock.init_called = true;
    s_mock.init_base = base;
    s_mock.init_cfg = *config;
    s_mock.init_src_clk_hz = srcClock_Hz;
    s_mock.enabled_irqs = 0U;
    s_mock.status_flags = (uint32_t)kLPUART_TxDataRegEmptyFlag;
    return kStatus_Success;
}

void LPUART_EnableInterrupts(LPUART_Type *base, uint32_t mask)
{
    assert(base == LPUART2);
    s_mock.enabled_irqs |= mask;
}

void LPUART_DisableInterrupts(LPUART_Type *base, uint32_t mask)
{
    assert(base == LPUART2);
    s_mock.enabled_irqs &= ~mask;
}

uint32_t LPUART_GetEnabledInterrupts(LPUART_Type *base)
{
    assert(base == LPUART2);
    return s_mock.enabled_irqs;
}

uint32_t LPUART_GetStatusFlags(LPUART_Type *base)
{
    assert(base == LPUART2);
    return s_mock.status_flags;
}

status_t LPUART_ClearStatusFlags(LPUART_Type *base, uint32_t mask)
{
    assert(base == LPUART2);
    const uint32_t clearable = (uint32_t)kLPUART_RxOverrunFlag |
                               (uint32_t)kLPUART_FramingErrorFlag |
                               (uint32_t)kLPUART_NoiseErrorFlag |
                               (uint32_t)kLPUART_ParityErrorFlag |
                               (uint32_t)kLPUART_IdleLineFlag;
    s_mock.cleared_flags_history |= (mask & clearable);
    s_mock.status_flags &= ~(mask & clearable);
    return kStatus_Success;
}

uint8_t LPUART_ReadByte(LPUART_Type *base)
{
    assert(base == LPUART2);
    assert(s_mock.rx_tail < s_mock.rx_head);
    uint8_t b = s_mock.rx_fifo[s_mock.rx_tail++];
    if (s_mock.rx_tail == s_mock.rx_head) {
        s_mock.rx_head = 0U;
        s_mock.rx_tail = 0U;
        s_mock.status_flags &= ~(uint32_t)kLPUART_RxDataRegFullFlag;
    }
    return b;
}

void LPUART_WriteByte(LPUART_Type *base, uint8_t data)
{
    assert(base == LPUART2);
    assert(s_mock.tx_len < (sizeof(s_mock.tx_out) - 1U));
    s_mock.tx_out[s_mock.tx_len++] = data;
    s_mock.tx_out[s_mock.tx_len] = '\0';
}

static void reset_params_idle(void)
{
    g_params.drive_scale = PRESET1_DRIVE_SCALE;
    g_params.base_speed = PRESET1_BASE_SPEED;
    g_params.kp = PRESET1_KP;
    g_params.kd = PRESET1_KD;
    g_params.d_alpha = PRESET1_D_ALPHA;
    g_params.motor_enable = PRESET1_MOTOR_ENABLE;
    g_params.state = STATE_IDLE;
    g_params.active_preset = 1U;
}

static bool float_near(float a, float b, float eps)
{
    return fabsf(a - b) <= eps;
}

/* -------------------------------------------------------------------------
 * Tests
 * ------------------------------------------------------------------------- */

static void test_init_configures_lpuart2_230400_and_irq(void)
{
    mock_reset();
    reset_params_idle();

    telemetry_init();

    assert(s_mock.init_called);
    assert(s_mock.init_base == LPUART2);
    assert(s_mock.init_cfg.baudRate_Bps == 230400U);
    assert(s_mock.init_src_clk_hz == 12000000U);
    assert(s_mock.init_cfg.enableTx == true);
    assert(s_mock.init_cfg.enableRx == true);
    assert(s_mock.init_cfg.parityMode == kLPUART_ParityDisabled);
    assert(s_mock.init_cfg.dataBitsCount == kLPUART_EightDataBits);
    assert(s_mock.init_cfg.stopBitCount == kLPUART_OneStopBit);

    assert(s_mock.irq_registered);
    assert(s_mock.irq_instance == 2U);
    assert(s_mock.irq_handler != NULL);
    assert(s_mock.irq_periph == LP_FLEXCOMM_PERIPH_LPUART);

    assert(s_mock.nvic_prio_set);
    assert(s_mock.nvic_prio_irqn == TELEM_LPUART_IRQN);
    assert(s_mock.nvic_priority == TELEM_LPUART_IRQ_PRIORITY);
    assert(s_mock.nvic_irq_enabled);
    assert(s_mock.nvic_enabled_irqn == TELEM_LPUART_IRQN);

    const uint32_t expected_rx_irqs = (uint32_t)kLPUART_RxDataRegFullInterruptEnable |
                                      (uint32_t)kLPUART_RxOverrunInterruptEnable |
                                      (uint32_t)kLPUART_FramingErrorInterruptEnable |
                                      (uint32_t)kLPUART_NoiseErrorInterruptEnable |
                                      (uint32_t)kLPUART_ParityErrorInterruptEnable;
    assert((s_mock.enabled_irqs & expected_rx_irqs) == expected_rx_irqs);
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) == 0U);

    assert(telemetry_get_rate_hz() == TELEM_DEFAULT_RATE_HZ);
    assert(telemetry_get_tx_drops() == 0U);
}

static void test_tx_isr_drains_and_disables_tie_and_drops_atomically_when_full(void)
{
    mock_reset();
    reset_params_idle();
    telemetry_init();

    /* Basic single-line TX */
    assert(telemetry_send_line("PONG\n", 5U));
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) != 0U);

    mock_drain_tx_isr();
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) == 0U);
    assert(s_mock.tx_len == 5U);
    assert(strcmp((const char *)s_mock.tx_out, "PONG\n") == 0);

    /* Zero-length send is a no-op and does not enable TIE or increment drops */
    assert(telemetry_send_line("X", 0U));
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) == 0U);
    assert(telemetry_get_tx_drops() == 0U);

    /* Fill 512-byte ring buffer (511 usable) with 25 complete 20-byte lines (500 bytes),
     * leaving 11 bytes free -> 26th 20-byte line must fail atomically and preserve TIE. */
    mock_clear_tx();
    const char line20[21] = "0123456789012345678\n";
    for (size_t i = 0U; i < 25U; i++) {
        assert(telemetry_send_line(line20, 20U));
    }
    assert(telemetry_get_tx_drops() == 0U);
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) != 0U);

    const char dropped_line[21] = "DROPPED_LINE_123456\n";
    assert(!telemetry_send_line(dropped_line, 20U));
    assert(telemetry_get_tx_drops() == 1U);
    /* TIE must remain enabled so the already-queued 25 lines still drain! */
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) != 0U);

    mock_drain_tx_isr();
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) == 0U);
    assert(s_mock.tx_len == 500U);
    for (size_t i = 0U; i < 25U; i++) {
        assert(memcmp(&s_mock.tx_out[i * 20U], line20, 20U) == 0);
    }

    /* Line larger than entire buffer fails when empty without enabling TIE */
    char huge[600];
    memset(huge, 'A', sizeof(huge));
    assert(!telemetry_send_line(huge, sizeof(huge)));
    assert(telemetry_get_tx_drops() == 2U);
    assert((s_mock.enabled_irqs & (uint32_t)kLPUART_TxDataRegEmptyInterruptEnable) == 0U);
}

static void test_rx_isr_clears_overrun_errors_and_processes_stop_over_start(void)
{
    mock_reset();
    reset_params_idle();
    telemetry_init();

    /* Inject OR | FE | NF | PF and fire ISR -> all error flags cleared */
    const uint32_t err_flags = (uint32_t)kLPUART_RxOverrunFlag |
                               (uint32_t)kLPUART_FramingErrorFlag |
                               (uint32_t)kLPUART_NoiseErrorFlag |
                               (uint32_t)kLPUART_ParityErrorFlag;
    s_mock.status_flags |= err_flags;
    mock_fire_isr();
    assert((s_mock.status_flags & err_flags) == 0U);
    assert((s_mock.cleared_flags_history & err_flags) == err_flags);

    /* Subsequent RX bytes arrive after OR is cleared: "$start*3F\n$stop*A5\n" */
    mock_inject_rx_bytes("$start*3F\n$stop*A5\n");
    mock_fire_isr();

    telem_actions_t actions;
    telemetry_process_rx(&actions);
    assert(actions.req_stop == true);
    assert(actions.req_start == false);

    mock_drain_tx_isr();
    assert(strcmp((const char *)s_mock.tx_out, "OK st=RUN\nOK st=IDLE\n") == 0);

    /* Reverse order "$stop*A5\n$start*3F\n" also enforces stop over start */
    mock_clear_tx();
    mock_inject_rx_bytes("$stop*A5\n$start*3F\n");
    mock_fire_isr();

    telemetry_process_rx(&actions);
    assert(actions.req_stop == true);
    assert(actions.req_start == false);

    mock_drain_tx_isr();
    assert(strcmp((const char *)s_mock.tx_out, "OK st=IDLE\nOK st=RUN\n") == 0);

    /* IDLE mutations apply to g_params and are visible to subsequent $get */
    mock_clear_tx();
    mock_inject_framed_cmd("kp 28.5");
    mock_inject_framed_cmd("kd 0.8");
    mock_inject_framed_cmd("alpha 0.25");
    mock_inject_framed_cmd("spd 80");
    mock_inject_framed_cmd("scale 0.9");
    mock_inject_framed_cmd("preset 2");
    mock_inject_framed_cmd("get");
    mock_fire_isr();

    telemetry_process_rx(&actions);
    assert(actions.params_changed == true);
    assert(actions.req_preset == 2U);
    assert(float_near(g_params.kp, 28.5f, 1e-4f));
    assert(float_near(g_params.kd, 0.8f, 1e-4f));
    assert(float_near(g_params.d_alpha, 0.25f, 1e-4f));
    assert(float_near(g_params.base_speed, 80.0f, 1e-4f));
    assert(float_near(g_params.drive_scale, 0.9f, 1e-4f));

    mock_drain_tx_isr();
    assert(strstr((const char *)s_mock.tx_out,
                  "CFG st=IDLE p=1 spd=80.00 kp=28.50 kd=0.80 a=0.25 sc=0.90 rate=25 drop=0\n") != NULL);

    /* RUNNING interlock rejects kp while allowing stop and ping */
    mock_clear_tx();
    g_params.state = STATE_RUNNING;
    mock_inject_framed_cmd("kp 10");
    mock_inject_framed_cmd("ping");
    mock_inject_framed_cmd("stop");
    mock_fire_isr();

    telemetry_process_rx(&actions);
    assert(actions.params_changed == false);
    assert(actions.req_stop == true);
    assert(actions.req_start == false);
    assert(float_near(g_params.kp, 28.5f, 1e-4f));

    mock_drain_tx_isr();
    assert(strcmp((const char *)s_mock.tx_out, "ERR RUNNING\nPONG\nOK st=IDLE\n") == 0);
}

static size_t count_char(const char *s, char c)
{
    size_t n = 0U;
    for (size_t i = 0U; s[i] != '\0'; i++) {
        if (s[i] == c) {
            n++;
        }
    }
    return n;
}

static void test_bad_crc_emits_err_crc_and_emit_tick_respects_rate_divider(void)
{
    mock_reset();
    reset_params_idle();
    telemetry_init();

    /* Bad CRC -> "ERR CRC\n" */
    mock_inject_rx_bytes("$stop*00\n");
    mock_fire_isr();

    telem_actions_t actions;
    telemetry_process_rx(&actions);
    assert(actions.req_stop == false);
    mock_drain_tx_isr();
    assert(strcmp((const char *)s_mock.tx_out, "ERR CRC\n") == 0);

    /* Default 25 Hz (500 / 25 = 20 ticks): 40 ticks emit exactly 2 "T,..." lines */
    mock_clear_tx();
    for (uint32_t i = 1U; i <= 19U; i++) {
        telemetry_emit_tick(i * 2U, 0x18U, true, 0.0f, 0.0f, 100.0f, 100.0f);
    }
    mock_drain_tx_isr();
    assert(s_mock.tx_len == 0U);

    telemetry_emit_tick(40U, 0x18U, true, 0.0f, 0.0f, 100.0f, 100.0f);
    for (uint32_t i = 21U; i <= 40U; i++) {
        telemetry_emit_tick(i * 2U, 0x18U, true, 0.0f, 0.0f, 100.0f, 100.0f);
    }
    mock_drain_tx_isr();
    assert(count_char((const char *)s_mock.tx_out, '\n') == 2U);
    assert(strstr((const char *)s_mock.tx_out,
                  "T,ms=40,st=IDLE,p=1,s=00011000,pos=0.00,cmd=0.00,L=100.0,R=100.0\n") != NULL);
    assert(strstr((const char *)s_mock.tx_out,
                  "T,ms=80,st=IDLE,p=1,s=00011000,pos=0.00,cmd=0.00,L=100.0,R=100.0\n") != NULL);

    /* After "$rate 0*...\n", 50 calls emit 0 lines */
    mock_clear_tx();
    mock_inject_framed_cmd("rate 0");
    mock_fire_isr();
    telemetry_process_rx(&actions);
    assert(actions.rate_changed == true);
    assert(actions.new_rate_hz == 0U);
    assert(telemetry_get_rate_hz() == 0U);
    mock_drain_tx_isr();
    assert(strcmp((const char *)s_mock.tx_out, "OK rate=0\n") == 0);

    mock_clear_tx();
    for (uint32_t i = 0U; i < 50U; i++) {
        telemetry_emit_tick(100U + (i * 2U), 0x18U, true, 0.0f, 0.0f, 100.0f, 100.0f);
    }
    mock_drain_tx_isr();
    assert(s_mock.tx_len == 0U);

    /* At 1 Hz (500 / 1 = 500 ticks), divider must not overflow uint8_t */
    mock_clear_tx();
    mock_inject_framed_cmd("rate 1");
    mock_fire_isr();
    telemetry_process_rx(&actions);
    assert(telemetry_get_rate_hz() == 1U);
    mock_drain_tx_isr();
    assert(strcmp((const char *)s_mock.tx_out, "OK rate=1\n") == 0);

    mock_clear_tx();
    for (uint32_t i = 1U; i <= 499U; i++) {
        telemetry_emit_tick(i * 2U, 0x00U, false, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    mock_drain_tx_isr();
    assert(s_mock.tx_len == 0U);

    telemetry_emit_tick(1000U, 0x00U, false, 0.0f, 0.0f, 0.0f, 0.0f);
    mock_drain_tx_isr();
    assert(strcmp((const char *)s_mock.tx_out,
                  "T,ms=1000,st=IDLE,p=1,s=00000000,pos=LOST,cmd=0.00,L=0.0,R=0.0\n") == 0);
}

int main(void)
{
    test_init_configures_lpuart2_230400_and_irq();
    test_tx_isr_drains_and_disables_tie_and_drops_atomically_when_full();
    test_rx_isr_clears_overrun_errors_and_processes_stop_over_start();
    test_bad_crc_emits_err_crc_and_emit_tick_respects_rate_divider();
    puts("test_telemetry_driver: ALL PASSED");
    return 0;
}
