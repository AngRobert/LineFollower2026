#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "hbridge.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "Config.h"
#include "control_theory.h"
#include "maze.h"
#include "logger.h"
#include "utils.h"
#include <stdint.h>
#include <stdbool.h>

/* Keep 0 for battery runs; use LPUART4 USB-VCOM ('d' / 'j' / 's') in STATE_IDLE instead. */
#ifndef DEBUG_LF
#define DEBUG_LF 0
#endif

/* ==========================================================
   GLOBAL STATE & SYSTICK
   ========================================================== */

volatile bool g_tickFlag = false;
robot_params_t g_params;
static maze_solver_t g_maze;

void SysTick_Handler(void);
void SysTick_Handler(void)
{
    g_tickFlag = true;
}

/* ==========================================================
   PARAMETER PRESETS
   ========================================================== */

static void led_apply_preset_state(void)
{
    /* Active-low Red LED: ON = Preset 2 (35% slow fallback), OFF = Preset 1 (45% explore) */
    if (g_params.active_preset == 2U) {
        LED_RED_ON();
    } else {
        LED_RED_OFF();
    }
}

void params_load_preset(uint8_t preset_id)
{
    if (preset_id == 2U) {
        g_params.active_preset = 2U;
        g_params.drive_scale   = PRESET2_DRIVE_SCALE;
        g_params.base_speed    = PRESET2_BASE_SPEED;
        g_params.kp            = PRESET2_KP;
        g_params.kd            = PRESET2_KD;
        g_params.motor_enable  = PRESET2_MOTOR_ENABLE;
    } else {
        g_params.active_preset = 1U;
        g_params.drive_scale   = PRESET1_DRIVE_SCALE;
        g_params.base_speed    = PRESET1_BASE_SPEED;
        g_params.kp            = PRESET1_KP;
        g_params.kd            = PRESET1_KD;
        g_params.motor_enable  = PRESET1_MOTOR_ENABLE;
    }
    led_apply_preset_state();
}

void params_switch_preset(void)
{
    if (g_params.active_preset == 1U) {
        params_load_preset(2U);
    } else {
        params_load_preset(1U);
    }
}

void params_init(void)
{
    g_params.state = STATE_IDLE;
    params_load_preset(1U);
}

/* ==========================================================
   UTILITARE
   ========================================================== */

#ifndef SystemCoreClock
extern uint32_t SystemCoreClock;
#endif

static inline void delay_ms_blocking(uint32_t ms)
{
    SDK_DelayAtLeastUs(ms * 1000U, SystemCoreClock);
}

/* ==========================================================
   SENZORI — citirile S10..S17 & normalizare
   ========================================================== */

static inline uint8_t raw_S10(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN); }
static inline uint8_t raw_S11(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN); }
static inline uint8_t raw_S12(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN); }
static inline uint8_t raw_S13(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN); }
static inline uint8_t raw_S14(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN); }
static inline uint8_t raw_S15(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN); }
static inline uint8_t raw_S16(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN); }
static inline uint8_t raw_S17(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN); }

uint8_t read_sensors(void);
uint8_t read_sensors(void)
{
    uint8_t sensors = 0U;
    if (raw_S10()) sensors |= (1U << 0);
    if (raw_S11()) sensors |= (1U << 1);
    if (raw_S12()) sensors |= (1U << 2);
    if (raw_S13()) sensors |= (1U << 3);
    if (raw_S14()) sensors |= (1U << 4);
    if (raw_S15()) sensors |= (1U << 5);
    if (raw_S16()) sensors |= (1U << 6);
    if (raw_S17()) sensors |= (1U << 7);

    return sensors;
}

/* Normalizes raw S10..S17 byte so bit 0 = leftmost sensor, bit 7 = rightmost sensor,
 * and logic 1 = black line detected. Flip SENSOR_* macros in Config.h if hardware differs. */
static uint8_t normalize_sensors(uint8_t raw)
{
    uint8_t mask = raw;

#if SENSOR_INVERT_POLARITY
    mask = (uint8_t)(~mask);
#endif

#if SENSOR_REVERSE_ORDER
    uint8_t rev = 0U;
    for (uint8_t i = 0U; i < 8U; i++) {
        if ((mask & (1U << i)) != 0U) {
            rev |= (uint8_t)(1U << (7U - i));
        }
    }
    mask = rev;
#endif

    return mask;
}

void binprintf(uint8_t v);
void binprintf(uint8_t v)
{
    uint8_t mask = (uint8_t)(1U << ((sizeof(uint8_t) << 3) - 1U));
    while (mask) {
        PRINTF("%d", (v & mask) ? 1 : 0);
        mask >>= 1;
    }
}

/* ==========================================================
   MAIN
   ========================================================== */

int main(void)
{
    BOARD_InitHardware();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();

    /* Kill boot lunge immediately: CTIMER0 starts at 50% duty with Dir=0 */
    HbridgeInit(&g_hbridge,
                CTIMER0_PERIPHERAL,
                CTIMER0_PWM_PERIOD_CH,
                CTIMER0_PWM_1_CHANNEL,
                CTIMER0_PWM_2_CHANNEL,
                GPIO0, 24U,
                GPIO0, 27U);
    HbridgeBrake(&g_hbridge);

    /* Configure on-board Red LED (PIO0_10, active-low, ONLY safe LED) */
    PORT_SetPinMux(PORT0, 10U, kPORT_MuxAlt0);
    LED_RED_INIT(LOGIC_LED_OFF);

    params_init();
    buttons_init();
    log_init();
    maze_init(&g_maze, g_params.base_speed, g_params.kp, g_params.kd, LINE_PID_D_ALPHA);

    /* Brief warm-up while motors remain actively braked */
    delay_ms_blocking(100);

#if DEBUG_LF
    PRINTF("Maze RHR ready (IDLE). Short-click SW2 to run, hold 1s to toggle Preset 1/2.\r\n");
#endif

    uint32_t run_ticks          = 0U;
    uint32_t idle_ticks         = 0U;
    uint8_t  log_div            = 0U;
    uint8_t  btn_div            = 0U;
    uint16_t finish_blink_ticks = 0U;

    /* 500 Hz deterministic control loop (2 ms tick) */
    SysTick_Config(SystemCoreClock / CONTROL_LOOP_HZ);

    while (1)
    {
        if (g_tickFlag)
        {
            g_tickFlag = false;

            /* Poll SW2 at 50 Hz (every 10th tick) so debounce (60 ms), hold (1 s), long-hold (3 s) stay exact */
            if (++btn_div >= BUTTON_POLL_DIVIDER) {
                btn_div = 0U;
                button_event_t btn_evt = button_update();

                if (g_params.state == STATE_RUNNING) {
                    if (btn_evt == BUTTON_EVT_PRESS) {
                        g_params.state = STATE_IDLE;
                        HbridgeBrake(&g_hbridge);
                        log_end_run(LOG_STOP_SW2);
                        led_apply_preset_state();
                        button_consume_press();
                    }
                } else {
                    if (btn_evt == BUTTON_EVT_SHORT_CLICK) {
                        finish_blink_ticks = 0U;
                        led_apply_preset_state();
                        run_ticks = 0U;
                        log_div   = 0U;

                        if (g_maze.has_solved_path) {
                            /* Automatic Run 2: Maximum-Speed Replay of optimized shortest path */
                            maze_start_run2(&g_maze, g_params.active_preset, LINE_PID_D_ALPHA);
                            log_start_run((uint8_t)MAZE_MODE_RUN2_SPEED,
                                          g_params.active_preset,
                                          g_maze.run2_entry_speed,
                                          g_maze.pid.kp,
                                          g_maze.pid.kd);
                        } else {
                            /* Run 1: Classic Right-Hand Rule exploration & online optimization */
                            maze_start_run1(&g_maze, g_params.base_speed, g_params.kp, g_params.kd, LINE_PID_D_ALPHA);
                            log_start_run((uint8_t)MAZE_MODE_RUN1_EXPLORE,
                                          g_params.active_preset,
                                          g_params.base_speed,
                                          g_params.kp,
                                          g_params.kd);
                        }
                        g_params.state = STATE_RUNNING;
                    } else if (btn_evt == BUTTON_EVT_HOLD) {
                        finish_blink_ticks = 0U;
                        params_switch_preset();
                    } else if (btn_evt == BUTTON_EVT_LONG_HOLD) {
                        /* 3 s SW2 hold in IDLE: clear solved path and return to Run 1 Explore */
                        finish_blink_ticks = 0U;
                        maze_clear_solved_path(&g_maze);
                        params_load_preset(1U);
                    }
                }
            }

            if (g_params.state != STATE_RUNNING) {
                HbridgeBrake(&g_hbridge);
                idle_ticks++;

                /* Non-blocking LED_RED status:
                 *   1) 3-blink celebration right after finishing Run 1 or Run 2
                 *   2) When Run 2 is ARMED (has_solved_path):
                 *        Preset 1 (Max Speed):  slow single heartbeat (150 ms ON / 650 ms OFF)
                 *        Preset 2 (Fast-Safe):  double-blink heartbeat (100 ON / 100 OFF / 100 ON / 500 OFF)
                 *   3) When in Run 1 Explore:   solid OFF (Preset 1) or solid ON (Preset 2) */
                if (finish_blink_ticks > 0U) {
                    finish_blink_ticks--;
                    if (finish_blink_ticks == 0U) {
                        led_apply_preset_state();
                    } else if (((finish_blink_ticks / 50U) & 1U) != 0U) {
                        LED_RED_ON();
                    } else {
                        LED_RED_OFF();
                    }
                } else if (g_maze.has_solved_path) {
                    uint32_t phase = idle_ticks % 400U; /* 800 ms cycle @ 500 Hz */
                    if (g_params.active_preset == 2U) {
                        if ((phase < 50U) || ((phase >= 100U) && (phase < 150U))) {
                            LED_RED_ON();
                        } else {
                            LED_RED_OFF();
                        }
                    } else {
                        if (phase < 75U) {
                            LED_RED_ON();
                        } else {
                            LED_RED_OFF();
                        }
                    }
                } else {
                    led_apply_preset_state();
                }

                /* Strictly IDLE-only LPUART4 VCOM listener (no blocking I/O in RUNNING) */
                uint8_t live_raw  = read_sensors();
                uint8_t live_norm = normalize_sensors(live_raw);
                float   live_pos  = 0.0f;
                bool    live_seen = maze_compute_line_position(live_norm, &live_pos);
                log_poll_uart(live_raw, live_norm, live_seen, live_pos, &g_maze);
                continue;
            }

            /* ---- STATE_RUNNING (500 Hz, zero blocking I/O) ---- */
            uint8_t  raw_mask  = read_sensors();
            uint8_t  norm_mask = normalize_sensors(raw_mask);
            uint32_t t_ms      = run_ticks * (1000U / CONTROL_LOOP_HZ);

            maze_step_out_t step = maze_step(&g_maze, t_ms, raw_mask, norm_mask);

            if (step.done_finish) {
                HbridgeBrake(&g_hbridge);
                log_record(t_ms, raw_mask, norm_mask, step.line_seen, step.line_pos,
                           0.0f, 0.0f, 0.0f, false, step.state);
                log_end_run(LOG_STOP_FINISH);
                g_params.state     = STATE_IDLE;
                finish_blink_ticks = 300U; /* 600 ms = 3 quick blinks @ 500 Hz */
                continue;
            }

            if (step.done_lost) {
                HbridgeBrake(&g_hbridge);
                log_record(t_ms, raw_mask, norm_mask, step.line_seen, step.line_pos,
                           0.0f, 0.0f, 0.0f, true, step.state);
                log_end_run(LOG_STOP_LOST_LINE);
                g_params.state = STATE_IDLE;
                led_apply_preset_state();
                continue;
            }

            float cmd_l = step.speed_l;
            float cmd_r = step.speed_r;
            if (!g_params.motor_enable || step.brake) {
                HbridgeBrake(&g_hbridge);
                cmd_l = 0.0f;
                cmd_r = 0.0f;
            } else {
                HbridgeSpeed(&g_hbridge, cmd_l, cmd_r);
            }

            /* Record telemetry into SRAM at 250 Hz (zero UART calls) */
            if (++log_div >= LOG_DECIMATE_TICKS) {
                log_div = 0U;
                log_record(t_ms, raw_mask, norm_mask, step.line_seen, step.line_pos,
                           step.turn_cmd, cmd_l, cmd_r, false, step.state);
            }

            run_ticks++;
        }
    }
}
