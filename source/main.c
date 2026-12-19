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
#include "maze_storage.h"
#include "logger.h"
#include "telemetry.h"
#include "utils.h"
#include <stdint.h>
#include <stdbool.h>

/* Keep 0 for battery runs; use LPUART2 ESP-NOW wireless telemetry or LPUART4 USB-VCOM in IDLE. */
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
   PARAMETERS & STATUS LED
   ========================================================== */

static void led_apply_mode_state(const maze_solver_t *m)
{
    /* Active-low Red LED (PIO0_10, ONLY safe LED):
     *   OFF = Explore mode (no saved path in Flash -> Run 1)
     *   ON  = Best-Path mode (solved path saved in Flash -> Run 2) */
    if ((m != NULL) && m->has_solved_path) {
        LED_RED_ON();
    } else {
        LED_RED_OFF();
    }
}

void params_load_preset(uint8_t preset_id)
{
    /* Mode/preset switching removed from SW2; keep Preset 1 tuning as default.
     * Remote ESP-NOW PRESET 1/2 still works if explicitly sent during bench tuning. */
    if (preset_id == 2U) {
        g_params.active_preset = 2U;
        g_params.drive_scale   = PRESET2_DRIVE_SCALE;
        g_params.base_speed    = PRESET2_BASE_SPEED;
        g_params.kp            = PRESET2_KP;
        g_params.kd            = PRESET2_KD;
        g_params.d_alpha       = PRESET2_D_ALPHA;
        g_params.motor_enable  = PRESET2_MOTOR_ENABLE;
    } else {
        g_params.active_preset = 1U;
        g_params.drive_scale   = PRESET1_DRIVE_SCALE;
        g_params.base_speed    = PRESET1_BASE_SPEED;
        g_params.kp            = PRESET1_KP;
        g_params.kd            = PRESET1_KD;
        g_params.d_alpha       = PRESET1_D_ALPHA;
        g_params.motor_enable  = PRESET1_MOTOR_ENABLE;
    }
}

void params_switch_preset(void)
{
    /* Mode switch intentionally disabled: always stay on Preset 1 */
    params_load_preset(1U);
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

static uint8_t popcount8_u8(uint8_t v)
{
    uint8_t c = 0U;
    while (v != 0U) {
        c += (uint8_t)(v & 1U);
        v >>= 1U;
    }
    return c;
}

static const char *maze_mode_tag(const maze_solver_t *m, bool running)
{
    if (m->run_mode == (uint8_t)MAZE_MODE_RUN2_SPEED) {
        return running ? "R2" : (m->has_solved_path ? "R2*" : "R2");
    }
    return "R1";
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
    telemetry_init();
    maze_init(&g_maze, g_params.base_speed, g_params.kp, g_params.kd, g_params.d_alpha);

    /* Initialize persistent Bank-1 Flash storage and restore best path if flag == true */
    bool flash_ok     = maze_storage_init();
    bool flash_loaded = flash_ok ? maze_storage_load(&g_maze) : false;
    led_apply_mode_state(&g_maze);

    /* Brief warm-up while motors remain actively braked */
    delay_ms_blocking(100);

    /* Announce boot mode over ESP-NOW (R2* = loaded from Flash, R1 = blank Explore) */
    telemetry_emit_run_end(0U,
                           flash_loaded ? "BOOT_FLASH_OK" : (flash_ok ? "BOOT_EXPLORE" : "BOOT_FLASH_ERR"),
                           maze_mode_tag(&g_maze, false),
                           g_maze.has_solved_path,
                           0U,
                           g_maze.path,
                           g_maze.raw_path);

#if DEBUG_LF
    PRINTF("Maze ready (IDLE). Short-click SW2 to run, hold 2.5s to erase Flash & reset to Explore.\r\n");
#endif

    uint32_t run_ticks          = 0U;
    uint32_t uptime_ms          = 0U;
    uint8_t  log_div            = 0U;
    uint8_t  btn_div            = 0U;
    uint16_t finish_blink_ticks = 0U;
    uint16_t erase_blink_ticks  = 0U;
    uint16_t start_delay_ticks  = 0U;

    /* Live line-sensor & maze diagnostics trackers for ESP-NOW */
    uint8_t  prev_raw_mask      = read_sensors();
    uint16_t sensor_flicker_cnt = 0U;
    uint8_t  prev_maze_state    = (uint8_t)MAZE_STATE_FOLLOW;
    uint16_t prev_event_total   = 0U;

    /* 500 Hz deterministic control loop (2 ms tick) */
    SysTick_Config(SystemCoreClock / CONTROL_LOOP_HZ);

    while (1)
    {
        if (g_tickFlag)
        {
            g_tickFlag = false;
            uptime_ms += (1000U / CONTROL_LOOP_HZ);

            /* Poll SW2 at 50 Hz (every 10th tick):
             *   - While RUNNING: press -> instant emergency brake (keeps saved Flash path)
             *   - In IDLE:       short click -> Start (Explore if flag==false, Best Path if flag==true)
             *                    hold 2.5 s  -> Erase Flash & reset flag=false (Explore) */
            bool sw2_stop       = false;
            bool sw2_start      = false;
            bool sw2_clear_hold = false;

            if (++btn_div >= BUTTON_POLL_DIVIDER) {
                btn_div = 0U;
                button_event_t btn_evt = button_update();

                if (g_params.state == STATE_RUNNING) {
                    if (btn_evt == BUTTON_EVT_PRESS) {
                        sw2_stop = true;
                    }
                } else {
                    if (btn_evt == BUTTON_EVT_SHORT_CLICK) {
                        sw2_start = true;
                    } else if (btn_evt == BUTTON_EVT_HOLD) {
                        sw2_clear_hold = true;
                    }
                }
            }

            /* Process non-blocking ESP-NOW RX commands (LPUART2 IRQ ring buffer) */
            telem_actions_t telem_act;
            telemetry_process_rx(&telem_act);

            /* Arbitrate physical SW2 and remote ESP-NOW commands (no SW2 preset mode switching) */
            telem_decision_t dec;
            telem_arbitrate_tick(g_params.state == STATE_RUNNING,
                                 sw2_stop,
                                 sw2_start,
                                 false,
                                 button_is_pressed() != 0,
                                 &telem_act,
                                 &dec);

            if (dec.stop_robot) {
                g_params.state    = STATE_IDLE;
                start_delay_ticks = 0U;
                HbridgeBrake(&g_hbridge);
                log_end_run(LOG_STOP_SW2);
                led_apply_mode_state(&g_maze);
                telemetry_emit_run_end(run_ticks * (1000U / CONTROL_LOOP_HZ),
                                       sw2_stop ? "SW2" : "REMOTE_STOP",
                                       maze_mode_tag(&g_maze, false),
                                       g_maze.has_solved_path,
                                       g_maze.event_total,
                                       g_maze.path,
                                       g_maze.raw_path);
            }
            if (dec.consume_sw2_press) {
                button_consume_press();
            }

            if (g_params.state != STATE_RUNNING) {
                if (sw2_clear_hold) {
                    /* 2.5 s SW2 hold in IDLE: erase persistent Flash and reset flag -> Explore (Run 1) */
                    HbridgeBrake(&g_hbridge);
                    finish_blink_ticks = 0U;
                    maze_clear_solved_path(&g_maze);
                    bool erased = maze_storage_erase();
                    erase_blink_ticks = 250U; /* 500 ms = 5 rapid blinks confirming Flash erase */
                    telemetry_emit_run_end(uptime_ms,
                                           erased ? "FLASH_ERASED" : "FLASH_ERASE_ERR",
                                           "R1",
                                           false,
                                           0U,
                                           "",
                                           "");
                } else if (dec.load_preset != 0U) {
                    params_load_preset(dec.load_preset);
                }
            }

            if (dec.remote_start_blocked) {
                (void)telemetry_send_line("OK st=IDLE\n", 11U);
            }

            if (dec.start_robot) {
                finish_blink_ticks = 0U;
                erase_blink_ticks  = 0U;
                led_apply_mode_state(&g_maze);
                run_ticks          = 0U;
                log_div            = 0U;
                sensor_flicker_cnt = 0U;

                if (g_maze.has_solved_path) {
                    /* Persistent flag == true -> Run 2: Best-Path Speed Replay */
                    maze_start_run2(&g_maze, g_params.active_preset, g_params.d_alpha);
                    log_start_run((uint8_t)MAZE_MODE_RUN2_SPEED,
                                  g_params.active_preset,
                                  g_maze.run2_entry_speed,
                                  g_maze.pid.kp,
                                  g_maze.pid.kd);
                } else {
                    /* Persistent flag == false -> Run 1: Explore & Map */
                    maze_start_run1(&g_maze, g_params.base_speed, g_params.kp, g_params.kd, g_params.d_alpha);
                    log_start_run((uint8_t)MAZE_MODE_RUN1_EXPLORE,
                                  g_params.active_preset,
                                  g_params.base_speed,
                                  g_params.kp,
                                  g_params.kd);
                }
                prev_maze_state   = (uint8_t)g_maze.state;
                prev_event_total  = g_maze.event_total;
                start_delay_ticks = START_DELAY_TICKS;
                g_params.state    = STATE_RUNNING;
            }

            /* Sample raw & normalized line sensors every tick (tracks comparator flicker in IDLE & RUN) */
            uint8_t raw_mask  = read_sensors();
            uint8_t norm_mask = normalize_sensors(raw_mask);
            uint8_t bit_cnt   = popcount8_u8(norm_mask);

            if (raw_mask != prev_raw_mask) {
                if (sensor_flicker_cnt < 65535U) {
                    sensor_flicker_cnt++;
                }
                prev_raw_mask = raw_mask;
            }

            if (g_params.state != STATE_RUNNING) {
                HbridgeBrake(&g_hbridge);

                /* Non-blocking LED_RED status (PIO0_10, ONLY safe LED):
                 *   1) 5 rapid blinks (500 ms): persistent Flash just erased -> Explore (OFF)
                 *   2) 3 blinks (600 ms):       maze finished & saved to Flash -> Best Path (ON)
                 *   3) Steady IDLE:             SOLID ON  = Best Path in Flash (Run 2 ready)
                 *                               SOLID OFF = Empty / Explore (Run 1 ready) */
                if (erase_blink_ticks > 0U) {
                    erase_blink_ticks--;
                    if (erase_blink_ticks == 0U) {
                        led_apply_mode_state(&g_maze);
                    } else if (((erase_blink_ticks / 25U) & 1U) != 0U) {
                        LED_RED_ON();
                    } else {
                        LED_RED_OFF();
                    }
                } else if (finish_blink_ticks > 0U) {
                    finish_blink_ticks--;
                    if (finish_blink_ticks == 0U) {
                        led_apply_mode_state(&g_maze);
                    } else if (((finish_blink_ticks / 50U) & 1U) != 0U) {
                        LED_RED_ON();
                    } else {
                        LED_RED_OFF();
                    }
                } else {
                    led_apply_mode_state(&g_maze);
                }

                float live_pos  = 0.0f;
                bool  live_seen = maze_compute_line_position(norm_mask, &live_pos);

                /* Stream live bench sensor telemetry over ESP-NOW even in IDLE */
                if (telemetry_emit_maze_tick(uptime_ms,
                                             maze_mode_tag(&g_maze, false),
                                             "IDLE",
                                             raw_mask,
                                             norm_mask,
                                             bit_cnt,
                                             sensor_flicker_cnt,
                                             live_seen,
                                             live_pos,
                                             g_maze.last_valid_pos,
                                             0.0f,
                                             0.0f,
                                             0.0f)) {
                    sensor_flicker_cnt = 0U;
                }

                /* Strictly IDLE-only LPUART4 USB-VCOM listener (CSV / --maze dump) */
                log_poll_uart(raw_mask, norm_mask, live_seen, live_pos, &g_maze);
                continue;
            }

            /* ---- STATE_RUNNING (500 Hz, zero blocking I/O) ---- */
            if (start_delay_ticks > 0U) {
                start_delay_ticks--;
                HbridgeBrake(&g_hbridge);

                /* Crisp fast LED_RED blink during 400 ms hand-clear launch countdown */
                if (((start_delay_ticks / 25U) & 1U) != 0U) {
                    LED_RED_ON();
                } else {
                    LED_RED_OFF();
                }

                float arm_pos  = 0.0f;
                bool  arm_seen = maze_compute_line_position(norm_mask, &arm_pos);
                if (telemetry_emit_maze_tick(uptime_ms,
                                             maze_mode_tag(&g_maze, true),
                                             "ARM",
                                             raw_mask,
                                             norm_mask,
                                             bit_cnt,
                                             sensor_flicker_cnt,
                                             arm_seen,
                                             arm_pos,
                                             g_maze.last_valid_pos,
                                             0.0f,
                                             0.0f,
                                             0.0f)) {
                    sensor_flicker_cnt = 0U;
                }

                if (start_delay_ticks == 0U) {
                    led_apply_mode_state(&g_maze);
                    sensor_flicker_cnt = 0U;
                    run_ticks          = 0U;
                    log_div            = 0U;
                }
                continue;
            }

            uint32_t t_ms     = run_ticks * (1000U / CONTROL_LOOP_HZ);
            bool     was_run1 = (g_maze.run_mode == (uint8_t)MAZE_MODE_RUN1_EXPLORE);

            maze_step_out_t step = maze_step(&g_maze, t_ms, raw_mask, norm_mask);

            /* Instant ESP-NOW line on any FSM state change (never misses 4 ms transitions) */
            if (step.state != prev_maze_state) {
                telemetry_emit_state_change(t_ms,
                                            maze_state_str(prev_maze_state),
                                            maze_state_str(step.state),
                                            raw_mask,
                                            norm_mask,
                                            bit_cnt,
                                            g_maze.last_valid_pos,
                                            g_maze.saw_left,
                                            g_maze.saw_right);
                prev_maze_state = step.state;
            }

            /* Instant ESP-NOW line whenever a junction, dead-end, or finish event is recorded */
            if (g_maze.event_total != prev_event_total) {
                prev_event_total = g_maze.event_total;
                if (g_maze.event_count > 0U) {
                    const maze_junc_event_t *ev = &g_maze.events[g_maze.event_count - 1U];
                    telemetry_emit_junction_event((uint16_t)(g_maze.event_count - 1U),
                                                  ev->t_ms,
                                                  maze_node_str(ev->node_type),
                                                  maze_decision_char(ev->decision),
                                                  ev->cross_ms,
                                                  ev->raw_mask,
                                                  ev->norm_mask,
                                                  g_maze.path,
                                                  g_maze.raw_path);
                }
            }

            if (step.done_finish) {
                HbridgeBrake(&g_hbridge);
                g_params.state = STATE_IDLE;
                log_record(t_ms, raw_mask, norm_mask, step.line_seen, step.line_pos,
                           0.0f, 0.0f, 0.0f, false, step.state);
                log_end_run(LOG_STOP_FINISH);

                /* Persist best path to internal Bank-1 Flash ONLY right after Run 1 completes
                 * (motors are already actively braked and state is IDLE). */
                const char *stop_tag = "FINISH_R2";
                if (was_run1) {
                    bool saved = maze_storage_save(&g_maze);
                    stop_tag   = saved ? "FINISH_SAVED" : "FINISH_SAVE_ERR";
                }

                telemetry_emit_run_end(t_ms,
                                       stop_tag,
                                       maze_mode_tag(&g_maze, false),
                                       g_maze.has_solved_path,
                                       g_maze.event_total,
                                       g_maze.path,
                                       g_maze.raw_path);
                finish_blink_ticks = 300U; /* 600 ms = 3 quick blinks @ 500 Hz */
                continue;
            }

            if (step.done_lost) {
                HbridgeBrake(&g_hbridge);
                log_record(t_ms, raw_mask, norm_mask, step.line_seen, step.line_pos,
                           0.0f, 0.0f, 0.0f, true, step.state);
                log_end_run(LOG_STOP_LOST_LINE);
                telemetry_emit_run_end(t_ms,
                                       "LOST",
                                       maze_mode_tag(&g_maze, false),
                                       g_maze.has_solved_path,
                                       g_maze.event_total,
                                       g_maze.path,
                                       g_maze.raw_path);
                g_params.state = STATE_IDLE;
                led_apply_mode_state(&g_maze);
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

            /* Periodic non-blocking ESP-NOW live line-sensor + maze telemetry (25 Hz default) */
            if (telemetry_emit_maze_tick(t_ms,
                                         maze_mode_tag(&g_maze, true),
                                         maze_state_str(step.state),
                                         raw_mask,
                                         norm_mask,
                                         bit_cnt,
                                         sensor_flicker_cnt,
                                         step.line_seen,
                                         step.line_pos,
                                         g_maze.last_valid_pos,
                                         step.turn_cmd,
                                         cmd_l,
                                         cmd_r)) {
                sensor_flicker_cnt = 0U;
            }

            /* Record full 250 Hz telemetry into SRAM ring buffer (zero UART calls) */
            if (++log_div >= LOG_DECIMATE_TICKS) {
                log_div = 0U;
                log_record(t_ms, raw_mask, norm_mask, step.line_seen, step.line_pos,
                           step.turn_cmd, cmd_l, cmd_r, false, step.state);
            }

            run_ticks++;
        }
    }
}
