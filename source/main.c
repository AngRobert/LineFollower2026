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
#include "utils.h"
#include "telemetry.h"
#include <stdint.h>
#include <stdbool.h>

/* Set to 1 ONLY while tethered over USB to inspect RAW/NORM/POS in STATE_IDLE.
 * Keep 0 for battery runs (no blocking PRINTF ever executes in STATE_RUNNING). */
#ifndef DEBUG_LF
#define DEBUG_LF 0
#endif

/* ==========================================================
   GLOBAL STATE & SYSTICK
   ========================================================== */

volatile bool g_tickFlag = false;
robot_params_t g_params;

void SysTick_Handler(void);
void SysTick_Handler(void)
{
    g_tickFlag = true;
}

/* ==========================================================
   PARAMETER PRESETS
   ========================================================== */

void params_load_preset(uint8_t preset_id)
{
    if (preset_id == 2U) {
        g_params.active_preset = 2U;
        g_params.drive_scale   = PRESET2_DRIVE_SCALE;
        g_params.base_speed    = PRESET2_BASE_SPEED;
        g_params.kp            = PRESET2_KP;
        g_params.kd            = PRESET2_KD;
        g_params.d_alpha       = PRESET2_D_ALPHA;
        g_params.motor_enable  = PRESET2_MOTOR_ENABLE;
        /* Active-low Red LED: ON = Preset 2 (60% fallback), OFF = Preset 1 (100%) */
        LED_RED_ON();
    } else {
        g_params.active_preset = 1U;
        g_params.drive_scale   = PRESET1_DRIVE_SCALE;
        g_params.base_speed    = PRESET1_BASE_SPEED;
        g_params.kp            = PRESET1_KP;
        g_params.kd            = PRESET1_KD;
        g_params.d_alpha       = PRESET1_D_ALPHA;
        g_params.motor_enable  = PRESET1_MOTOR_ENABLE;
        LED_RED_OFF();
    }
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

static inline void delay_us_blocking(uint32_t us)
{
    SDK_DelayAtLeastUs(us, SystemCoreClock);
}

static inline void delay_ms_blocking(uint32_t ms)
{
    SDK_DelayAtLeastUs(ms * 1000U, SystemCoreClock);
}

/* ==========================================================
   SENZORI — citirile S10..S17 & pozitie linie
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
        if (mask & (1U << i)) {
            rev |= (uint8_t)(1U << (7U - i));
        }
    }
    mask = rev;
#endif

    return mask;
}

/* Weighted average across all 8 sensors, centered at 0.0f between sensors 4 (bit 3) and 5 (bit 4).
 * Negative position = line is to the left; positive position = line is to the right.
 * Returns false when no sensor sees the line (mask == 0x00). */
static bool compute_line_position(uint8_t norm_mask, float *out_pos)
{
    static const float k_weights[8] = {
        -3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f
    };

    float weighted_sum = 0.0f;
    uint8_t active_count = 0U;

    for (uint8_t i = 0U; i < 8U; i++) {
        if (norm_mask & (1U << i)) {
            weighted_sum += k_weights[i];
            active_count++;
        }
    }

    if (active_count == 0U) {
        return false;
    }

    *out_pos = weighted_sum / (float)active_count;
    return true;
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

static void robot_start(pid_struct *line_pid, float *last_valid_pos, uint16_t *lost_line_ticks)
{
    pid_init(line_pid,
             g_params.kp,
             0.0f,
             g_params.kd,
             g_params.base_speed - LINE_MIN_INNER_SPEED,
             g_params.d_alpha);
    *last_valid_pos  = 0.0f;
    *lost_line_ticks = 0U;
    g_params.state   = STATE_RUNNING;
}

static void robot_stop(pid_struct *line_pid, float *last_valid_pos, uint16_t *lost_line_ticks)
{
    g_params.state = STATE_IDLE;
    HbridgeBrake(&g_hbridge);
    reset_pid_state(line_pid);
    *last_valid_pos  = 0.0f;
    *lost_line_ticks = 0U;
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
    telemetry_init();

    /* Brief warm-up while motors remain actively braked */
    delay_ms_blocking(100);

#if DEBUG_LF
    PRINTF("Line Follower ready (IDLE). Short-click SW2 to run, hold 1s to toggle Preset 1/2.\r\n");
#endif

    /* PD PID state (Ki = 0; Kd defaults to 0.0f until tuned remotely or in Config.h) */
    pid_struct line_pid;
    pid_init(&line_pid,
             g_params.kp,
             0.0f,
             g_params.kd,
             g_params.base_speed - LINE_MIN_INNER_SPEED,
             g_params.d_alpha);

    float    last_valid_pos  = 0.0f;
    uint16_t lost_line_ticks = 0U;
    uint8_t  btn_div         = 0U;
    uint32_t uptime_ms       = 0U;
#if DEBUG_LF
    uint8_t  idle_print_div  = 0U;
#endif

    /* 500 Hz deterministic control loop (2 ms tick) */
    SysTick_Config(SystemCoreClock / CONTROL_LOOP_HZ);

    while (1)
    {
        if (g_tickFlag)
        {
            g_tickFlag = false;
            uptime_ms += (1000U / CONTROL_LOOP_HZ);

            /* Poll SW2 at 50 Hz (every 10th tick) so debounce (60 ms) & hold (1.0 s) stay exact */
            bool sw2_stop  = false;
            bool sw2_start = false;
            bool sw2_hold  = false;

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
                        sw2_hold = true;
                    }
                }
            }

            telem_actions_t telem_act;
            telemetry_process_rx(&telem_act);

            /* Apply state transitions with strict stop and physical SW2 priority */
            telem_decision_t dec;
            telem_arbitrate_tick(g_params.state == STATE_RUNNING,
                                 sw2_stop,
                                 sw2_start,
                                 sw2_hold,
                                 button_is_pressed() != 0,
                                 &telem_act,
                                 &dec);

            if (dec.stop_robot) {
                robot_stop(&line_pid, &last_valid_pos, &lost_line_ticks);
            }
            if (dec.consume_sw2_press) {
                button_consume_press();
            }
            if (dec.switch_preset) {
                params_switch_preset();
            } else if (dec.load_preset != 0U) {
                params_load_preset(dec.load_preset);
            }
            if (dec.remote_start_blocked) {
                (void)telemetry_send_line("OK st=IDLE\n", 11U);
            }
            if (dec.start_robot) {
                robot_start(&line_pid, &last_valid_pos, &lost_line_ticks);
            }

            if (g_params.state != STATE_RUNNING) {
                HbridgeBrake(&g_hbridge);
                reset_pid_state(&line_pid);
                last_valid_pos  = 0.0f;
                lost_line_ticks = 0U;

                uint8_t raw  = read_sensors();
                uint8_t norm = normalize_sensors(raw);
                float   pos  = 0.0f;
                bool    seen = compute_line_position(norm, &pos);

                telemetry_emit_tick(uptime_ms, norm, seen, pos, 0.0f, 0.0f, 0.0f);

#if DEBUG_LF
                /* Strictly IDLE-only 5 Hz sensor check for verifying polarity & bit order */
                if (++idle_print_div >= 100U) {
                    idle_print_div = 0U;
                    PRINTF("P%u RAW=", (unsigned)g_params.active_preset);
                    binprintf(raw);
                    PRINTF(" NORM=");
                    binprintf(norm);
                    if (seen) {
                        print_double(" POS=", pos);
                    } else {
                        PRINTF(" POS=LOST\r\n");
                    }
                }
#endif
                continue;
            }

            /* ---- STATE_RUNNING (500 Hz, zero blocking I/O) ---- */
            uint8_t norm_mask = normalize_sensors(read_sensors());
            float line_pos = 0.0f;
            bool line_seen = compute_line_position(norm_mask, &line_pos);

            if (line_seen) {
                lost_line_ticks = 0U;
                last_valid_pos  = line_pos;
            } else {
                /* All-white: steer toward last-seen side for ~150 ms, then brake failsafe */
                lost_line_ticks++;
                if (lost_line_ticks >= LOST_LINE_FAILSAFE_TICKS) {
                    robot_stop(&line_pid, &last_valid_pos, &lost_line_ticks);
                    telemetry_emit_tick(uptime_ms, norm_mask, false, 0.0f, 0.0f, 0.0f, 0.0f);
                    continue;
                }

                if (last_valid_pos > 0.0f) {
                    line_pos = 3.5f;
                } else if (last_valid_pos < 0.0f) {
                    line_pos = -3.5f;
                } else {
                    line_pos = 0.0f;
                }
            }

            /* Passing measurement = -line_pos makes error = +line_pos:
             *   turn_cmd > 0 (line right) -> slow right wheel (turn right)
             *   turn_cmd < 0 (line left)  -> slow left wheel  (turn left) */
            float turn_cmd = pid_update(&line_pid, 0.0f, -line_pos, CONTROL_DT_S);

            float speed_left  = g_params.base_speed;
            float speed_right = g_params.base_speed;

            if (turn_cmd > 0.0f) {
                speed_right = g_params.base_speed - turn_cmd;
                if (speed_right < LINE_MIN_INNER_SPEED) {
                    speed_right = LINE_MIN_INNER_SPEED;
                }
            } else if (turn_cmd < 0.0f) {
                speed_left = g_params.base_speed + turn_cmd;
                if (speed_left < LINE_MIN_INNER_SPEED) {
                    speed_left = LINE_MIN_INNER_SPEED;
                }
            }

            if (!g_params.motor_enable) {
                HbridgeBrake(&g_hbridge);
                telemetry_emit_tick(uptime_ms, norm_mask, line_seen, line_pos, turn_cmd, 0.0f, 0.0f);
            } else {
                HbridgeSpeed(&g_hbridge, speed_left, speed_right);
                telemetry_emit_tick(uptime_ms, norm_mask, line_seen, line_pos, turn_cmd, speed_left, speed_right);
            }
        }
    }
}
