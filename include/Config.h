#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* ---- Control Loop & Button Timing ---- */
#define CONTROL_LOOP_HZ              500U      /* 500 Hz (2 ms) deterministic tick */
#define CONTROL_DT_S                 (1.0f / (float)CONTROL_LOOP_HZ)
#define BUTTON_POLL_DIVIDER          10U       /* 500 Hz / 10 = 50 Hz button_update() */
#define BUTTON_HOLD_TICKS            50U       /* 50 ticks @ 50 Hz = 1000 ms */

/* ---- Hardware Bring-Up Polarity & Wiring Macros (flip 0 <-> 1 if inverted) ---- */
#define SENSOR_INVERT_POLARITY       0U        /* 0: black tape = 1; 1: black tape = 0 */
#define SENSOR_REVERSE_ORDER         0U        /* 0: S10=left..S17=right; 1: S17=left..S10=right */
#define MOTOR_SWAP_LR                0U        /* 1: swap Left/Right motor channels */
#define MOTOR_LEFT_INVERT            0U        /* 1: invert Left motor direction (prefer swapping wire leads) */
#define MOTOR_RIGHT_INVERT           0U        /* 1: invert Right motor direction (prefer swapping wire leads) */

/* ---- Line Follower Safety & Control Constants ---- */
#define LINE_MIN_INNER_SPEED         0.0f      /* Lower clamp on inner wheel during slow-inner-wheel mixing (0 = active brake) */
#define LINE_PID_D_ALPHA             0.20f     /* Reserved D-term LPF alpha for next milestone (Kd = 0 now) */
#define LOST_LINE_FAILSAFE_TICKS     75U       /* 75 ticks @ 500 Hz = 150 ms recovery before HbridgeBrake() failsafe */

/* ---- Parameter Presets (PD tuning: Ki = 0, Kd defaults to 0) ---- */
/* Preset 1 (LED_RED OFF): 100% straight speed, slow-inner-wheel control */
#define PRESET1_DRIVE_SCALE          1.0f
#define PRESET1_MOTOR_ENABLE         1U
#define PRESET1_BASE_SPEED           100.0f
#define PRESET1_KP                   25.0f
#define PRESET1_KD                   0.0f
#define PRESET1_D_ALPHA              LINE_PID_D_ALPHA

/* Preset 2 (LED_RED ON): 60% fallback tuning speed via 1 s SW2 hold */
#define PRESET2_DRIVE_SCALE          1.0f
#define PRESET2_MOTOR_ENABLE         1U
#define PRESET2_BASE_SPEED           60.0f
#define PRESET2_KP                   18.0f
#define PRESET2_KD                   0.0f
#define PRESET2_D_ALPHA              LINE_PID_D_ALPHA

/* ---- Telemetry UART (LP_FLEXCOMM2 / LPUART2 on J9[5] TX / J9[9] RX) ---- */
#define TELEM_LPUART_BASE            LPUART2
#define TELEM_LPUART_INSTANCE        2U
#define TELEM_LPUART_IRQN            LP_FLEXCOMM2_IRQn
#define TELEM_LPUART_IRQ_PRIORITY    3U
#define TELEM_LPUART_CLK_HZ          12000000U
#define TELEM_UART_BAUD              230400U
#define TELEM_DEFAULT_RATE_HZ        25U
#define TELEM_MAX_RATE_HZ            50U

/* ---- Robot States ---- */
#define STATE_IDLE                   0U
#define STATE_RUNNING                1U

/* ---- Runtime Parameter Struct ---- */
typedef struct {
    float   drive_scale;     /* Output plant gain scale (default 1.0f) */
    float   base_speed;      /* Straight-line cruise speed (0..100%) */
    float   kp;              /* Proportional gain */
    float   kd;              /* Derivative gain */
    float   d_alpha;         /* Derivative LPF alpha (0.01..1.00) */
    uint8_t motor_enable;    /* 1 = motors enabled, 0 = disabled */
    uint8_t state;           /* STATE_IDLE or STATE_RUNNING */
    uint8_t active_preset;   /* 1 = Preset 1, 2 = Preset 2 */
} robot_params_t;

extern robot_params_t g_params;

void params_init(void);
void params_load_preset(uint8_t preset_id);
void params_switch_preset(void);

#endif /* CONFIG_H */
