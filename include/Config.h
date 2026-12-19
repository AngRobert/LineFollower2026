#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* ---- Control Loop & Button Timing ---- */
#define CONTROL_LOOP_HZ              500U      /* 500 Hz (2 ms) deterministic tick */
#define CONTROL_DT_S                 (1.0f / (float)CONTROL_LOOP_HZ)
#define BUTTON_POLL_DIVIDER          10U       /* 500 Hz / 10 = 50 Hz button_update() */
#define BUTTON_HOLD_TICKS            50U       /* 50 ticks @ 50 Hz = 1000 ms (toggle Preset 1/2) */
#define BUTTON_LONG_HOLD_TICKS       150U      /* 150 ticks @ 50 Hz = 3000 ms (clear solved path -> Run 1) */

/* ---- Hardware Bring-Up Polarity & Wiring Macros (flip 0 <-> 1 if inverted) ---- */
#define SENSOR_INVERT_POLARITY       0U        /* 0: black tape = 1; 1: black tape = 0 */
#define SENSOR_REVERSE_ORDER         1U        /* 1: S17 = physical Left .. S10 = physical Right */
#define MOTOR_SWAP_LR                1U        /* 1: speed_left -> U2/J11 (phys Left), speed_right -> U3/J12 (phys Right) */
#define MOTOR_LEFT_INVERT            1U        /* 1: invert U2/J11 (phys Left) so it drives forward */
#define MOTOR_RIGHT_INVERT           0U        /* 0: U3/J12 (phys Right) drives forward */

/* ---- SRAM Flight Recorder (LPUART4 USB-VCOM dump in IDLE) ---- */
#define LOG_DECIMATE_TICKS           2U        /* Record every 2nd tick @ 500 Hz = 250 Hz (4 ms/sample) */
#define LOG_MAX_SAMPLES              8192U     /* 8192 * 16 B = 128 KB SRAM (~32.7 s per run) */

/* ---- Line Follower Safety & Control Constants ---- */
#define LINE_MIN_INNER_SPEED         0.0f      /* 0.0f = DRV8833 Active Short Brake lock (no sudden Fast-Decay reverse snap) */
#define LINE_PID_D_ALPHA             0.15f     /* 1st-order LPF alpha on derivative term to smooth discrete 8-bit steps */
#define LOST_LINE_FAILSAFE_TICKS     375U      /* 375 ticks @ 500 Hz = 750 ms overshoot recovery before HbridgeBrake() failsafe */

/* ---- Classic Right-Hand Rule (RSLB) Maze Solver Constants ---- */
#define MAZE_RULE_RIGHT_HAND             1U    /* 1 = Right-Hand Rule (RSLB), 0 = Left-Hand Rule (LSRB) */
#define MAZE_MAX_PATH                    128U  /* Max stored moves (raw and simplified shortest path) */
#define MAZE_MAX_EVENTS                  128U  /* Max SRAM junction event log entries per run */

#define MAZE_JUNCTION_DEBOUNCE_TICKS     2U    /* 2 ticks (4 ms) consecutive branch signature to enter JUNC_CROSS */
#define MAZE_JUNCTION_CREEP_SPEED        32.0f /* Steady slow forward speed (%) while classifying & centering on junction */
#define MAZE_JUNCTION_CLEAR_TICKS        8U    /* 8 ticks (16 ms) after both outer edges clear horizontal tape */
#define MAZE_JUNCTION_CENTER_TICKS       42U   /* Nominal centering ticks (scaled dynamically by base_speed in maze.c) */
#define MAZE_JUNCTION_FINISH_TICKS       75U   /* 75 ticks (150 ms) continuous >=7 black sensors -> FINISH pad */
#define MAZE_JUNCTION_CROSS_TIMEOUT_TICKS 150U /* 150 ticks (300 ms) failsafe cap on JUNC_CROSS */
#define MAZE_JUNCTION_COOLDOWN_TICKS     35U   /* 35 ticks (70 ms) post-90-deg-turn junction blanking */
#define MAZE_TURN_BACK_COOLDOWN_TICKS    15U   /* 15 ticks (30 ms) short blanking after 180-deg U-turn (short dead ends) */

#define MAZE_DEAD_END_CONFIRM_TICKS      8U    /* 8 ticks (16 ms) active-braking on all-white -> confirmed dead end (B) */
#define MAZE_DEAD_END_CENTER_TICKS       5U    /* 5 ticks (10 ms) interior tracking after a turn unlocks dead-end detection */
#define MAZE_DEAD_END_CENTER_THRESH      2.2f  /* |smooth_pos| <= 2.2 & no recent outer edge -> dead end; else RECOVER */
#define MAZE_OUTER_EDGE_HOLD_TICKS       20U   /* 20 ticks (40 ms) memory of outermost sensor (bit 0/7) for overshoot check */

#define MAZE_TURN_PRE_BRAKE_TICKS        30U   /* 30 ticks (60 ms) pure symmetric DRV8833 Active Short Brake before spin */
#define MAZE_TURN_POST_BRAKE_TICKS       24U   /* 24 ticks (48 ms) pure symmetric Active Short Brake after line capture */
#define MAZE_TURN_SLOWDOWN_BRAKE_TICKS   4U    /* 4 ticks (8 ms) Active Short Brake pulse when outer sensor spots branch */
#define MAZE_TURN_SPEED                  48.0f /* Controlled in-place spin speed (%) for 90-deg turns */
#define MAZE_TURN_180_SPEED              52.0f /* Controlled CCW (pure Slow Decay) spin speed (%) for 180-deg U-turns */
#define MAZE_TURN_CAPTURE_SPEED          24.0f /* Gentle capture speed (%) after slowdown brake pulse onto center 0x18 */
#define MAZE_TURN_90_MIN_TICKS           25U   /* 25 ticks (50 ms) min blind spin before capturing 90-deg branch */
#define MAZE_TURN_180_MIN_TICKS          50U   /* 50 ticks (100 ms) min blind spin before capturing 180-deg return line */
#define MAZE_TURN_TIMEOUT_TICKS          750U  /* 750 ticks (1500 ms) failsafe timeout if no line found during spin */
#define MAZE_RECOVER_SPEED               36.0f /* Controlled spin-back speed (%) during outer-sensor overshoot recovery */
#define MAZE_RECOVER_CAPTURE_SPEED       22.0f /* Slowdown capture speed (%) in RECOVER once outer sensor spots line */
#define MAZE_RECOVER_BRAKE_TICKS         14U   /* 14 ticks (28 ms) Active Short Brake on RECOVER line capture (no pinball) */

/* ---- Run 2 Maximum-Speed Replay Constants ---- */
#define RUN2_REF_SPEED                   45.0f /* Normalization speed (%) for Run 1 segment durations */
#define RUN2_SEG_MED_MS                  450U  /* >= 450 ms @ 45% (~18 cm) = Medium straight */
#define RUN2_SEG_LONG_MS                 850U  /* >= 850 ms @ 45% (~34 cm) = Long straight (full boost) */
#define RUN2_SEG_SHORT_FINISH_MS         250U  /* >= 250 ms final straight -> full throttle into FINISH pad */
#define RUN2_MED_BOOST_FRAC              0.35f /* Boost for 35% of projected time on Medium straights */
#define RUN2_LONG_BOOST_FRAC             0.55f /* Boost for 55% of projected time on Long straights */
#define RUN2_S_BOOST_FRAC                0.65f /* Boost for 65% of projected time heading into open 'S' */

#define RUN2_ACCEL_STEP_PER_TICK         1.5f  /* +1.5%/2ms -> 0..100% in ~133 ms (traction-safe ramp) */
#define RUN2_DECEL_STEP_PER_TICK         4.0f  /* -4.0%/2ms -> crisp regenerative settle before junctions */
#define RUN2_EXIT_START_SPEED            45.0f /* Initial forward speed (%) coming out of a 1-wheel pivot */

#define RUN2_NODE_DEBOUNCE_TICKS         2U    /* 2 ticks (4 ms) fast node confirmation */
#define RUN2_PRE_BRAKE_TICKS             14U   /* 14 ticks (28 ms) crisp symmetric active brake before 1-wheel pivot */
#define RUN2_POST_BRAKE_TICKS            14U   /* 14 ticks (28 ms) clean active brake on center 0x18 capture */
#define RUN2_PIVOT_SLOWDOWN_BRAKE_TICKS  3U    /* 3 ticks (6 ms) Active Short Brake pulse on outer-sensor touch */
#define RUN2_PIVOT_MIN_TICKS             38U   /* 38 ticks (76 ms) min blind arc before capturing 90-deg branch */
#define RUN2_TURN_COOLDOWN_TICKS         20U   /* 20 ticks (40 ms) post-pivot blanking */
#define RUN2_S_CLEAR_TICKS               4U    /* 4 ticks (8 ms) off outer edges to exit 'S' masking */
#define RUN2_S_MASK_MAX_TICKS            45U   /* 45 ticks (90 ms) max cap on 'S' outer-sensor masking */
#define RUN2_S_COOLDOWN_TICKS            25U   /* 25 ticks (50 ms) blanking after clearing 'S' node */
#define RUN2_FINISH_TICKS                8U    /* 8 ticks (16 ms) >=6 black sensors after last turn -> FINISH */
#define RUN2_RECOVER_SPEED               42.0f /* Controlled overshoot spin-back speed (%) in Run 2 */

/* Run 2 Preset 1 (Slow heartbeat LED_RED): Fast Clean Replay */
#define RUN2_P1_ENTRY_SPEED              65.0f /* Repeatable junction-entry speed (%) before turns */
#define RUN2_P1_MED_BOOST_SPEED          82.0f /* Burst speed (%) on Medium straights */
#define RUN2_P1_STRAIGHT_S_SPEED         90.0f /* Speed (%) blasting straight through open 'S' nodes */
#define RUN2_P1_BOOST_SPEED              100.0f /* Full throttle (%) on Long straights & finish dash */
#define RUN2_P1_PIVOT_OUTER_SPEED        82.0f /* Outer wheel (%) during 1-wheel pivot */
#define RUN2_P1_PIVOT_INNER_SPEED        0.0f  /* Inner wheel (%) = 0.0f -> DRV8833 Active Short Brake lock */
#define RUN2_P1_PIVOT_CAPTURE_SPEED      34.0f /* Slowdown outer wheel (%) once outer sensor spots branch */
#define RUN2_P1_KP                       22.0f
#define RUN2_P1_KD                       0.34f

/* Run 2 Preset 2 (Double-blink LED_RED): Full-Send Replay (hold SW2 1 s in IDLE) */
#define RUN2_P2_ENTRY_SPEED              78.0f
#define RUN2_P2_MED_BOOST_SPEED          92.0f
#define RUN2_P2_STRAIGHT_S_SPEED         100.0f
#define RUN2_P2_BOOST_SPEED              100.0f
#define RUN2_P2_PIVOT_OUTER_SPEED        90.0f
#define RUN2_P2_PIVOT_INNER_SPEED        0.0f
#define RUN2_P2_PIVOT_CAPTURE_SPEED      38.0f
#define RUN2_P2_KP                       28.0f
#define RUN2_P2_KD                       0.45f

/* ---- Parameter Presets (Filtered PD: Ki = 0, LPF on D) ---- */
/* Preset 1 (LED_RED OFF): Reliable crisp Run 1 exploration (48%) */
#define PRESET1_DRIVE_SCALE          1.0f
#define PRESET1_MOTOR_ENABLE         1U
#define PRESET1_BASE_SPEED           48.0f
#define PRESET1_KP                   16.0f
#define PRESET1_KD                   0.22f
#define PRESET1_D_ALPHA              LINE_PID_D_ALPHA

/* Preset 2 (LED_RED ON): Extra-safe slow Run 1 fallback (38%, hold SW2 1 s in IDLE) */
#define PRESET2_DRIVE_SCALE          1.0f
#define PRESET2_MOTOR_ENABLE         1U
#define PRESET2_BASE_SPEED           38.0f
#define PRESET2_KP                   13.0f
#define PRESET2_KD                   0.18f
#define PRESET2_D_ALPHA              LINE_PID_D_ALPHA

/* ---- Wireless ESP-NOW Telemetry UART (LP_FLEXCOMM2 / LPUART2 on J9[5] TX / J9[9] RX) ---- */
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
    float   kd;              /* Filtered derivative gain (Ki = 0) */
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
