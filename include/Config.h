#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* ---- Control Loop & Button Timing ---- */
#define CONTROL_LOOP_HZ              500U      /* 500 Hz (2 ms) deterministic tick */
#define CONTROL_DT_S                 (1.0f / (float)CONTROL_LOOP_HZ)
#define START_DELAY_TICKS            200U      /* 200 ticks @ 500 Hz = 400 ms hand-clear delay after SW2 start */
#define BUTTON_POLL_DIVIDER          10U       /* 500 Hz / 10 = 50 Hz button_update() */
#define BUTTON_CLEAR_HOLD_TICKS      125U      /* 125 ticks @ 50 Hz = 2500 ms (hold SW2 to erase Flash & reset to Explore) */
#define BUTTON_HOLD_TICKS            BUTTON_CLEAR_HOLD_TICKS

/* ---- Hardware Bring-Up Polarity & Wiring Macros (flip 0 <-> 1 if inverted) ---- */
#define SENSOR_INVERT_POLARITY       0U        /* 0: black tape = 1; 1: black tape = 0 */
#define SENSOR_REVERSE_ORDER         1U        /* 1: S17 = physical Left .. S10 = physical Right */
#define MOTOR_SWAP_LR                1U        /* 1: speed_left -> U2/J11 (phys Left), speed_right -> U3/J12 (phys Right) */
#define MOTOR_LEFT_INVERT            0U        /* 0: U2/J11 (phys Left) wires swapped -> both motors drive forward in Slow Decay */
#define MOTOR_RIGHT_INVERT           0U        /* 0: U3/J12 (phys Right) drives forward */

/* ---- SRAM Flight Recorder (LPUART4 USB-VCOM dump in IDLE) ---- */
#define LOG_DECIMATE_TICKS           2U        /* Record every 2nd tick @ 500 Hz = 250 Hz (4 ms/sample) */
#define LOG_MAX_SAMPLES              8192U     /* 8192 * 16 B = 128 KB SRAM (~32.7 s per run) */

/* ---- Line Follower Safety & Control Constants ---- */
#define LINE_MIN_INNER_SPEED         -45.0f    /* Strong inner-wheel reverse snap to carve sharp turns at 65-100% speed */
#define LINE_PID_D_ALPHA             0.12f     /* 1st-order LPF alpha on derivative term to smooth discrete 8-bit steps */
#define LOST_LINE_FAILSAFE_TICKS     375U      /* 375 ticks @ 500 Hz = 750 ms overshoot recovery before HbridgeBrake() failsafe */

/* ---- Classic Right-Hand Rule (RSLB) Maze Solver Constants ---- */
#define MAZE_RULE_RIGHT_HAND             1U    /* 1 = Right-Hand Rule (RSLB), 0 = Left-Hand Rule (LSRB) */
#define MAZE_MAX_PATH                    128U  /* Max stored moves (raw and simplified shortest path) */
#define MAZE_MAX_EVENTS                  128U  /* Max SRAM junction event log entries per run */

#define MAZE_JUNCTION_DEBOUNCE_TICKS     2U    /* 2 ticks (4 ms) consecutive branch signature to enter JUNC_CROSS */
#define MAZE_JUNCTION_CREEP_SPEED        28.0f /* Steady slow forward speed (%) while classifying & centering on junction */
#define MAZE_JUNCTION_CLEAR_TICKS        10U   /* 10 ticks (20 ms) after both outer edges clear horizontal tape */
#define MAZE_JUNCTION_CENTER_TICKS       22U   /* Nominal short-seg centering ticks @ 65% (scaled by speed & cruise momentum in maze.c) */
#define MAZE_JUNCTION_FINISH_TICKS       55U   /* 55 ticks (110 ms) continuous >=7 black sensors -> FINISH pad */
#define MAZE_JUNCTION_CROSS_TIMEOUT_TICKS 150U /* 150 ticks (300 ms) failsafe cap on JUNC_CROSS (finish pad) */
#define MAZE_JUNCTION_NONFIN_CAP_TICKS    50U  /* 50 ticks (100 ms) max J_CROSS when not on solid black (prevents crooked drift) */
#define MAZE_JUNCTION_COOLDOWN_TICKS      25U  /* 25 ticks (50 ms) post-90-deg turn / S blanking (blocks 42 ms wobble, < 146 ms real stub) */
#define MAZE_TURN_B_COOLDOWN_TICKS        10U  /* 10 ticks (20 ms) post-180-deg TURN_B blanking (180-deg swing lands ~34 ms from T on short stubs!) */

#define MAZE_DEAD_END_CONFIRM_TICKS      8U    /* 8 ticks (16 ms) all-white from interior tracking -> dead end (B) */
#define MAZE_DEAD_END_CENTER_THRESH      2.2f  /* |smooth_pos| <= 2.2 & no recent outer edge -> dead end; else RECOVER */
#define MAZE_OUTER_EDGE_HOLD_TICKS       25U   /* 25 ticks (50 ms) memory of outermost sensor (bit 0/7) for overshoot check */

#define MAZE_TURN_PRE_BRAKE_TICKS        45U   /* 45 ticks (90 ms) total pre-turn stop (strong reverse arrest + active short brake) */
#define MAZE_TURN_PRE_REV_TICKS          12U   /* 12 ticks (24 ms) forward-kill reverse arrest (stops terminal-velocity 800 ms straights dead on node) */
#define MAZE_TURN_PRE_REV_SPEED          65.0f /* Reverse pulse (%) in 1 kHz Fast Decay during first phase of PRE_BRAKE */
#define MAZE_TURN_POST_BRAKE_TICKS       24U   /* 24 ticks (48 ms) total post-turn settle (counter-torque + short brake) */
#define MAZE_TURN_POST_REV_TICKS         12U   /* Up to 12 active ticks (24 ms) of counter-torque (counted only inside +-2.0) */
#define MAZE_TURN_POST_REV_SPEED         48.0f /* Counter-torque arrest strength (%) for symmetric Slow/Fast decay turns */
#define MAZE_TURN_SPEED                  52.0f /* Outer/forward wheel (%) in Slow Decay during 90-deg spin */
#define MAZE_TURN_INNER_SPEED            -68.0f /* Inner/reverse wheel (%) in 1 kHz Fast Decay: matches Slow-Decay torque -> zero forward walk! */
#define MAZE_TURN_180_SPEED              54.0f /* Initial fast outer wheel (%) for first ~120 deg of 180-deg U-turn */
#define MAZE_TURN_180_INNER_SPEED        -70.0f /* Initial fast inner wheel (%) in Fast Decay for zero-walk 180-deg spin */
#define MAZE_TURN_180_DECEL_TICKS        160U  /* 160 ticks (320 ms) before stepping 180-deg spin down for clean capture */
#define MAZE_TURN_180_APPROACH_SPEED     36.0f /* Controlled approach outer wheel (%) for final ~60 deg of 180-deg U-turn */
#define MAZE_TURN_180_APPROACH_INNER     -48.0f /* Controlled approach inner wheel (%) in Fast Decay */
#define MAZE_TURN_CAPTURE_SPEED          22.0f /* Slow capture outer wheel (%) once outer sensor spots incoming branch */
#define MAZE_TURN_CAPTURE_INNER          -30.0f /* Slow capture inner wheel (%) compensating Fast-Decay torque loss */
#define MAZE_TURN_90_MIN_TICKS           75U   /* 75 ticks (150 ms, ~45 deg) blind window in TURN_R/L (real 90 deg = 220-350 ms) */
#define MAZE_TURN_180_MIN_TICKS          200U  /* 200 ticks (400 ms, ~120 deg) blind window in TURN_B (ignores 90-deg bars; real 180 = 580-760 ms) */
#define MAZE_TURN_TIMEOUT_TICKS          750U  /* 750 ticks (1500 ms) failsafe timeout if no line found during spin */
#define MAZE_RECOVER_SPEED               40.0f /* Controlled spin-back outer wheel (%) during outer-sensor overshoot recovery */
#define MAZE_RECOVER_INNER_SPEED         -54.0f /* Controlled spin-back inner wheel (%) in Fast Decay -> zero forward walk */

/* ---- Run 2 Maximum-Speed Replay Constants ---- */
#define RUN2_REF_SPEED                   45.0f /* Normalization speed (%) for Run 1 segment durations */
#define RUN2_SEG_ULTRA_SHORT_MS          300U  /* < 300 ms @ 45% (~12 cm) after 'S' -> drop to full entry_speed before 'S' */
#define RUN2_SEG_SHORT_BURST_MS          300U  /* 300..549 ms @ 45% (~12-22 cm) = Short-Burst straight (86% pop, >=146 ms settle) */
#define RUN2_SEG_MED_MS                  550U  /* >= 550 ms @ 45% (~22 cm) = Medium straight (96% burst, >=149 ms settle) */
#define RUN2_SEG_LONG_MS                 850U  /* >= 850 ms @ 45% (~34 cm) = Long straight (100% full throttle, >=184 ms settle) */
#define RUN2_SEG_SHORT_FINISH_MS         250U  /* >= 250 ms final straight -> full throttle into FINISH pad */
#define RUN2_SHORT_BOOST_FRAC            0.42f /* Boost for 42% of projected time on Short-Burst straights */
#define RUN2_MED_BOOST_FRAC              0.66f /* Boost for 66% of projected time on Medium straights */
#define RUN2_LONG_BOOST_FRAC             0.76f /* Boost for 76% of projected time on Long straights */
#define RUN2_S_BOOST_FRAC                0.84f /* Boost for 84% of projected time heading into open 'S' */

#define RUN2_ACCEL_STEP_PER_TICK         3.0f  /* +3.0%/2ms -> 65..100% in ~23 ms crisp full-battery launch */
#define RUN2_DECEL_STEP_PER_TICK         4.5f  /* -4.5%/2ms -> 100..60% in ~18 ms regenerative settle before junctions */
#define RUN2_EXIT_START_SPEED            65.0f /* Hot launch speed (%) out of a well-aligned turn (|pos| <= 1.5) */

#define RUN2_NODE_DEBOUNCE_TICKS         2U    /* 2 ticks (4 ms) fast node confirmation */
#define RUN2_CENTER_TICKS                0U    /* 0 ticks: brake immediately; natural stopping distance centers axle on node! */
#define RUN2_CENTER_SPEED                32.0f /* Optional centering creep (%) when RUN2_CENTER_TICKS > 0 */
#define RUN2_PRE_BRAKE_TICKS             34U   /* 34 ticks (68 ms) proven Run B stop (30 ms @ -80% + 38 ms short brake) */
#define RUN2_PRE_REV_TICKS               15U   /* 15 ticks (30 ms) strong reverse arrest matched to 60% entry speed */
#define RUN2_PRE_REV_SPEED               80.0f /* Reverse-torque arrest (%) proven with 0 RECOVERs in Run B */
#define RUN2_POST_BRAKE_TICKS            20U   /* 20 ticks (40 ms) proven Run B post-turn settle */
#define RUN2_POST_REV_TICKS              12U   /* Up to 12 active ticks (24 ms) velocity-aware counter-torque in Run 2 */
#define RUN2_POST_REV_SPEED              52.0f /* Counter-torque arrest (%) matched to 60/-78 in-place turns */
#define RUN2_PIVOT_MIN_TICKS             50U   /* 50 ticks (100 ms, ~35 deg) blind window in Run 2 turns */
#define RUN2_PIVOT_RAMP_TICKS            0U    /* 0 ticks: full torque from tick 0 (proven in Run B) */
#define RUN2_TURN_COOLDOWN_TICKS         30U   /* 30 ticks (60 ms) post-turn blanking (blocks post-turn wobble phantom triggers) */
#define RUN2_S_CLEAR_TICKS               4U    /* 4 ticks (8 ms) off outer edges to exit 'S' masking */
#define RUN2_S_MASK_MAX_TICKS            45U   /* 45 ticks (90 ms) max cap on 'S' outer-sensor masking */
#define RUN2_S_COOLDOWN_TICKS            25U   /* 25 ticks (50 ms) blanking after clearing 'S' node */
#define RUN2_FINISH_TICKS                8U    /* 8 ticks (16 ms) >=6 black sensors after last turn -> FINISH */
#define RUN2_RECOVER_SPEED               40.0f /* Controlled spin-back outer wheel (%) in Run 2 */
#define RUN2_RECOVER_INNER_SPEED         -54.0f /* Controlled spin-back inner wheel (%) in Fast Decay -> zero forward walk */

/* Run 2 Preset 1: Fast Replay (Run B's proven 60/-78 corners + 3-tier 86/96/100% straights) */
#define RUN2_P1_ENTRY_SPEED              60.0f /* Proven Run B junction-entry speed (%) matched to 68 ms PRE_BRK */
#define RUN2_P1_S_TIGHT_SPEED            80.0f /* Crossing speed (%) on 'S' when 300..549 ms turn follows */
#define RUN2_P1_SHORT_BOOST_SPEED        86.0f /* Pop burst (%) on 300..549 ms corridors */
#define RUN2_P1_MED_BOOST_SPEED          96.0f /* Burst speed (%) on Medium straights (>= 550 ms) */
#define RUN2_P1_STRAIGHT_S_SPEED         100.0f /* Speed (%) blasting straight through open 'S' nodes */
#define RUN2_P1_BOOST_SPEED              100.0f /* Full throttle (%) on Long straights & finish dash */
#define RUN2_P1_PIVOT_OUTER_SPEED        60.0f /* Proven Run B outer wheel (%) in Slow Decay (0 RECOVERs) */
#define RUN2_P1_PIVOT_INNER_SPEED        -78.0f /* Proven Run B inner wheel (%) in 1 kHz Fast Decay -> zero walk! */
#define RUN2_P1_PIVOT_CAPTURE_SPEED      22.0f /* Slow outer capture speed (%) once leading sensor spots branch */
#define RUN2_P1_PIVOT_CAPTURE_INNER      -30.0f /* Slow inner capture speed (%) compensating Fast-Decay torque loss */
#define RUN2_P1_KP                       34.0f
#define RUN2_P1_KD                       0.65f

/* Run 2 Preset 2: High-Grip Replay (for cleaned/disinfected tires via ESP-NOW PRESET 2) */
#define RUN2_P2_ENTRY_SPEED              62.0f
#define RUN2_P2_S_TIGHT_SPEED            84.0f
#define RUN2_P2_SHORT_BOOST_SPEED        90.0f
#define RUN2_P2_MED_BOOST_SPEED          98.0f
#define RUN2_P2_STRAIGHT_S_SPEED         100.0f
#define RUN2_P2_BOOST_SPEED              100.0f
#define RUN2_P2_PIVOT_OUTER_SPEED        64.0f
#define RUN2_P2_PIVOT_INNER_SPEED        -82.0f
#define RUN2_P2_PIVOT_CAPTURE_SPEED      22.0f
#define RUN2_P2_PIVOT_CAPTURE_INNER      -30.0f
#define RUN2_P2_KP                       35.0f
#define RUN2_P2_KD                       0.68f

/* ---- Parameter Presets (Filtered PD: Ki = 0, LPF on D) ---- */
/* Preset 1 (LED_RED OFF): Fast reliable cruise (65%) */
#define PRESET1_DRIVE_SCALE          1.0f
#define PRESET1_MOTOR_ENABLE         1U
#define PRESET1_BASE_SPEED           65.0f
#define PRESET1_KP                   28.0f
#define PRESET1_KD                   0.55f
#define PRESET1_D_ALPHA              LINE_PID_D_ALPHA

/* Preset 2 (LED_RED ON): Full-throttle 100% speed (hold SW2 1 s in IDLE) */
#define PRESET2_DRIVE_SCALE          1.0f
#define PRESET2_MOTOR_ENABLE         1U
#define PRESET2_BASE_SPEED           100.0f
#define PRESET2_KP                   45.0f
#define PRESET2_KD                   0.95f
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
