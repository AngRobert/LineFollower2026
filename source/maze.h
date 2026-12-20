#ifndef MAZE_H
#define MAZE_H

#include <stdint.h>
#include <stdbool.h>
#include "Config.h"
#include "control_theory.h"

typedef enum {
    MAZE_MODE_RUN1_EXPLORE = 0,
    MAZE_MODE_RUN2_SPEED   = 1
} maze_run_mode_t;

typedef enum {
    MAZE_STATE_FOLLOW = 0,
    MAZE_STATE_JUNC_CROSS,
    MAZE_STATE_JUNC_CENTER,
    MAZE_STATE_PRE_BRAKE,
    MAZE_STATE_TURN_RIGHT,
    MAZE_STATE_TURN_LEFT,
    MAZE_STATE_TURN_BACK,
    MAZE_STATE_POST_BRAKE,
    MAZE_STATE_STRAIGHT_MASK,
    MAZE_STATE_RECOVER,
    MAZE_STATE_FINISHED,
    MAZE_STATE_LOST_FAILSAFE
} maze_state_t;

typedef enum {
    MAZE_NODE_NONE = 0,
    MAZE_NODE_R,         /* Forced 90-deg right bend */
    MAZE_NODE_L,         /* Forced 90-deg left bend */
    MAZE_NODE_T,         /* T-junction (left + right, no straight) */
    MAZE_NODE_CROSS,     /* 4-way cross (+) */
    MAZE_NODE_SR,        /* Straight + right */
    MAZE_NODE_SL,        /* Straight + left */
    MAZE_NODE_DEAD_END,  /* Dead end (all-white after center tracking) */
    MAZE_NODE_FINISH     /* Solid black finish pad */
} maze_node_type_t;

typedef enum {
    MAZE_DEC_NONE = 0,
    MAZE_DEC_RIGHT,
    MAZE_DEC_STRAIGHT,
    MAZE_DEC_LEFT,
    MAZE_DEC_BACK,
    MAZE_DEC_FINISH
} maze_decision_t;

typedef struct {
    uint32_t t_ms;
    uint8_t  raw_mask;
    uint8_t  norm_mask;
    uint8_t  node_type;
    uint8_t  decision;
    uint8_t  path_len;
    uint8_t  raw_len;
    uint16_t cross_ms;
} maze_junc_event_t;

typedef struct {
    float   speed_l;
    float   speed_r;
    float   line_pos;
    float   turn_cmd;
    bool    line_seen;
    bool    brake;
    bool    done_finish;
    bool    done_lost;
    uint8_t state;
} maze_step_out_t;

typedef struct {
    pid_struct        pid;
    float             base_speed;
    float             last_valid_pos;

    /* Run 1 vs Run 2 persistent mode & solved map */
    uint8_t           run_mode;
    bool              has_solved_path;
    float             run1_ref_speed;
    uint32_t          run1_time_ms;
    uint32_t          run2_time_ms;

    /* Active state machine */
    maze_state_t      state;
    maze_decision_t   pending_turn;
    uint16_t          state_ticks;
    uint16_t          junction_cooldown_ticks;
    uint8_t           junc_debounce;
    uint16_t          dead_end_ticks;
    uint8_t           opposite_wait_ticks;
    float             smooth_pos;
    uint8_t           outer_edge_ticks;
    uint8_t           center_track_ticks;
    uint8_t           post_brake_target_ticks;

    /* Run 1 junction classification, high-speed entry brake & segment timing */
    uint32_t          junc_start_ms;
    uint8_t           junc_trig_raw;
    uint8_t           junc_trig_norm;
    bool              saw_left;
    bool              saw_right;
    uint16_t          all_black_cnt;
    uint16_t          junc_cross_ticks;
    uint8_t           junc_entry_brake_ticks;
    float             junc_entry_speed;
    uint8_t           clear_cnt;
    uint8_t           straight_cnt;
    uint32_t          follow_ticks_accum;

    /* Closed-loop turn, velocity-aware post-brake & recovery tracking */
    bool              turn_left_old_line;
    uint8_t           turn_off_line_cnt;
    bool              turn_slowdown;
    uint8_t           turn_slow_ticks;
    uint8_t           turn_slow_white_cnt;
    uint8_t           turn_brake_pulse_ticks;
    bool              recover_slowdown;
    uint8_t           recover_slow_ticks;
    float             post_best_pos;
    bool              post_has_best_pos;
    bool              post_brake_latched;
    uint8_t           post_settle_cnt;

    /* Stored path (raw exploration history + online simplified shortest path) */
    char              raw_path[MAZE_MAX_PATH + 1U];
    uint16_t          raw_len;
    char              path[MAZE_MAX_PATH + 1U];
    uint16_t          path_len;

    /* Normalized Run 1 straight duration (ms @ RUN2_REF_SPEED) preceding each path[i] */
    uint16_t          seg_ms[MAZE_MAX_PATH];
    uint16_t          finish_seg_ms;

    /* Shared speed ramp & Run 2 high-speed replay runtime state */
    uint16_t          replay_idx;
    uint8_t           run2_preset;
    float             current_speed;
    float             seg_entry_speed;
    float             seg_boost_speed;
    uint16_t          seg_boost_ticks;
    float             run2_entry_speed;
    float             run2_med_speed;
    float             run2_s_speed;
    float             run2_boost_speed;
    float             run2_turn_fast;
    float             run2_turn_approach;
    float             run2_turn_capture;

    /* SRAM Junction Event Table (populated per run) */
    maze_junc_event_t events[MAZE_MAX_EVENTS];
    uint16_t          event_count;
    uint16_t          event_total;
} maze_solver_t;

/* Computes weighted line position in [-3.5, +3.5] from normalized 8-bit sensor mask.
 * Returns false if mask == 0x00 (all white). */
bool maze_compute_line_position(uint8_t norm_mask, float *out_pos);

/* Full reset: clears solved path and initializes for Run 1 exploration. */
void maze_init(maze_solver_t *m, float base_speed, float kp, float kd, float d_alpha);

/* Starts a fresh Run 1 (Explore & Optimize), wiping any prior path. */
void maze_start_run1(maze_solver_t *m, float base_speed, float kp, float kd, float d_alpha);

/* Starts a Run 2 (Maximum-Speed Replay), preserving the simplified path and segment buckets. */
void maze_start_run2(maze_solver_t *m, uint8_t preset_id, float d_alpha);

/* Clears stored path and disarms Run 2 back to Run 1 Explore mode. */
void maze_clear_solved_path(maze_solver_t *m);

/* Advances active Run 1 or Run 2 solver by one 500 Hz control tick (zero blocking I/O). */
maze_step_out_t maze_step(maze_solver_t *m, uint32_t t_ms, uint8_t raw_mask, uint8_t norm_mask);

/* Human-readable formatting helpers for IDLE UART dumps. */
const char *maze_node_str(uint8_t node_type);
char        maze_decision_char(uint8_t decision);
const char *maze_state_str(uint8_t state);
char        maze_seg_bucket_char(uint16_t norm_seg_ms);

#endif /* MAZE_H */
