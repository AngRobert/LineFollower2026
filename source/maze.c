#include "maze.h"
#include <math.h>
#include <string.h>

static uint8_t popcount8(uint8_t v)
{
    uint8_t c = 0U;
    while (v != 0U) {
        c += (uint8_t)(v & 1U);
        v >>= 1U;
    }
    return c;
}

/* Strong branch trigger in FOLLOW:
 * At least 4 of the 5 sensors on that side active, including the outermost bit. */
static inline bool is_left_trigger(uint8_t norm_mask)
{
    return ((norm_mask & 0x01U) != 0U) && (popcount8((uint8_t)(norm_mask & 0x1FU)) >= 4U);
}

static inline bool is_right_trigger(uint8_t norm_mask)
{
    return ((norm_mask & 0x80U) != 0U) && (popcount8((uint8_t)(norm_mask & 0xF8U)) >= 4U);
}

/* Slightly wider side-branch latch while already crossing a junction in Run 1 JUNC_CROSS,
 * so skewed approaches to T or + junctions reliably latch both left and right edges. */
static inline bool is_left_latch(uint8_t norm_mask)
{
    return ((norm_mask & 0x01U) != 0U) && (popcount8((uint8_t)(norm_mask & 0x0FU)) >= 3U);
}

static inline bool is_right_latch(uint8_t norm_mask)
{
    return ((norm_mask & 0x80U) != 0U) && (popcount8((uint8_t)(norm_mask & 0xF0U)) >= 3U);
}

static int move_to_angle(char mv)
{
    switch (mv) {
        case 'S': return 0;
        case 'L': return 90;
        case 'B': return 180;
        case 'R': return 270;
        default:  return 0;
    }
}

static char angle_to_move(int ang)
{
    switch (ang) {
        case 0:   return 'S';
        case 90:  return 'L';
        case 180: return 'B';
        case 270: return 'R';
        default:  return 'S';
    }
}

/* Converts accumulated Run 1 FOLLOW ticks to normalized ms @ RUN2_REF_SPEED (45%). */
static uint16_t consume_normalized_seg_ms(maze_solver_t *m)
{
    float raw_ms  = (float)m->follow_ticks_accum * (1000.0f / (float)CONTROL_LOOP_HZ);
    float norm_ms = raw_ms * (m->run1_ref_speed / RUN2_REF_SPEED);
    m->follow_ticks_accum = 0U;

    if (norm_ms < 0.0f) {
        return 0U;
    }
    if (norm_ms > 60000.0f) {
        return 60000U;
    }
    return (uint16_t)(norm_ms + 0.5f);
}

/* Pushes a move ('R','S','L','B') along with the preceding straight duration (seg_ms),
 * and applies online dead-end simplification in lockstep.
 * Invariant: seg_ms[k] ALWAYS remains the straight corridor leading INTO node path[k]. */
static void maze_push_move(maze_solver_t *m, char mv, uint16_t seg_ms)
{
    if (m->raw_len < MAZE_MAX_PATH) {
        m->raw_path[m->raw_len++] = mv;
        m->raw_path[m->raw_len]   = '\0';
    }

    if (m->path_len < MAZE_MAX_PATH) {
        m->seg_ms[m->path_len] = seg_ms;
        m->path[m->path_len++] = mv;
    }

    while ((m->path_len >= 3U) && (m->path[m->path_len - 2U] == 'B')) {
        char a = m->path[m->path_len - 3U];
        char c = m->path[m->path_len - 1U];
        int net_ang = (move_to_angle(a) + 180 + move_to_angle(c)) % 360;
        m->path[m->path_len - 3U] = angle_to_move(net_ang);
        /* seg_ms[path_len - 3] is ALREADY the segment entering this junction — preserve it! */
        m->path_len -= 2U;
    }

    m->path[m->path_len] = '\0';
}

static void maze_log_event(maze_solver_t *m,
                           uint32_t t_ms,
                           uint8_t raw_mask,
                           uint8_t norm_mask,
                           maze_node_type_t node_type,
                           maze_decision_t decision,
                           uint16_t cross_ms)
{
    m->event_total++;
    if (m->event_count < MAZE_MAX_EVENTS) {
        maze_junc_event_t *ev = &m->events[m->event_count++];
        ev->t_ms      = t_ms;
        ev->raw_mask  = raw_mask;
        ev->norm_mask = norm_mask;
        ev->node_type = (uint8_t)node_type;
        ev->decision  = (uint8_t)decision;
        ev->path_len  = (uint8_t)((m->path_len > 255U) ? 255U : m->path_len);
        ev->raw_len   = (uint8_t)((m->raw_len  > 255U) ? 255U : m->raw_len);
        ev->cross_ms  = cross_ms;
    }
}

bool maze_compute_line_position(uint8_t norm_mask, float *out_pos)
{
    static const float k_weights[8] = {
        -3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f
    };

    float weighted_sum = 0.0f;
    uint8_t active_count = 0U;

    for (uint8_t i = 0U; i < 8U; i++) {
        if ((norm_mask & (1U << i)) != 0U) {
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

/* ==========================================================
   SPEED-ADAPTIVE 100% PWM HELPERS
   ========================================================== */

/* Linear interpolation fraction [0.0f .. 1.0f] between 65% cruise and 100% full throttle */
static float high_speed_alpha(float speed)
{
    if (speed <= 65.0f) {
        return 0.0f;
    }
    if (speed >= 100.0f) {
        return 1.0f;
    }
    return (speed - 65.0f) / 35.0f;
}

/* Traction-controlled launch ramp for Run 1 (eliminates 0->100% wheelspin off standstill/turns) */
static float run1_step_speed_ramp(maze_solver_t *m)
{
    if (m->current_speed < m->base_speed) {
        m->current_speed += MAZE_RUN1_ACCEL_STEP_PER_TICK;
        if (m->current_speed > m->base_speed) {
            m->current_speed = m->base_speed;
        }
    } else if (m->current_speed > m->base_speed) {
        m->current_speed = m->base_speed;
    }
    return m->current_speed;
}

/* High-speed PD mixing with error-adaptive outer-wheel trim:
 * - For |line_pos| <= LINE_HIGH_SPEED_TRIM_START: ZERO trim -> literal 100.0% straight-line blast!
 * - For |line_pos| > LINE_HIGH_SPEED_TRIM_START at >65% speed: trims outer wheel slightly so yaw
 *   authority snaps the car back onto center instead of flying off the tape at 100% PWM. */
static void apply_pd_mixing(maze_solver_t *m, float speed, float line_pos, maze_step_out_t *out)
{
    float eff_speed = speed;
    float abs_pos   = fabsf(line_pos);
    float hs_a      = high_speed_alpha(speed);

    if ((hs_a > 0.0f) && (abs_pos > LINE_HIGH_SPEED_TRIM_START)) {
        float trim = (abs_pos - LINE_HIGH_SPEED_TRIM_START) * LINE_HIGH_SPEED_TRIM_GAIN * hs_a;
        eff_speed -= trim;
        if (eff_speed < 58.0f) {
            eff_speed = 58.0f;
        }
    }

    float min_inner = LINE_MIN_INNER_SPEED;
    float out_limit = eff_speed - min_inner;
    if (out_limit < 5.0f) {
        out_limit = 5.0f;
    }
    m->pid.output_limit = out_limit;

    /* measurement = -line_pos => error = +line_pos:
     *   turn_cmd > 0 (line right) -> slow right wheel (turn right)
     *   turn_cmd < 0 (line left)  -> slow left wheel  (turn left) */
    float turn_cmd = pid_update(&m->pid, 0.0f, -line_pos, CONTROL_DT_S);
    float speed_l  = eff_speed;
    float speed_r  = eff_speed;

    if (turn_cmd > 0.0f) {
        speed_r = eff_speed - turn_cmd;
        if (speed_r < min_inner) {
            speed_r = min_inner;
        }
    } else if (turn_cmd < 0.0f) {
        speed_l = eff_speed + turn_cmd;
        if (speed_l < min_inner) {
            speed_l = min_inner;
        }
    }

    out->turn_cmd = turn_cmd;
    out->speed_l  = speed_l;
    out->speed_r  = speed_r;
}

/* ==========================================================
   RUN 2 SEGMENT SPEED PLANNER (COARSE BUCKETS + 'S' LOOKAHEAD)
   ========================================================== */

static uint16_t calc_boost_ticks(uint16_t norm_seg_ms, float boost_speed, float frac)
{
    if (boost_speed <= 1.0f || norm_seg_ms == 0U) {
        return 0U;
    }
    float proj_ms  = (float)norm_seg_ms * (RUN2_REF_SPEED / boost_speed);
    float boost_ms = proj_ms * frac;
    if (boost_ms < 20.0f) {
        return 0U;
    }
    float ticks = boost_ms * ((float)CONTROL_LOOP_HZ / 1000.0f);
    if (ticks > 3000.0f) {
        ticks = 3000.0f;
    }
    return (uint16_t)(ticks + 0.5f);
}

static void run2_begin_segment(maze_solver_t *m)
{
    bool is_final = (m->replay_idx >= m->path_len);
    uint16_t seg_ms = is_final ? m->finish_seg_ms : m->seg_ms[m->replay_idx];

    m->seg_boost_ticks = 0U;
    m->seg_boost_speed = m->run2_entry_speed;

    if (is_final) {
        /* Past last turn: race straight into FINISH PAD at full 100% throttle */
        m->seg_entry_speed = (seg_ms >= RUN2_SEG_SHORT_FINISH_MS)
                             ? m->run2_boost_speed
                             : m->run2_s_speed;
        return;
    }

    char next_mv = m->path[m->replay_idx];

    if (next_mv == 'S') {
        /* Look ahead across consecutive 'S' nodes to see if the straight runs all the way
         * to FINISH or has plenty of deceleration distance past this 'S' node. */
        uint32_t rem_after_s_ms = 0U;
        bool ends_at_finish = true;
        for (uint16_t k = m->replay_idx + 1U; k < m->path_len; k++) {
            rem_after_s_ms += m->seg_ms[k];
            if (m->path[k] != 'S') {
                ends_at_finish = false;
                break;
            }
        }
        if (ends_at_finish) {
            rem_after_s_ms += m->finish_seg_ms;
        }

        if (ends_at_finish) {
            /* Straight corridor all the way to FINISH: stay pinned at 100%! */
            m->seg_entry_speed = m->run2_boost_speed;
        } else if (rem_after_s_ms < RUN2_SEG_MED_MS) {
            /* Tight turn right after 'S': settle cleanly to repeatable entry speed before 'S' */
            m->seg_entry_speed = m->run2_entry_speed;
            if (seg_ms >= RUN2_SEG_LONG_MS) {
                m->seg_boost_speed = m->run2_boost_speed;
                m->seg_boost_ticks = calc_boost_ticks(seg_ms, m->run2_boost_speed, RUN2_LONG_BOOST_FRAC);
            }
        } else {
            /* Plenty of room past 'S': blast right through 'S' at 100% straight speed! */
            m->seg_entry_speed = m->run2_s_speed;
            if (seg_ms >= RUN2_SEG_MED_MS) {
                m->seg_boost_speed = m->run2_boost_speed;
                m->seg_boost_ticks = calc_boost_ticks(seg_ms, m->run2_boost_speed, RUN2_S_BOOST_FRAC);
            }
        }
        return;
    }

    /* Upcoming 90-deg turn ('R' or 'L'): coarse Short / Medium / Long buckets,
     * always settling cleanly back to repeatable run2_entry_speed well before the junction. */
    m->seg_entry_speed = m->run2_entry_speed;

    if (seg_ms >= RUN2_SEG_LONG_MS) {
        m->seg_boost_speed = m->run2_boost_speed;
        m->seg_boost_ticks = calc_boost_ticks(seg_ms, m->run2_boost_speed, RUN2_LONG_BOOST_FRAC);
    } else if (seg_ms >= RUN2_SEG_MED_MS) {
        m->seg_boost_speed = m->run2_med_speed;
        m->seg_boost_ticks = calc_boost_ticks(seg_ms, m->run2_med_speed, RUN2_MED_BOOST_FRAC);
    }
}

static float run2_step_speed_ramp(maze_solver_t *m, float abs_pos)
{
    float target = m->seg_entry_speed;
    if (m->seg_boost_ticks > 0U) {
        m->seg_boost_ticks--;
        target = m->seg_boost_speed;
    }

    /* Anti-wheelspin alignment gate: if badly off-center (|pos| >= 2.0, e.g. crooked turn exit),
     * cap forward target at RUN2_OFFLINE_SPEED_CAP until PD snaps the car back onto the tape! */
    if ((abs_pos >= 2.0f) && (target > RUN2_OFFLINE_SPEED_CAP)) {
        target = RUN2_OFFLINE_SPEED_CAP;
    }

    if (m->current_speed < target) {
        m->current_speed += RUN2_ACCEL_STEP_PER_TICK;
        if (m->current_speed > target) {
            m->current_speed = target;
        }
    } else if (m->current_speed > target) {
        m->current_speed -= RUN2_DECEL_STEP_PER_TICK;
        if (m->current_speed < target) {
            m->current_speed = target;
        }
    }

    return m->current_speed;
}

/* ==========================================================
   INITIALIZATION & MODE CONTROL
   ========================================================== */

void maze_init(maze_solver_t *m, float base_speed, float kp, float kd, float d_alpha)
{
    memset(m, 0, sizeof(*m));
    maze_start_run1(m, base_speed, kp, kd, d_alpha);
}

void maze_start_run1(maze_solver_t *m, float base_speed, float kp, float kd, float d_alpha)
{
    memset(m, 0, sizeof(*m));

    m->run_mode        = (uint8_t)MAZE_MODE_RUN1_EXPLORE;
    m->has_solved_path = false;
    m->base_speed      = base_speed;
    m->run1_ref_speed  = (base_speed > 5.0f) ? base_speed : RUN2_REF_SPEED;
    m->current_speed   = (base_speed > MAZE_RUN1_LAUNCH_SPEED) ? MAZE_RUN1_LAUNCH_SPEED : base_speed;

    float out_limit = base_speed - LINE_MIN_INNER_SPEED;
    if (out_limit < 5.0f) {
        out_limit = 5.0f;
    }
    pid_init(&m->pid, kp, 0.0f, kd, out_limit, d_alpha);

    m->state = MAZE_STATE_FOLLOW;
}

void maze_start_run2(maze_solver_t *m, uint8_t preset_id, float d_alpha)
{
    m->run_mode    = (uint8_t)MAZE_MODE_RUN2_SPEED;
    m->run2_preset = (preset_id == 2U) ? 2U : 1U;

    float kp, kd;
    if (m->run2_preset == 2U) {
        m->run2_entry_speed    = RUN2_P2_ENTRY_SPEED;
        m->run2_med_speed      = RUN2_P2_MED_BOOST_SPEED;
        m->run2_s_speed        = RUN2_P2_STRAIGHT_S_SPEED;
        m->run2_boost_speed    = RUN2_P2_BOOST_SPEED;
        m->run2_turn_fast      = RUN2_P2_TURN_FAST_SPEED;
        m->run2_turn_approach  = RUN2_P2_TURN_APPROACH_SPEED;
        m->run2_turn_capture   = RUN2_P2_TURN_CAPTURE_SPEED;
        kp = RUN2_P2_KP;
        kd = RUN2_P2_KD;
    } else {
        m->run2_entry_speed    = RUN2_P1_ENTRY_SPEED;
        m->run2_med_speed      = RUN2_P1_MED_BOOST_SPEED;
        m->run2_s_speed        = RUN2_P1_STRAIGHT_S_SPEED;
        m->run2_boost_speed    = RUN2_P1_BOOST_SPEED;
        m->run2_turn_fast      = RUN2_P1_TURN_FAST_SPEED;
        m->run2_turn_approach  = RUN2_P1_TURN_APPROACH_SPEED;
        m->run2_turn_capture   = RUN2_P1_TURN_CAPTURE_SPEED;
        kp = RUN2_P1_KP;
        kd = RUN2_P1_KD;
    }

    m->base_speed = m->run2_entry_speed;
    pid_init(&m->pid, kp, 0.0f, kd, m->run2_boost_speed - LINE_MIN_INNER_SPEED, d_alpha);

    /* Reset Run 2 runtime counters while preserving path[], seg_ms[], finish_seg_ms, run1_time_ms */
    m->state                   = MAZE_STATE_FOLLOW;
    m->pending_turn            = MAZE_DEC_NONE;
    m->state_ticks             = 0U;
    m->junction_cooldown_ticks = 0U;
    m->junc_debounce           = 0U;
    m->dead_end_ticks          = 0U;
    m->opposite_wait_ticks     = 0U;
    m->all_black_cnt           = 0U;
    m->junc_cross_ticks        = 0U;
    m->junc_entry_brake_ticks  = 0U;
    m->junc_entry_speed        = m->run2_entry_speed;
    m->clear_cnt               = 0U;
    m->straight_cnt            = 0U;
    m->last_valid_pos          = 0.0f;
    m->smooth_pos              = 0.0f;
    m->outer_edge_ticks        = 0U;
    m->center_track_ticks      = 0U;
    m->post_brake_target_ticks = 0U;
    m->turn_left_old_line      = false;
    m->turn_off_line_cnt       = 0U;
    m->turn_slowdown           = false;
    m->turn_slow_ticks         = 0U;
    m->turn_slow_white_cnt     = 0U;
    m->turn_brake_pulse_ticks  = 0U;
    m->recover_slowdown        = false;
    m->recover_slow_ticks      = 0U;
    m->post_best_pos           = 0.0f;
    m->post_has_best_pos       = false;
    m->post_brake_latched      = false;
    m->post_settle_cnt         = 0U;

    m->replay_idx              = 0U;
    m->current_speed           = RUN2_EXIT_START_SPEED;
    m->run2_time_ms            = 0U;
    m->event_count             = 0U;
    m->event_total             = 0U;

    run2_begin_segment(m);
}

void maze_clear_solved_path(maze_solver_t *m)
{
    m->has_solved_path = false;
    m->run_mode        = (uint8_t)MAZE_MODE_RUN1_EXPLORE;
    m->path_len        = 0U;
    m->raw_len         = 0U;
    m->path[0]         = '\0';
    m->raw_path[0]     = '\0';
    m->finish_seg_ms   = 0U;
    m->run1_time_ms    = 0U;
    m->run2_time_ms    = 0U;
    m->event_count     = 0U;
    m->event_total     = 0U;
}

/* ==========================================================
   RUN 1: CLASSIC RIGHT-HAND RULE (RSLB) EXPLORATION (65% & 100%)
   ========================================================== */

static uint16_t run1_junc_center_ticks(float entry_speed)
{
    /* Calibrated on final track: 32 ticks @ 65% (with CLEAR_TICKS=11 -> identical total advance
     * to proven 77e899e), scaling cleanly down to 8 ticks @ 100% PWM so kinetic energy stays centered. */
    float ticks = (float)MAZE_JUNCTION_CENTER_TICKS - ((entry_speed - 65.0f) * 0.68f);
    if (ticks < 8.0f) {
        ticks = 8.0f;
    }
    if (ticks > 45.0f) {
        ticks = 45.0f;
    }
    return (uint16_t)(ticks + 0.5f);
}

static void start_pre_brake(maze_solver_t *m, maze_decision_t turn_dec, maze_step_out_t *out)
{
    m->pending_turn = turn_dec;
    m->state        = MAZE_STATE_PRE_BRAKE;
    m->state_ticks  = 0U;
    out->brake      = true;
    out->speed_l    = 0.0f;
    out->speed_r    = 0.0f;
}

static void start_turn_state_run1(maze_solver_t *m, uint8_t norm_mask, maze_step_out_t *out)
{
    m->state_ticks            = 0U;
    m->turn_slowdown          = false;
    m->turn_slow_ticks        = 0U;
    m->turn_slow_white_cnt    = 0U;
    m->turn_brake_pulse_ticks = 0U;
    m->turn_off_line_cnt      = 0U;
    m->outer_edge_ticks       = 0U;
    m->turn_left_old_line     = ((norm_mask & 0x3CU) == 0U);

    if (m->pending_turn == MAZE_DEC_RIGHT) {
        m->state     = MAZE_STATE_TURN_RIGHT;
        out->speed_l =  MAZE_TURN_SPEED;
        out->speed_r = -MAZE_TURN_SPEED;
    } else if (m->pending_turn == MAZE_DEC_LEFT) {
        m->state     = MAZE_STATE_TURN_LEFT;
        out->speed_l = -MAZE_TURN_SPEED;
        out->speed_r =  MAZE_TURN_SPEED;
    } else {
        m->state     = MAZE_STATE_TURN_BACK;
        out->speed_l =  MAZE_TURN_180_SPEED;
        out->speed_r = -MAZE_TURN_180_SPEED;
    }
}

static uint16_t run2_junc_center_ticks(float entry_speed, uint16_t bar_clear_ticks)
{
    /* Bar-Clear Sync axle advance @ 33% (exact matched physical distance to Run 1's 40t@28%):
     * After the sensor bar clears the trailing edge of the 20 mm junction tape,
     * 27 ticks (54 ms) @ 33% places the wheel axle dead-center on the intersection! */
    float ticks = (float)RUN2_CENTER_TICKS_NOM - ((entry_speed - 74.0f) * 0.30f);
    if (bar_clear_ticks > 12U) {
        ticks -= (float)(bar_clear_ticks - 12U);
    }
    if (ticks < 15.0f) {
        ticks = 15.0f;
    }
    if (ticks > 34.0f) {
        ticks = 34.0f;
    }
    return (uint16_t)(ticks + 0.5f);
}

static void start_turn_state_run2(maze_solver_t *m, uint8_t norm_mask, maze_step_out_t *out)
{
    m->state_ticks            = 0U;
    m->turn_slowdown          = false;
    m->turn_slow_ticks        = 0U;
    m->turn_slow_white_cnt    = 0U;
    m->turn_brake_pulse_ticks = 0U;
    m->turn_off_line_cnt      = 0U;
    m->outer_edge_ticks       = 0U;
    m->turn_left_old_line     = ((norm_mask & 0x3CU) == 0U);

    if (m->pending_turn == MAZE_DEC_RIGHT) {
        m->state     = MAZE_STATE_TURN_RIGHT;
        out->speed_l =  m->run2_turn_fast;
        out->speed_r = -m->run2_turn_fast;
    } else if (m->pending_turn == MAZE_DEC_LEFT) {
        m->state     = MAZE_STATE_TURN_LEFT;
        out->speed_l = -m->run2_turn_fast;
        out->speed_r =  m->run2_turn_fast;
    } else {
        m->state     = MAZE_STATE_TURN_BACK;
        out->speed_l =  MAZE_TURN_180_SPEED;
        out->speed_r = -MAZE_TURN_180_SPEED;
    }
}

static void classify_and_decide_run1(maze_solver_t *m,
                                     uint32_t t_ms,
                                     bool saw_straight,
                                     maze_step_out_t *out)
{
    uint16_t cross_ms = (uint16_t)((t_ms >= m->junc_start_ms) ? (t_ms - m->junc_start_ms) : 0U);
    bool sl = m->saw_left;
    bool sr = m->saw_right;
    bool ss = saw_straight;

    maze_node_type_t node = MAZE_NODE_NONE;
    if (sl && sr && ss) {
        node = MAZE_NODE_CROSS;
    } else if (sl && sr && !ss) {
        node = MAZE_NODE_T;
    } else if (!sl && sr && ss) {
        node = MAZE_NODE_SR;
    } else if (!sl && sr && !ss) {
        node = MAZE_NODE_R;
    } else if (sl && !sr && ss) {
        node = MAZE_NODE_SL;
    } else if (sl && !sr && !ss) {
        node = MAZE_NODE_L;
    } else {
        /* Transient glitch without a confirmed side branch: resume line following */
        reset_pid_state(&m->pid);
        m->state                   = MAZE_STATE_FOLLOW;
        m->state_ticks             = 0U;
        m->smooth_pos              = 0.0f;
        m->outer_edge_ticks        = 0U;
        m->junction_cooldown_ticks = MAZE_JUNCTION_COOLDOWN_TICKS / 2U;
        m->current_speed           = (m->base_speed > MAZE_RUN1_LAUNCH_SPEED) ? MAZE_RUN1_LAUNCH_SPEED : m->base_speed;
        out->speed_l               = m->current_speed;
        out->speed_r               = m->current_speed;
        return;
    }

    maze_decision_t dec = MAZE_DEC_NONE;
#if MAZE_RULE_RIGHT_HAND
    /* Classic Right-Hand Rule (RSLB): Right > Straight > Left > Back */
    if (sr) {
        dec = MAZE_DEC_RIGHT;
    } else if (ss) {
        dec = MAZE_DEC_STRAIGHT;
    } else {
        dec = MAZE_DEC_LEFT;
    }
#else
    /* Left-Hand Rule (LSRB): Left > Straight > Right > Back */
    if (sl) {
        dec = MAZE_DEC_LEFT;
    } else if (ss) {
        dec = MAZE_DEC_STRAIGHT;
    } else {
        dec = MAZE_DEC_RIGHT;
    }
#endif

    uint16_t seg_ms = consume_normalized_seg_ms(m);
    maze_push_move(m, maze_decision_char((uint8_t)dec), seg_ms);
    maze_log_event(m, m->junc_start_ms, m->junc_trig_raw, m->junc_trig_norm, node, dec, cross_ms);

    if (dec == MAZE_DEC_STRAIGHT) {
        /* Going straight through SL (or SR in LHR): ramp smoothly back to full speed */
        reset_pid_state(&m->pid);
        m->state                   = MAZE_STATE_FOLLOW;
        m->state_ticks             = 0U;
        m->smooth_pos              = 0.0f;
        m->outer_edge_ticks        = 0U;
        m->junc_debounce           = 0U;
        m->dead_end_ticks          = 0U;
        m->junction_cooldown_ticks = MAZE_JUNCTION_COOLDOWN_TICKS;
        m->current_speed           = (m->base_speed > MAZE_RUN1_LAUNCH_SPEED) ? MAZE_RUN1_LAUNCH_SPEED : m->base_speed;
        out->speed_l               = m->current_speed;
        out->speed_r               = m->current_speed;
    } else {
        /* Record J_CROSS duration so J_CTR compensates for long/skewed crossings! */
        m->junc_cross_ticks = m->state_ticks;
        m->pending_turn     = dec;
        m->state            = MAZE_STATE_JUNC_CENTER;
        m->state_ticks      = 0U;
        out->speed_l        = MAZE_JUNCTION_CREEP_SPEED;
        out->speed_r        = MAZE_JUNCTION_CREEP_SPEED;
    }
}

static maze_step_out_t maze_step_run1(maze_solver_t *m, uint32_t t_ms, uint8_t raw_mask, uint8_t norm_mask)
{
    maze_step_out_t out;
    memset(&out, 0, sizeof(out));

    float line_pos  = 0.0f;
    bool  line_seen = maze_compute_line_position(norm_mask, &line_pos);
    out.line_seen = line_seen;
    out.line_pos  = line_pos;

    if (m->junction_cooldown_ticks > 0U) {
        m->junction_cooldown_ticks--;
    }
    if (m->outer_edge_ticks > 0U) {
        m->outer_edge_ticks--;
    }

    switch (m->state) {
        case MAZE_STATE_FOLLOW: {
            m->follow_ticks_accum++;
            float spd = run1_step_speed_ramp(m);
            uint8_t cnt = popcount8(norm_mask);

            /* Guard against angled straight tape (20mm/cos45 = 28mm = 4 sensors) triggering false 4-bit
             * branch while recentering from the SAME outer edge (|smooth_pos| > 1.85 -> require >=5 bits). */
            bool edge_guard_l = (m->smooth_pos < -MAZE_EDGE_4BIT_GUARD_THRESH) && (cnt < 5U);
            bool edge_guard_r = (m->smooth_pos >  MAZE_EDGE_4BIT_GUARD_THRESH) && (cnt < 5U);
            bool trig_l       = !edge_guard_l && is_left_trigger(norm_mask);
            bool trig_r       = !edge_guard_r && is_right_trigger(norm_mask);
            bool trig_wide    = (cnt >= 7U);

            if ((m->junction_cooldown_ticks == 0U) && (trig_l || trig_r || trig_wide)) {
                m->dead_end_ticks = 0U;
                m->junc_debounce++;

                if (m->junc_debounce >= MAZE_JUNCTION_DEBOUNCE_TICKS) {
                    m->state          = MAZE_STATE_JUNC_CROSS;
                    m->state_ticks    = 0U;
                    m->junc_debounce  = 0U;
                    m->junc_start_ms  = t_ms;
                    m->junc_trig_raw  = raw_mask;
                    m->junc_trig_norm = norm_mask;
                    m->saw_left       = trig_l || is_left_latch(norm_mask);
                    m->saw_right      = trig_r || is_right_latch(norm_mask);
                    m->all_black_cnt  = (popcount8(norm_mask) >= 7U) ? 1U : 0U;
                    m->clear_cnt      = 0U;
                    m->straight_cnt   = 0U;
                    m->junc_entry_speed = spd;
                    /* Above 65% speed, apply Active Short Brake on J_CROSS entry (up to 20 ms @ 100%)
                     * so high kinetic energy drops to creep speed across the 20 mm bar instead of overshooting! */
                    float hs = high_speed_alpha(spd);
                    m->junc_entry_brake_ticks = (uint8_t)((hs * (float)MAZE_JUNCTION_ENTRY_BRAKE_100) + 0.5f);
                }

                if (spd > 75.0f) {
                    out.brake = true;
                } else {
                    out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                    out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
                }
                break;
            }

            m->junc_debounce = 0U;

            if (line_seen) {
                m->dead_end_ticks = 0U;
                m->last_valid_pos = line_pos;
                m->smooth_pos     = (0.85f * m->smooth_pos) + (0.15f * line_pos);
                if ((norm_mask & 0x81U) != 0U) {
                    m->outer_edge_ticks = MAZE_OUTER_EDGE_HOLD_TICKS;
                } else if ((norm_mask & 0x3CU) != 0U) {
                    if (m->center_track_ticks < 255U) {
                        m->center_track_ticks++;
                    }
                }
                apply_pd_mixing(m, spd, line_pos, &out);
            } else {
                /* Dead end is unlocked once interior sensors tracked the line cleanly for >= 10 ms.
                 * Apply Active Short Brake immediately on 0x00 so 100% PWM momentum stops squarely on the stub! */
                bool from_outer_edge = (m->outer_edge_ticks > 0U) ||
                                       (fabsf(m->smooth_pos) > MAZE_DEAD_END_CENTER_THRESH);
                if ((m->center_track_ticks >= MAZE_DEAD_END_CENTER_TICKS) && !from_outer_edge) {
                    m->dead_end_ticks++;
                    out.brake = true;
                    if (m->dead_end_ticks >= MAZE_DEAD_END_CONFIRM_TICKS) {
                        m->dead_end_ticks     = 0U;
                        m->center_track_ticks = 0U;
                        m->junc_entry_speed   = spd;
                        uint16_t seg_ms = consume_normalized_seg_ms(m);
                        maze_push_move(m, 'B', seg_ms);
                        maze_log_event(m, t_ms, raw_mask, norm_mask, MAZE_NODE_DEAD_END, MAZE_DEC_BACK, 0U);
                        /* Advance drive axle closer to dead-end tip via JUNC_CENTER before spinning 180 deg
                         * so short stubs (~12 cm) never swing the sensor bar past the previous junction! */
                        m->pending_turn     = MAZE_DEC_BACK;
                        m->junc_cross_ticks = 0U;
                        m->state            = MAZE_STATE_JUNC_CENTER;
                        m->state_ticks      = 0U;
                        out.brake           = false;
                        out.speed_l         = MAZE_JUNCTION_CREEP_SPEED;
                        out.speed_r         = MAZE_JUNCTION_CREEP_SPEED;
                    }
                } else {
                    /* Filter single-tick (2 ms) outer-edge optical glitch before entering RECOVER */
                    m->dead_end_ticks++;
                    if (m->dead_end_ticks < RUN2_LOST_CONFIRM_TICKS) {
                        apply_pd_mixing(m, spd, m->last_valid_pos, &out);
                    } else {
                        m->dead_end_ticks         = 0U;
                        m->center_track_ticks     = 0U;
                        m->recover_slowdown       = false;
                        m->recover_slow_ticks     = 0U;
                        m->turn_brake_pulse_ticks = 0U;
                        m->state                  = MAZE_STATE_RECOVER;
                        m->state_ticks            = 0U;
                        if (m->last_valid_pos >= 0.0f) {
                            out.speed_l =  MAZE_RECOVER_SPEED;
                            out.speed_r = -MAZE_RECOVER_SPEED;
                        } else {
                            out.speed_l = -MAZE_RECOVER_SPEED;
                            out.speed_r =  MAZE_RECOVER_SPEED;
                        }
                    }
                }
            }
            break;
        }

        case MAZE_STATE_JUNC_CROSS: {
            m->state_ticks++;
            uint8_t cnt = popcount8(norm_mask);

            if (cnt >= 7U) {
                m->all_black_cnt++;
                if (m->all_black_cnt >= MAZE_JUNCTION_FINISH_TICKS) {
                    uint16_t cross_ms = (uint16_t)((t_ms >= m->junc_start_ms) ? (t_ms - m->junc_start_ms) : 0U);
                    m->finish_seg_ms   = consume_normalized_seg_ms(m);
                    m->has_solved_path = true;
                    m->run_mode        = (uint8_t)MAZE_MODE_RUN2_SPEED;
                    m->run1_time_ms    = t_ms;
                    maze_log_event(m, m->junc_start_ms, m->junc_trig_raw, m->junc_trig_norm,
                                   MAZE_NODE_FINISH, MAZE_DEC_FINISH, cross_ms);
                    m->state        = MAZE_STATE_FINISHED;
                    out.brake       = true;
                    out.done_finish = true;
                    break;
                }
            } else if (cnt < 6U) {
                m->all_black_cnt = 0U;
            }

            /* Cleared horizontal junction bar once neither side has a 3+-sensor branch signature
             * AND total active width is <= 3 sensors (normal straight tape is 2-3 sensors wide;
             * 4-sensor bands like 01111000 on a crooked 90-deg L/R bend are STILL the horizontal bar!). */
            bool tape_cleared = (!is_left_latch(norm_mask)) && (!is_right_latch(norm_mask)) && (cnt <= 3U);
            if (tape_cleared) {
                m->clear_cnt++;
                /* Count CONSECUTIVE interior-line ticks still present during the final 5 ticks
                 * of the clear window. Any 0x00 (or lone stray outer-edge pixel) resets straight_cnt
                 * to 0 so a crooked 90-deg L/R bend trailing edge can NEVER misclassify as SL/SR! */
                if (m->clear_cnt > (MAZE_JUNCTION_CLEAR_TICKS - 5U)) {
                    if ((norm_mask & 0x7EU) != 0U) {
                        m->straight_cnt++;
                    } else {
                        m->straight_cnt = 0U;
                    }
                }
            } else {
                m->clear_cnt    = 0U;
                m->straight_cnt = 0U;
                if (is_left_latch(norm_mask)) {
                    m->saw_left = true;
                }
                if (is_right_latch(norm_mask)) {
                    m->saw_right = true;
                }
            }

            bool nonfin_cap = (m->all_black_cnt < 5U) && (m->state_ticks >= MAZE_JUNCTION_NONFIN_CAP_TICKS);
            if (m->clear_cnt >= MAZE_JUNCTION_CLEAR_TICKS) {
                bool saw_straight = (m->straight_cnt >= 3U);
                classify_and_decide_run1(m, t_ms, saw_straight, &out);
            } else if (nonfin_cap || (m->state_ticks >= MAZE_JUNCTION_CROSS_TIMEOUT_TICKS)) {
                if (m->all_black_cnt >= (MAZE_JUNCTION_FINISH_TICKS / 2U)) {
                    uint16_t cross_ms = (uint16_t)((t_ms >= m->junc_start_ms) ? (t_ms - m->junc_start_ms) : 0U);
                    m->finish_seg_ms   = consume_normalized_seg_ms(m);
                    m->has_solved_path = true;
                    m->run_mode        = (uint8_t)MAZE_MODE_RUN2_SPEED;
                    m->run1_time_ms    = t_ms;
                    maze_log_event(m, m->junc_start_ms, m->junc_trig_raw, m->junc_trig_norm,
                                   MAZE_NODE_FINISH, MAZE_DEC_FINISH, cross_ms);
                    m->state        = MAZE_STATE_FINISHED;
                    out.brake       = true;
                    out.done_finish = true;
                } else {
                    bool saw_straight = ((norm_mask & 0x3CU) != 0U) && (cnt <= 3U);
                    classify_and_decide_run1(m, t_ms, saw_straight, &out);
                }
            } else if (m->junc_entry_brake_ticks > 0U) {
                /* High-speed Active Short Brake across leading edge to shed 100% PWM momentum */
                m->junc_entry_brake_ticks--;
                out.brake = true;
            } else {
                out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
            }
            break;
        }

        case MAZE_STATE_JUNC_CENTER: {
            m->state_ticks++;
            if (m->pending_turn == MAZE_DEC_BACK) {
                /* Dead-end stub axle advance (~5.5 cm @ 28%, scaled down if entered @ 100%):
                 * keeps sensor bar squarely on the return stub BEFORE the previous junction after 180 deg!
                 * Abort immediately if any stray/opposite tape appears ahead. */
                float hs = high_speed_alpha(m->junc_entry_speed);
                uint16_t adv_ticks = (uint16_t)((float)MAZE_DEAD_END_ADVANCE_TICKS - (hs * 18.0f) + 0.5f);
                if ((norm_mask != 0x00U) || (m->state_ticks >= adv_ticks)) {
                    start_pre_brake(m, MAZE_DEC_BACK, &out);
                } else {
                    out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                    out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
                }
                break;
            }
            /* Compensate J_CTR for approach speed AND long/skewed J_CROSS crossings (nominal ~21 ticks)
             * so total wheelbase advance stays constant from 65% all the way to 100% PWM! */
            uint16_t target_ctr = run1_junc_center_ticks(m->junc_entry_speed);
            if (m->junc_cross_ticks > 21U) {
                uint16_t excess = (uint16_t)(m->junc_cross_ticks - 21U);
                target_ctr = (target_ctr > (excess + 2U)) ? (uint16_t)(target_ctr - excess) : 2U;
            }
            if (m->state_ticks >= target_ctr) {
                start_pre_brake(m, m->pending_turn, &out);
            } else {
                out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
            }
            break;
        }

        case MAZE_STATE_PRE_BRAKE: {
            m->state_ticks++;
            /* All turns (R, L, and B after dead-end axle advance) arrive at creep speed (28%),
             * so use consistent gentle reverse-kill pulse without backing off the target point. */
            uint16_t rev_ticks   = MAZE_TURN_PRE_REV_TICKS;
            float    rev_speed   = MAZE_TURN_PRE_REV_SPEED;
            uint16_t total_ticks = MAZE_TURN_PRE_BRAKE_TICKS;

            if (m->state_ticks >= total_ticks) {
                start_turn_state_run1(m, norm_mask, &out);
            } else if (m->state_ticks <= rev_ticks) {
                out.speed_l = -rev_speed;
                out.speed_r = -rev_speed;
            } else {
                out.brake = true;
            }
            break;
        }

        case MAZE_STATE_TURN_RIGHT:
        case MAZE_STATE_TURN_LEFT:
        case MAZE_STATE_TURN_BACK: {
            m->state_ticks++;

            if (m->state_ticks >= MAZE_TURN_TIMEOUT_TICKS) {
                m->state      = MAZE_STATE_LOST_FAILSAFE;
                out.brake     = true;
                out.done_lost = true;
                break;
            }

            bool is_left_turn  = (m->state == MAZE_STATE_TURN_LEFT);
            uint16_t min_ticks = (m->state == MAZE_STATE_TURN_BACK)
                                 ? MAZE_TURN_180_MIN_TICKS
                                 : MAZE_TURN_90_MIN_TICKS;

            if (!m->turn_left_old_line) {
                if ((norm_mask & 0x3CU) == 0U) {
                    m->turn_off_line_cnt++;
                    if (m->turn_off_line_cnt >= 3U) {
                        m->turn_left_old_line = true;
                    }
                } else {
                    m->turn_off_line_cnt = 0U;
                }
            }

            if (m->turn_left_old_line && (m->state_ticks >= min_ticks)) {
                /* Directional & width-filtered capture:
                 * 1) edge_hit requires leading outer edge ON (0x03 CCW / 0xC0 CW) while center (0x18)
                 *    is WHITE -> cleanly catches both single lines (00000011) AND dual-band approaches
                 *    where an adjacent arm brushes the opposite edge (11000011), while rejecting wide
                 *    perpendicular bars / finish pads (00111011, 11111111)!
                 * 2) Once turn_slowdown is armed, capture_hit accepts cnt <= 6 in the capture zone
                 *    (0x1C CCW / 0x38 CW) so dual-band sweeps (11000011 -> 11000111) never miss!
                 * 3) center_clean catches clean thin centered lines (cnt <= 3) when not after wide bar. */
                uint8_t cnt = popcount8(norm_mask);
                if (cnt >= 5U) {
                    m->outer_edge_ticks = 8U;
                }
                bool center_clean = (m->outer_edge_ticks == 0U) &&
                                    (((norm_mask & 0x18U) == 0x18U) ||
                                     (((norm_mask & 0x18U) != 0U) && (cnt <= 2U))) &&
                                    ((norm_mask & 0x81U) == 0U) &&
                                    (cnt <= 3U);
                bool edge_hit    = false;
                bool capture_hit = false;

                if (is_left_turn) {
                    edge_hit    = ((norm_mask & 0x03U) != 0U) && ((norm_mask & 0x18U) == 0U);
                    capture_hit = (m->turn_slowdown && ((norm_mask & 0x1CU) != 0U) && (cnt <= 6U)) ||
                                  center_clean;
                } else {
                    edge_hit    = ((norm_mask & 0xC0U) != 0U) && ((norm_mask & 0x18U) == 0U);
                    capture_hit = (m->turn_slowdown && ((norm_mask & 0x38U) != 0U) && (cnt <= 6U)) ||
                                  center_clean;
                }

                if (capture_hit) {
                    m->state                   = MAZE_STATE_POST_BRAKE;
                    m->state_ticks             = 0U;
                    m->post_brake_target_ticks = MAZE_TURN_POST_BRAKE_TICKS;
                    m->post_has_best_pos       = line_seen;
                    m->post_best_pos           = line_seen ? line_pos : 0.0f;
                    m->post_brake_latched      = false;
                    m->post_settle_cnt         = 0U;
                    if (line_seen) {
                        m->last_valid_pos = line_pos;
                    }
                    out.brake = true;
                    break;
                }

                if (edge_hit && !m->turn_slowdown) {
                    m->turn_slowdown          = true;
                    m->turn_slow_ticks        = 0U;
                    m->turn_slow_white_cnt    = 0U;
                    m->turn_brake_pulse_ticks = MAZE_TURN_SLOWDOWN_BRAKE_TICKS;
                }
            }

            /* Anti-stall guard: if a stray/adjacent line triggered slowdown and then cleared back
             * to pure white (0x00) for >= 20 ms, clear slowdown so we resume full approach spin.
             * If stuck on outermost bit > 100 ms without capturing, kick back to full approach spin
             * (keeping turn_slowdown=true so edge_hit does not re-trigger brake taps). */
            if (m->turn_slowdown) {
                if (m->turn_slow_ticks < 50U) {
                    m->turn_slow_ticks++;
                }
                if (norm_mask == 0x00U) {
                    m->turn_slow_white_cnt++;
                    if (m->turn_slow_white_cnt >= 10U) {
                        m->turn_slowdown       = false;
                        m->turn_slow_ticks     = 0U;
                        m->turn_slow_white_cnt = 0U;
                    }
                } else {
                    m->turn_slow_white_cnt = 0U;
                }
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            float base_spin;
            if (m->state == MAZE_STATE_TURN_BACK) {
                /* 2-stage 180-deg profile: fast 64% sweep first 420 ms, then controlled 44% approach */
                base_spin = (m->state_ticks >= MAZE_TURN_180_DECEL_TICKS)
                            ? MAZE_TURN_180_APPROACH_SPEED
                            : MAZE_TURN_180_SPEED;
            } else {
                /* 2-stage 90-deg profile: fast 60% sweep first 230 ms, then controlled 48% approach */
                base_spin = (m->state_ticks >= MAZE_TURN_90_DECEL_TICKS)
                            ? MAZE_TURN_90_APPROACH_SPEED
                            : MAZE_TURN_SPEED;
            }
            bool use_slow = m->turn_slowdown && (m->turn_slow_ticks < 50U);
            float spin = use_slow ? MAZE_TURN_CAPTURE_SPEED : base_spin;
            if (is_left_turn) {
                out.speed_l = -spin;
                out.speed_r =  spin;
            } else {
                out.speed_l =  spin;
                out.speed_r = -spin;
            }
            break;
        }

        case MAZE_STATE_POST_BRAKE: {
            m->state_ticks++;

            bool is_left_turn = (m->pending_turn == MAZE_DEC_LEFT);
            bool from_recover = (m->pending_turn == MAZE_DEC_NONE);

            if (line_seen) {
                m->last_valid_pos = line_pos;
                if (!from_recover) {
                    if (!m->post_has_best_pos) {
                        m->post_has_best_pos = true;
                        m->post_best_pos     = line_pos;
                    } else if (is_left_turn) {
                        if (line_pos > m->post_best_pos) {
                            m->post_best_pos = line_pos;
                        } else if (line_pos <= (m->post_best_pos - 0.49f)) {
                            m->post_brake_latched = true;
                        }
                    } else {
                        if (line_pos < m->post_best_pos) {
                            m->post_best_pos = line_pos;
                        } else if (line_pos >= (m->post_best_pos + 0.49f)) {
                            m->post_brake_latched = true;
                        }
                    }
                }
            }

            /* Velocity-aware auto-latched counter-torque arrest (disabled for RECOVER) */
            bool need_counter = (!from_recover) &&
                                (!m->post_brake_latched) &&
                                (m->state_ticks <= MAZE_TURN_POST_REV_TICKS);
            if (need_counter && line_seen) {
                if (!is_left_turn && (line_pos > 1.5f)) {
                    need_counter = false;
                } else if (is_left_turn && (line_pos < -1.5f)) {
                    need_counter = false;
                }
            }

            if (need_counter) {
                if (is_left_turn) {
                    out.speed_l =  MAZE_TURN_POST_REV_SPEED;
                    out.speed_r = -MAZE_TURN_POST_REV_SPEED;
                } else {
                    out.speed_l = -MAZE_TURN_POST_REV_SPEED;
                    out.speed_r =  MAZE_TURN_POST_REV_SPEED;
                }
            } else {
                out.brake = true;
            }

            uint8_t target_ticks = (m->post_brake_target_ticks > 0U)
                                   ? m->post_brake_target_ticks
                                   : MAZE_TURN_POST_BRAKE_TICKS;
            if ((!from_recover) && m->post_brake_latched && line_seen &&
                (fabsf(line_pos) <= 0.5f) && (m->state_ticks >= 12U)) {
                m->post_settle_cnt++;
            } else {
                m->post_settle_cnt = 0U;
            }
            if ((m->state_ticks >= target_ticks) || (m->post_settle_cnt >= 2U)) {
                reset_pid_state(&m->pid);
                if (line_seen) {
                    m->last_valid_pos = line_pos;
                } else if (fabsf(m->last_valid_pos) < 0.5f) {
                    m->last_valid_pos = is_left_turn ? 3.5f : -3.5f;
                }
                m->smooth_pos         = m->last_valid_pos;
                m->outer_edge_ticks   = (!line_seen || ((norm_mask & 0x81U) != 0U))
                                        ? MAZE_OUTER_EDGE_HOLD_TICKS : 0U;
                bool landed_centered  = line_seen && ((norm_mask & 0x3CU) != 0U) && ((norm_mask & 0x81U) == 0U);
                m->center_track_ticks = landed_centered ? MAZE_DEAD_END_CENTER_TICKS : 0U;
                m->junc_debounce      = 0U;
                m->dead_end_ticks     = 0U;
                /* Traction-safe relaunch ramp prevents turn-exit wheelspin */
                m->current_speed      = (m->base_speed > MAZE_RUN1_LAUNCH_SPEED) ? MAZE_RUN1_LAUNCH_SPEED : m->base_speed;
                if (m->pending_turn == MAZE_DEC_BACK) {
                    m->junction_cooldown_ticks = landed_centered
                                                 ? MAZE_TURN_BACK_COOLDOWN_TICKS
                                                 : (uint16_t)(MAZE_TURN_BACK_COOLDOWN_TICKS + 8U);
                } else if (from_recover) {
                    m->junction_cooldown_ticks = 14U;
                } else {
                    m->junction_cooldown_ticks = landed_centered
                                                 ? MAZE_JUNCTION_COOLDOWN_TICKS
                                                 : (uint16_t)(MAZE_JUNCTION_COOLDOWN_TICKS + 8U);
                }
                m->state       = MAZE_STATE_FOLLOW;
                m->state_ticks = 0U;
            }
            break;
        }

        case MAZE_STATE_RECOVER: {
            m->state_ticks++;

            if (m->state_ticks >= LOST_LINE_FAILSAFE_TICKS) {
                m->state      = MAZE_STATE_LOST_FAILSAFE;
                out.brake     = true;
                out.done_lost = true;
                break;
            }

            bool spin_ccw = (m->last_valid_pos < 0.0f);

            /* Require true center alignment (0x18) or wide junction -> brake cleanly (no pinball!) */
            if (((norm_mask & 0x18U) != 0U) || (popcount8(norm_mask) >= 4U)) {
                m->pending_turn            = MAZE_DEC_NONE;
                m->post_brake_target_ticks = MAZE_RECOVER_BRAKE_TICKS;
                m->post_brake_latched      = true;
                m->post_has_best_pos       = false;
                m->post_settle_cnt         = 0U;
                m->state                   = MAZE_STATE_POST_BRAKE;
                m->state_ticks             = 0U;
                if (line_seen) {
                    m->last_valid_pos = line_pos;
                }
                out.brake = true;
                break;
            }

            bool edge_hit = spin_ccw ? ((norm_mask & 0x07U) != 0U) : ((norm_mask & 0xE0U) != 0U);
            if (edge_hit && !m->recover_slowdown) {
                m->recover_slowdown       = true;
                m->recover_slow_ticks     = 0U;
                m->turn_slow_white_cnt    = 0U;
                m->turn_brake_pulse_ticks = 3U;
            }

            /* Anti-stall guard in RECOVER:
             * - If back on white (0x00) for 20 ms, reset slowdown so real line still gets soft capture.
             * - If stalled on edge > 100 ms (50 ticks) without hitting center, boost back to full
             *   MAZE_RECOVER_SPEED continuously (keeping recover_slowdown=true to avoid re-braking). */
            if (m->recover_slowdown) {
                if (m->recover_slow_ticks < 50U) {
                    m->recover_slow_ticks++;
                }
                if (norm_mask == 0x00U) {
                    m->turn_slow_white_cnt++;
                    if (m->turn_slow_white_cnt >= 10U) {
                        m->recover_slowdown    = false;
                        m->recover_slow_ticks  = 0U;
                        m->turn_slow_white_cnt = 0U;
                    }
                } else {
                    m->turn_slow_white_cnt = 0U;
                }
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            bool use_slow = m->recover_slowdown && (m->recover_slow_ticks < 50U);
            float spin = use_slow ? MAZE_RECOVER_CAPTURE_SPEED : MAZE_RECOVER_SPEED;
            if (spin_ccw) {
                out.speed_l = -spin;
                out.speed_r =  spin;
            } else {
                out.speed_l =  spin;
                out.speed_r = -spin;
            }
            break;
        }

        case MAZE_STATE_FINISHED:
            out.brake       = true;
            out.done_finish = true;
            break;

        case MAZE_STATE_LOST_FAILSAFE:
        default:
            out.brake     = true;
            out.done_lost = true;
            break;
    }

    out.state = (uint8_t)m->state;
    return out;
}

/* ==========================================================
   RUN 2: MAXIMUM-SPEED 100% REPLAY (ZERO CLASSIFICATION PAUSES)
   ========================================================== */

static maze_step_out_t maze_step_run2(maze_solver_t *m, uint32_t t_ms, uint8_t raw_mask, uint8_t norm_mask)
{
    maze_step_out_t out;
    memset(&out, 0, sizeof(out));

    float line_pos  = 0.0f;
    bool  line_seen = maze_compute_line_position(norm_mask, &line_pos);
    out.line_seen = line_seen;
    out.line_pos  = line_pos;

    if (m->junction_cooldown_ticks > 0U) {
        m->junction_cooldown_ticks--;
    }
    if (m->outer_edge_ticks > 0U) {
        m->outer_edge_ticks--;
    }

    switch (m->state) {
        case MAZE_STATE_FOLLOW: {
            float spd = run2_step_speed_ramp(m, line_seen ? fabsf(line_pos) : 3.5f);
            uint8_t cnt = popcount8(norm_mask);

            /* ---- Final straight after all turns: race into FINISH PAD at 100% ---- */
            if (m->replay_idx >= m->path_len) {
                if ((m->junction_cooldown_ticks == 0U) && (cnt >= 6U)) {
                    m->all_black_cnt++;
                    if (m->all_black_cnt >= RUN2_FINISH_TICKS) {
                        m->run2_time_ms = t_ms;
                        maze_log_event(m, t_ms, raw_mask, norm_mask,
                                       MAZE_NODE_FINISH, MAZE_DEC_FINISH, 0U);
                        m->state        = MAZE_STATE_FINISHED;
                        out.brake       = true;
                        out.done_finish = true;
                        break;
                    }
                    out.speed_l = spd;
                    out.speed_r = spd;
                    break;
                } else if (cnt < 5U) {
                    m->all_black_cnt = 0U;
                }
            } else if (m->junction_cooldown_ticks == 0U) {
                /* ---- Known next node in simplified shortest path ---- */
                char next_mv      = m->path[m->replay_idx];
                bool edge_guard_l = (m->smooth_pos < -MAZE_EDGE_4BIT_GUARD_THRESH) && (cnt < 5U);
                bool edge_guard_r = (m->smooth_pos >  MAZE_EDGE_4BIT_GUARD_THRESH) && (cnt < 5U);
                bool trig_l       = !edge_guard_l && is_left_trigger(norm_mask);
                bool trig_r       = !edge_guard_r && is_right_trigger(norm_mask);
                bool trig_wide    = (cnt >= 7U);

                bool expected_trig = false;
                bool opposite_trig = false;

                if (next_mv == 'R') {
                    /* If opposite side already triggered on a skewed T/+ bar, accept 3-bit right latch too! */
                    expected_trig = trig_r || trig_wide ||
                                    ((m->opposite_wait_ticks > 0U) && is_right_latch(norm_mask));
                    opposite_trig = trig_l && !expected_trig;
                } else if (next_mv == 'L') {
                    expected_trig = trig_l || trig_wide ||
                                    ((m->opposite_wait_ticks > 0U) && is_left_latch(norm_mask));
                    opposite_trig = trig_r && !expected_trig;
                } else if (next_mv == 'S') {
                    expected_trig = trig_l || trig_r || trig_wide;
                } else {
                    expected_trig = trig_l || trig_r || trig_wide;
                }

                if (expected_trig) {
                    m->junc_debounce++;

                    if (m->junc_debounce >= RUN2_NODE_DEBOUNCE_TICKS) {
                        m->opposite_wait_ticks = 0U;
                        m->junc_debounce       = 0U;
                        m->seg_boost_ticks     = 0U;
                        m->replay_idx++;

                        if (next_mv == 'S') {
                            /* Blast straight through known 'S' with outer-sensor masking! */
                            maze_node_type_t s_node = trig_wide ? MAZE_NODE_CROSS : (trig_r ? MAZE_NODE_SR : MAZE_NODE_SL);
                            maze_log_event(m, t_ms, raw_mask, norm_mask, s_node, MAZE_DEC_STRAIGHT, 0U);
                            run2_begin_segment(m);
                            m->state         = MAZE_STATE_STRAIGHT_MASK;
                            m->state_ticks   = 0U;
                            m->clear_cnt     = 0U;
                            m->all_black_cnt = 0U;
                            reset_pid_state(&m->pid);
                            out.speed_l      = spd;
                            out.speed_r      = spd;
                        } else if ((next_mv == 'R') || (next_mv == 'L')) {
                            maze_node_type_t n_type = (next_mv == 'R') ? MAZE_NODE_R : MAZE_NODE_L;
                            maze_decision_t  n_dec  = (next_mv == 'R') ? MAZE_DEC_RIGHT : MAZE_DEC_LEFT;
                            maze_log_event(m, t_ms, raw_mask, norm_mask, n_type, n_dec, 0U);
                            m->junc_entry_speed = spd;
                            m->pending_turn     = n_dec;
                            m->state            = MAZE_STATE_JUNC_CENTER;
                            m->state_ticks      = 0U;
                            m->clear_cnt        = 0U;
                            m->junc_cross_ticks = 0U;
                            /* If arriving above 74% (e.g. Preset 1/2 entry or tail of boost), tap Active Short Brake
                             * across the leading edge to drop cleanly to 33% centering speed! */
                            float hs = (spd > 74.0f) ? ((spd - 74.0f) / 26.0f) : 0.0f;
                            if (hs > 1.0f) {
                                hs = 1.0f;
                            }
                            m->junc_entry_brake_ticks = (uint8_t)((hs * (float)RUN2_CENTER_ENTRY_BRAKE_100) + 0.5f);
                            if (m->junc_entry_brake_ticks > 0U) {
                                out.brake = true;
                            } else {
                                out.speed_l = RUN2_CENTER_SPEED;
                                out.speed_r = RUN2_CENTER_SPEED;
                            }
                        } else {
                            maze_log_event(m, t_ms, raw_mask, norm_mask, MAZE_NODE_DEAD_END, MAZE_DEC_BACK, 0U);
                            start_pre_brake(m, MAZE_DEC_BACK, &out);
                        }
                        break;
                    }

                    /* During 1-tick debounce: stay straight (slow down immediately on upcoming turn) */
                    if (next_mv == 'S') {
                        out.speed_l = spd;
                        out.speed_r = spd;
                    } else if (spd > 75.0f) {
                        out.brake = true;
                    } else {
                        out.speed_l = RUN2_CENTER_SPEED;
                        out.speed_r = RUN2_CENTER_SPEED;
                    }
                    break;
                }

                m->junc_debounce = 0U;

                /* Skewed T/+ guard: slow to creep speed so the expected edge gets plenty of ticks to latch */
                if (opposite_trig && (m->opposite_wait_ticks < 20U)) {
                    m->opposite_wait_ticks++;
                    out.speed_l = RUN2_CENTER_SPEED;
                    out.speed_r = RUN2_CENTER_SPEED;
                    break;
                }
                m->opposite_wait_ticks = 0U;
            }

            if (line_seen) {
                m->dead_end_ticks = 0U;
                m->last_valid_pos = line_pos;
                m->smooth_pos     = (0.85f * m->smooth_pos) + (0.15f * line_pos);
                apply_pd_mixing(m, spd, line_pos, &out);
            } else {
                /* Filter 1-tick (2 ms) comparator glitch at 100% speed before aborting to RECOVER */
                m->dead_end_ticks++;
                if (m->dead_end_ticks < RUN2_LOST_CONFIRM_TICKS) {
                    apply_pd_mixing(m, spd, m->last_valid_pos, &out);
                } else {
                    /* No dead ends exist in simplified Run 2 path -> controlled braked spin-back recovery.
                     * Cancel any active straight boost so recovery finishes the segment safely at entry speed. */
                    m->dead_end_ticks         = 0U;
                    m->seg_boost_ticks        = 0U;
                    m->recover_slowdown       = false;
                    m->recover_slow_ticks     = 0U;
                    m->turn_brake_pulse_ticks = 0U;
                    m->state                  = MAZE_STATE_RECOVER;
                    m->state_ticks            = 0U;
                    if (m->last_valid_pos >= 0.0f) {
                        out.speed_l =  RUN2_RECOVER_SPEED;
                        out.speed_r = -RUN2_RECOVER_SPEED;
                    } else {
                        out.speed_l = -RUN2_RECOVER_SPEED;
                        out.speed_r =  RUN2_RECOVER_SPEED;
                    }
                }
            }
            break;
        }

        case MAZE_STATE_STRAIGHT_MASK: {
            m->state_ticks++;
            float spd = run2_step_speed_ramp(m, 0.0f);
            uint8_t cnt = popcount8(norm_mask);

            bool on_bar = ((norm_mask & 0x81U) != 0U) || (cnt >= 4U);
            if (on_bar) {
                m->clear_cnt = 0U;
                reset_pid_state(&m->pid);
                if (cnt >= 7U) {
                    m->all_black_cnt++;
                    if (m->all_black_cnt >= (RUN2_S_MASK_MAX_TICKS - 5U)) {
                        m->run2_time_ms = t_ms;
                        maze_log_event(m, t_ms, raw_mask, norm_mask,
                                       MAZE_NODE_FINISH, MAZE_DEC_FINISH, 0U);
                        m->state        = MAZE_STATE_FINISHED;
                        out.brake       = true;
                        out.done_finish = true;
                        break;
                    }
                } else {
                    m->all_black_cnt = 0U;
                }
                out.speed_l = spd;
                out.speed_r = spd;
            } else {
                m->all_black_cnt = 0U;
                m->clear_cnt++;
                /* Inner 4 sensors only (bits 2..5) so perpendicular tape remnants can't pull PD */
                uint8_t masked = (uint8_t)(norm_mask & 0x3CU);
                float masked_pos = 0.0f;
                if (maze_compute_line_position(masked, &masked_pos)) {
                    m->last_valid_pos = masked_pos;
                    m->smooth_pos     = (0.85f * m->smooth_pos) + (0.15f * masked_pos);
                    apply_pd_mixing(m, spd, masked_pos, &out);
                } else {
                    out.speed_l = spd;
                    out.speed_r = spd;
                }
            }

            if ((m->clear_cnt >= RUN2_S_CLEAR_TICKS) || (m->state_ticks >= RUN2_S_MASK_MAX_TICKS)) {
                m->state                   = MAZE_STATE_FOLLOW;
                m->state_ticks             = 0U;
                m->junc_debounce           = 0U;
                m->dead_end_ticks          = 0U;
                m->smooth_pos              = m->last_valid_pos;
                m->junction_cooldown_ticks = RUN2_S_COOLDOWN_TICKS;
            }
            break;
        }

        case MAZE_STATE_JUNC_CENTER: {
            m->state_ticks++;

            /* Phase A: Confirm sensor bar clears trailing edge of 20 mm junction tape for 3 ticks (6 ms)
             * (exact same physical anchor as Run 1's J_CROSS -> J_CTR, immune to entry speed/battery!). */
            if (m->clear_cnt < 3U) {
                uint8_t cnt = popcount8(norm_mask);
                bool bar_cleared = (!is_left_latch(norm_mask)) && (!is_right_latch(norm_mask)) && (cnt <= 3U);
                if (bar_cleared) {
                    m->clear_cnt++;
                    if (m->clear_cnt == 3U) {
                        m->junc_cross_ticks = m->state_ticks;
                    }
                } else if (m->state_ticks >= 25U) {
                    m->clear_cnt        = 3U;
                    m->junc_cross_ticks = m->state_ticks;
                } else {
                    m->clear_cnt = 0U;
                }
            } else {
                m->clear_cnt++;
                uint16_t target_ctr = run2_junc_center_ticks(m->junc_entry_speed, m->junc_cross_ticks);
                if (m->clear_cnt >= target_ctr) {
                    start_pre_brake(m, m->pending_turn, &out);
                    break;
                }
            }

            if (m->junc_entry_brake_ticks > 0U) {
                m->junc_entry_brake_ticks--;
                out.brake = true;
            } else {
                out.speed_l = RUN2_CENTER_SPEED;
                out.speed_r = RUN2_CENTER_SPEED;
            }
            break;
        }

        case MAZE_STATE_PRE_BRAKE: {
            m->state_ticks++;
            if (m->state_ticks >= RUN2_PRE_BRAKE_TICKS) {
                start_turn_state_run2(m, norm_mask, &out);
            } else if (m->state_ticks <= RUN2_PRE_REV_TICKS) {
                /* Symmetric reverse pulse arrests forward speed squarely on axle center before spinning */
                out.speed_l = -RUN2_PRE_REV_SPEED;
                out.speed_r = -RUN2_PRE_REV_SPEED;
            } else {
                out.brake = true;
            }
            break;
        }

        case MAZE_STATE_TURN_RIGHT:
        case MAZE_STATE_TURN_LEFT:
        case MAZE_STATE_TURN_BACK: {
            m->state_ticks++;

            if (m->state_ticks >= MAZE_TURN_TIMEOUT_TICKS) {
                m->state      = MAZE_STATE_LOST_FAILSAFE;
                out.brake     = true;
                out.done_lost = true;
                break;
            }

            bool is_left_turn  = (m->state == MAZE_STATE_TURN_LEFT);
            bool is_back_turn  = (m->state == MAZE_STATE_TURN_BACK);
            uint16_t min_ticks = is_back_turn ? MAZE_TURN_180_MIN_TICKS : RUN2_TURN_MIN_TICKS;

            /* Phase 1: Confirm bar swept completely clear of old intersection/straight line */
            if (!m->turn_left_old_line) {
                if ((norm_mask & 0x3CU) == 0U) {
                    m->turn_off_line_cnt++;
                    if (m->turn_off_line_cnt >= 3U) {
                        m->turn_left_old_line = true;
                    }
                } else {
                    m->turn_off_line_cnt = 0U;
                }
            }

            /* Phase 2: Directional + width-filtered early capture (handles dual-band 11000011 too!) */
            if (m->turn_left_old_line && (m->state_ticks >= min_ticks)) {
                uint8_t cnt = popcount8(norm_mask);
                if (cnt >= 5U) {
                    m->outer_edge_ticks = 8U;
                }
                bool center_clean = (m->outer_edge_ticks == 0U) &&
                                    (((norm_mask & 0x18U) == 0x18U) ||
                                     (((norm_mask & 0x18U) != 0U) && (cnt <= 2U))) &&
                                    ((norm_mask & 0x81U) == 0U) &&
                                    (cnt <= 3U);
                bool edge_hit    = false;
                bool capture_hit = false;

                if (is_left_turn) {
                    edge_hit    = ((norm_mask & 0x03U) != 0U) && ((norm_mask & 0x18U) == 0U);
                    capture_hit = (m->turn_slowdown && ((norm_mask & 0x1CU) != 0U) && (cnt <= 6U)) ||
                                  center_clean;
                } else {
                    edge_hit    = ((norm_mask & 0xC0U) != 0U) && ((norm_mask & 0x18U) == 0U);
                    capture_hit = (m->turn_slowdown && ((norm_mask & 0x38U) != 0U) && (cnt <= 6U)) ||
                                  center_clean;
                }

                if (capture_hit) {
                    m->state                   = MAZE_STATE_POST_BRAKE;
                    m->state_ticks             = 0U;
                    m->post_brake_target_ticks = RUN2_POST_BRAKE_TICKS;
                    m->post_has_best_pos       = line_seen;
                    m->post_best_pos           = line_seen ? line_pos : 0.0f;
                    m->post_brake_latched      = false;
                    m->post_settle_cnt         = 0U;
                    if (line_seen) {
                        m->last_valid_pos = line_pos;
                    }
                    out.brake = true;
                    break;
                }

                if (edge_hit && !m->turn_slowdown) {
                    m->turn_slowdown          = true;
                    m->turn_slow_ticks        = 0U;
                    m->turn_slow_white_cnt    = 0U;
                    m->turn_brake_pulse_ticks = RUN2_TURN_SLOWDOWN_BRAKE_TICKS;
                }
            }

            /* Anti-stall guard: if a stray/adjacent tape triggered slowdown and returned to white
             * for >= 20 ms (like ms=7742..8542), reset slowdown so full approach spin resumes.
             * If stuck on outermost bit > 100 ms without capturing, kick back to full approach spin
             * without re-triggering brake taps. */
            if (m->turn_slowdown) {
                if (m->turn_slow_ticks < 50U) {
                    m->turn_slow_ticks++;
                }
                if (norm_mask == 0x00U) {
                    m->turn_slow_white_cnt++;
                    if (m->turn_slow_white_cnt >= 10U) {
                        m->turn_slowdown       = false;
                        m->turn_slow_ticks     = 0U;
                        m->turn_slow_white_cnt = 0U;
                    }
                } else {
                    m->turn_slow_white_cnt = 0U;
                }
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            bool use_slow = m->turn_slowdown && (m->turn_slow_ticks < 50U);
            if (is_back_turn) {
                float base_spin = (m->state_ticks >= MAZE_TURN_180_DECEL_TICKS)
                                  ? MAZE_TURN_180_APPROACH_SPEED
                                  : MAZE_TURN_180_SPEED;
                float spin = use_slow ? MAZE_TURN_CAPTURE_SPEED : base_spin;
                out.speed_l =  spin;
                out.speed_r = -spin;
            } else {
                /* 2-stage symmetric 2-wheel in-place spin: fast 78% sweep -> crisp 50% approach */
                float base_spin = (m->state_ticks >= RUN2_TURN_DECEL_TICKS)
                                  ? m->run2_turn_approach
                                  : m->run2_turn_fast;
                float spin = use_slow ? m->run2_turn_capture : base_spin;
                if (is_left_turn) {
                    out.speed_l = -spin;
                    out.speed_r =  spin;
                } else {
                    out.speed_l =  spin;
                    out.speed_r = -spin;
                }
            }
            break;
        }

        case MAZE_STATE_POST_BRAKE: {
            m->state_ticks++;

            bool is_left_turn = (m->pending_turn == MAZE_DEC_LEFT);
            bool from_recover = (m->pending_turn == MAZE_DEC_NONE);

            if (line_seen) {
                m->last_valid_pos = line_pos;
                if (!from_recover) {
                    if (!m->post_has_best_pos) {
                        m->post_has_best_pos = true;
                        m->post_best_pos     = line_pos;
                    } else if (is_left_turn) {
                        if (line_pos > m->post_best_pos) {
                            m->post_best_pos = line_pos;
                        } else if (line_pos <= (m->post_best_pos - 0.49f)) {
                            m->post_brake_latched = true;
                        }
                    } else {
                        if (line_pos < m->post_best_pos) {
                            m->post_best_pos = line_pos;
                        } else if (line_pos >= (m->post_best_pos + 0.49f)) {
                            m->post_brake_latched = true;
                        }
                    }
                }
            }

            /* Velocity-aware auto-latched counter-torque arrest for ultra-fast Run 2 pivots */
            bool need_counter = (!from_recover) &&
                                (!m->post_brake_latched) &&
                                (m->state_ticks <= RUN2_POST_REV_TICKS);
            if (need_counter && line_seen) {
                if (!is_left_turn && (line_pos > 1.5f)) {
                    need_counter = false;
                } else if (is_left_turn && (line_pos < -1.5f)) {
                    need_counter = false;
                }
            }

            if (need_counter) {
                if (is_left_turn) {
                    out.speed_l =  RUN2_POST_REV_SPEED;
                    out.speed_r = -RUN2_POST_REV_SPEED;
                } else {
                    out.speed_l = -RUN2_POST_REV_SPEED;
                    out.speed_r =  RUN2_POST_REV_SPEED;
                }
            } else {
                out.brake = true;
            }

            uint8_t target_ticks = (m->post_brake_target_ticks > 0U)
                                   ? m->post_brake_target_ticks
                                   : RUN2_POST_BRAKE_TICKS;
            if ((!from_recover) && m->post_brake_latched && line_seen &&
                (fabsf(line_pos) <= 0.5f) && (m->state_ticks >= 12U)) {
                m->post_settle_cnt++;
            } else {
                m->post_settle_cnt = 0U;
            }
            if ((m->state_ticks >= target_ticks) || (m->post_settle_cnt >= 2U)) {
                reset_pid_state(&m->pid);
                if (line_seen) {
                    m->last_valid_pos = line_pos;
                } else if (fabsf(m->last_valid_pos) < 0.5f) {
                    m->last_valid_pos = is_left_turn ? 3.5f : -3.5f;
                }
                m->smooth_pos          = m->last_valid_pos;
                m->junc_debounce       = 0U;
                m->dead_end_ticks      = 0U;
                m->opposite_wait_ticks = 0U;
                m->current_speed       = RUN2_EXIT_START_SPEED;
                if (from_recover) {
                    /* Coming out of mid-segment RECOVER: keep current segment & replay_idx intact */
                    m->junction_cooldown_ticks = 14U;
                } else {
                    bool landed_centered = line_seen && ((norm_mask & 0x3CU) != 0U) && ((norm_mask & 0x81U) == 0U);
                    m->junction_cooldown_ticks = landed_centered
                                                 ? RUN2_TURN_COOLDOWN_TICKS
                                                 : (uint16_t)(RUN2_TURN_COOLDOWN_TICKS + 6U);
                    run2_begin_segment(m);
                }
                m->state       = MAZE_STATE_FOLLOW;
                m->state_ticks = 0U;
            }
            break;
        }

        case MAZE_STATE_RECOVER: {
            m->state_ticks++;

            if (m->state_ticks >= LOST_LINE_FAILSAFE_TICKS) {
                m->state      = MAZE_STATE_LOST_FAILSAFE;
                out.brake     = true;
                out.done_lost = true;
                break;
            }

            bool spin_ccw = (m->last_valid_pos < 0.0f);

            if (((norm_mask & 0x18U) != 0U) || (popcount8(norm_mask) >= 4U)) {
                m->pending_turn            = MAZE_DEC_NONE;
                m->post_brake_target_ticks = MAZE_RECOVER_BRAKE_TICKS;
                m->post_brake_latched      = true;
                m->post_has_best_pos       = false;
                m->post_settle_cnt         = 0U;
                m->state                   = MAZE_STATE_POST_BRAKE;
                m->state_ticks             = 0U;
                if (line_seen) {
                    m->last_valid_pos = line_pos;
                }
                out.brake = true;
                break;
            }

            bool edge_hit = spin_ccw ? ((norm_mask & 0x07U) != 0U) : ((norm_mask & 0xE0U) != 0U);
            if (edge_hit && !m->recover_slowdown) {
                m->recover_slowdown       = true;
                m->recover_slow_ticks     = 0U;
                m->turn_slow_white_cnt    = 0U;
                m->turn_brake_pulse_ticks = 3U;
            }

            /* Anti-stall guard in RECOVER:
             * - If back on white (0x00) for 20 ms, reset slowdown so real line still gets soft capture.
             * - If stalled on edge > 100 ms (50 ticks) without hitting center, boost back to full
             *   RUN2_RECOVER_SPEED continuously (keeping recover_slowdown=true to avoid re-braking). */
            if (m->recover_slowdown) {
                if (m->recover_slow_ticks < 50U) {
                    m->recover_slow_ticks++;
                }
                if (norm_mask == 0x00U) {
                    m->turn_slow_white_cnt++;
                    if (m->turn_slow_white_cnt >= 10U) {
                        m->recover_slowdown    = false;
                        m->recover_slow_ticks  = 0U;
                        m->turn_slow_white_cnt = 0U;
                    }
                } else {
                    m->turn_slow_white_cnt = 0U;
                }
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            bool use_slow = m->recover_slowdown && (m->recover_slow_ticks < 50U);
            float spin = use_slow ? MAZE_RECOVER_CAPTURE_SPEED : RUN2_RECOVER_SPEED;
            if (spin_ccw) {
                out.speed_l = -spin;
                out.speed_r =  spin;
            } else {
                out.speed_l =  spin;
                out.speed_r = -spin;
            }
            break;
        }

        case MAZE_STATE_FINISHED:
            out.brake       = true;
            out.done_finish = true;
            break;

        case MAZE_STATE_LOST_FAILSAFE:
        default:
            out.brake     = true;
            out.done_lost = true;
            break;
    }

    out.state = (uint8_t)m->state;
    return out;
}

maze_step_out_t maze_step(maze_solver_t *m, uint32_t t_ms, uint8_t raw_mask, uint8_t norm_mask)
{
    if (m->run_mode == (uint8_t)MAZE_MODE_RUN2_SPEED) {
        return maze_step_run2(m, t_ms, raw_mask, norm_mask);
    }
    return maze_step_run1(m, t_ms, raw_mask, norm_mask);
}

const char *maze_node_str(uint8_t node_type)
{
    switch ((maze_node_type_t)node_type) {
        case MAZE_NODE_R:        return "R";
        case MAZE_NODE_L:        return "L";
        case MAZE_NODE_T:        return "T";
        case MAZE_NODE_CROSS:    return "+";
        case MAZE_NODE_SR:       return "SR";
        case MAZE_NODE_SL:       return "SL";
        case MAZE_NODE_DEAD_END: return "DEAD";
        case MAZE_NODE_FINISH:   return "FIN";
        default:                 return "NONE";
    }
}

char maze_decision_char(uint8_t decision)
{
    switch ((maze_decision_t)decision) {
        case MAZE_DEC_RIGHT:    return 'R';
        case MAZE_DEC_STRAIGHT: return 'S';
        case MAZE_DEC_LEFT:     return 'L';
        case MAZE_DEC_BACK:     return 'B';
        case MAZE_DEC_FINISH:   return 'F';
        default:                return '?';
    }
}

const char *maze_state_str(uint8_t state)
{
    switch ((maze_state_t)state) {
        case MAZE_STATE_FOLLOW:        return "FOLLOW";
        case MAZE_STATE_JUNC_CROSS:    return "J_CROSS";
        case MAZE_STATE_JUNC_CENTER:   return "J_CTR";
        case MAZE_STATE_PRE_BRAKE:     return "PRE_BRK";
        case MAZE_STATE_TURN_RIGHT:    return "TURN_R";
        case MAZE_STATE_TURN_LEFT:     return "TURN_L";
        case MAZE_STATE_TURN_BACK:     return "TURN_B";
        case MAZE_STATE_POST_BRAKE:    return "POST_BRK";
        case MAZE_STATE_STRAIGHT_MASK: return "S_MASK";
        case MAZE_STATE_RECOVER:       return "RECOVER";
        case MAZE_STATE_FINISHED:      return "FINISH";
        case MAZE_STATE_LOST_FAILSAFE: return "LOST";
        default:                       return "UNK";
    }
}

char maze_seg_bucket_char(uint16_t norm_seg_ms)
{
    if (norm_seg_ms >= RUN2_SEG_LONG_MS) {
        return 'L';
    }
    if (norm_seg_ms >= RUN2_SEG_MED_MS) {
        return 'M';
    }
    return 'S';
}
