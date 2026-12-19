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
   RUN 2 SEGMENT SPEED PLANNER (COARSE BUCKETS ONLY)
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
        /* Past last turn: race straight into FINISH PAD at max throttle */
        m->seg_entry_speed = (seg_ms >= RUN2_SEG_SHORT_FINISH_MS)
                             ? m->run2_boost_speed
                             : m->run2_s_speed;
        return;
    }

    char next_mv = m->path[m->replay_idx];

    if (next_mv == 'S') {
        /* Check if a tight turn immediately follows this 'S' junction */
        bool tight_turn_after = false;
        uint16_t after_idx = m->replay_idx + 1U;
        if (after_idx < m->path_len) {
            char after_mv = m->path[after_idx];
            if ((after_mv == 'R' || after_mv == 'L') && (m->seg_ms[after_idx] < RUN2_SEG_MED_MS)) {
                tight_turn_after = true;
            }
        }

        if (tight_turn_after) {
            m->seg_entry_speed = m->run2_entry_speed;
            if (seg_ms >= RUN2_SEG_LONG_MS) {
                m->seg_boost_speed = m->run2_boost_speed;
                m->seg_boost_ticks = calc_boost_ticks(seg_ms, m->run2_boost_speed, RUN2_LONG_BOOST_FRAC);
            }
        } else {
            /* Open corridor past 'S': blast right through at high straight speed */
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

static float run2_step_speed_ramp(maze_solver_t *m)
{
    float target = m->seg_entry_speed;
    if (m->seg_boost_ticks > 0U) {
        m->seg_boost_ticks--;
        target = m->seg_boost_speed;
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

static void apply_pd_mixing(maze_solver_t *m, float speed, float line_pos, maze_step_out_t *out)
{
    float out_limit = speed - LINE_MIN_INNER_SPEED;
    if (out_limit < 5.0f) {
        out_limit = 5.0f;
    }
    m->pid.output_limit = out_limit;

    /* measurement = -line_pos => error = +line_pos:
     *   turn_cmd > 0 (line right) -> slow right wheel (turn right)
     *   turn_cmd < 0 (line left)  -> slow left wheel  (turn left) */
    float turn_cmd = pid_update(&m->pid, 0.0f, -line_pos, CONTROL_DT_S);
    float speed_l  = speed;
    float speed_r  = speed;

    if (turn_cmd > 0.0f) {
        speed_r = speed - turn_cmd;
        if (speed_r < LINE_MIN_INNER_SPEED) {
            speed_r = LINE_MIN_INNER_SPEED;
        }
    } else if (turn_cmd < 0.0f) {
        speed_l = speed + turn_cmd;
        if (speed_l < LINE_MIN_INNER_SPEED) {
            speed_l = LINE_MIN_INNER_SPEED;
        }
    }

    out->turn_cmd = turn_cmd;
    out->speed_l  = speed_l;
    out->speed_r  = speed_r;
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
        m->run2_entry_speed   = RUN2_P2_ENTRY_SPEED;
        m->run2_med_speed     = RUN2_P2_MED_BOOST_SPEED;
        m->run2_s_speed       = RUN2_P2_STRAIGHT_S_SPEED;
        m->run2_boost_speed   = RUN2_P2_BOOST_SPEED;
        m->run2_pivot_outer   = RUN2_P2_PIVOT_OUTER_SPEED;
        m->run2_pivot_inner   = RUN2_P2_PIVOT_INNER_SPEED;
        m->run2_pivot_capture = RUN2_P2_PIVOT_CAPTURE_SPEED;
        kp = RUN2_P2_KP;
        kd = RUN2_P2_KD;
    } else {
        m->run2_entry_speed   = RUN2_P1_ENTRY_SPEED;
        m->run2_med_speed     = RUN2_P1_MED_BOOST_SPEED;
        m->run2_s_speed       = RUN2_P1_STRAIGHT_S_SPEED;
        m->run2_boost_speed   = RUN2_P1_BOOST_SPEED;
        m->run2_pivot_outer   = RUN2_P1_PIVOT_OUTER_SPEED;
        m->run2_pivot_inner   = RUN2_P1_PIVOT_INNER_SPEED;
        m->run2_pivot_capture = RUN2_P1_PIVOT_CAPTURE_SPEED;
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
    m->turn_brake_pulse_ticks  = 0U;
    m->recover_slowdown        = false;
    m->post_best_pos           = 0.0f;
    m->post_has_best_pos       = false;
    m->post_brake_latched      = false;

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
   RUN 1: CLASSIC RIGHT-HAND RULE (RSLB) EXPLORATION
   ========================================================== */

static uint16_t run1_junc_center_ticks(float base_speed)
{
    /* Faster approach carries more momentum through J_CROSS -> fewer extra creep ticks needed */
    float ticks = 45.0f - ((base_speed - 45.0f) * 0.52f);
    if (ticks < 14.0f) {
        ticks = 14.0f;
    }
    if (ticks > 50.0f) {
        ticks = 50.0f;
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
    m->turn_brake_pulse_ticks = 0U;
    m->turn_off_line_cnt      = 0U;
    m->turn_left_old_line     = ((norm_mask & 0x3CU) == 0U);

    /* With MOTOR_LEFT_INVERT=0 & MOTOR_RIGHT_INVERT=0, CW and CCW spins are 100% symmetric. */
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

static void start_pivot_state_run2(maze_solver_t *m, maze_step_out_t *out)
{
    m->state_ticks            = 0U;
    m->turn_slowdown          = false;
    m->turn_brake_pulse_ticks = 0U;
    m->turn_off_line_cnt      = 0U;
    /* In Run 2 we pivot right at the intersection bar, so ALWAYS confirm clearing the old bar/line */
    m->turn_left_old_line     = false;

    if (m->pending_turn == MAZE_DEC_RIGHT) {
        m->state     = MAZE_STATE_TURN_RIGHT;
        out->speed_l = m->run2_pivot_outer;
        out->speed_r = m->run2_pivot_inner;
    } else if (m->pending_turn == MAZE_DEC_LEFT) {
        m->state     = MAZE_STATE_TURN_LEFT;
        out->speed_l = m->run2_pivot_inner;
        out->speed_r = m->run2_pivot_outer;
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
        out->speed_l               = MAZE_JUNCTION_CREEP_SPEED;
        out->speed_r               = MAZE_JUNCTION_CREEP_SPEED;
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
        /* Going straight through SL (or SR in LHR): no stop, resume PD immediately */
        reset_pid_state(&m->pid);
        m->state                   = MAZE_STATE_FOLLOW;
        m->state_ticks             = 0U;
        m->smooth_pos              = 0.0f;
        m->outer_edge_ticks        = 0U;
        m->junc_debounce           = 0U;
        m->dead_end_ticks          = 0U;
        m->junction_cooldown_ticks = MAZE_JUNCTION_COOLDOWN_TICKS;
        out->speed_l               = m->base_speed;
        out->speed_r               = m->base_speed;
    } else {
        /* Advance axle onto the intersection center before braking and turning 90 deg */
        m->pending_turn = dec;
        m->state        = MAZE_STATE_JUNC_CENTER;
        m->state_ticks  = 0U;
        out->speed_l    = MAZE_JUNCTION_CREEP_SPEED;
        out->speed_r    = MAZE_JUNCTION_CREEP_SPEED;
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

            bool trig_l    = is_left_trigger(norm_mask);
            bool trig_r    = is_right_trigger(norm_mask);
            bool trig_wide = (popcount8(norm_mask) >= 7U);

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
                }

                out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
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
                apply_pd_mixing(m, m->base_speed, line_pos, &out);
            } else {
                /* Dead end is unlocked as soon as interior sensors tracked the line cleanly for >= 10 ms
                 * (independent of junction_cooldown_ticks, so short dead ends right after a Right turn
                 * trigger a clean U-turn instead of RECOVER). */
                bool from_outer_edge = (m->outer_edge_ticks > 0U) ||
                                       (fabsf(m->smooth_pos) > MAZE_DEAD_END_CENTER_THRESH);
                if ((m->center_track_ticks >= MAZE_DEAD_END_CENTER_TICKS) && !from_outer_edge) {
                    m->dead_end_ticks++;
                    out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                    out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
                    if (m->dead_end_ticks >= MAZE_DEAD_END_CONFIRM_TICKS) {
                        m->dead_end_ticks     = 0U;
                        m->center_track_ticks = 0U;
                        uint16_t seg_ms = consume_normalized_seg_ms(m);
                        maze_push_move(m, 'B', seg_ms);
                        maze_log_event(m, t_ms, raw_mask, norm_mask, MAZE_NODE_DEAD_END, MAZE_DEC_BACK, 0U);
                        /* Advance axle near the dead-end tip D before spinning 180 deg so that even on
                         * short dead-end stubs (D < 2*L), the sensor lands back ON the stub (D - L > 0)
                         * instead of jumping past the return intersection or sweeping over it at ~120 deg. */
                        m->pending_turn      = MAZE_DEC_BACK;
                        m->state             = MAZE_STATE_DEAD_END_ADVANCE;
                        m->state_ticks       = 0U;
                        m->dead_end_obst_cnt = 0U;
                    }
                } else {
                    m->dead_end_ticks         = 0U;
                    m->center_track_ticks     = 0U;
                    m->recover_slowdown       = false;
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

            bool tape_cleared = ((norm_mask & 0x81U) == 0U) && (cnt <= 4U);
            if (tape_cleared) {
                m->clear_cnt++;
                if (m->clear_cnt > (MAZE_JUNCTION_CLEAR_TICKS / 2U)) {
                    if (norm_mask != 0x00U) {
                        m->straight_cnt++;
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

            if (m->clear_cnt >= MAZE_JUNCTION_CLEAR_TICKS) {
                bool saw_straight = (m->straight_cnt >= 2U);
                classify_and_decide_run1(m, t_ms, saw_straight, &out);
            } else if (m->state_ticks >= MAZE_JUNCTION_CROSS_TIMEOUT_TICKS) {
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
                    bool saw_straight = ((norm_mask & 0x3CU) != 0U) && (cnt <= 4U);
                    classify_and_decide_run1(m, t_ms, saw_straight, &out);
                }
            } else {
                out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
            }
            break;
        }

        case MAZE_STATE_JUNC_CENTER: {
            m->state_ticks++;
            if (m->state_ticks >= run1_junc_center_ticks(m->base_speed)) {
                start_pre_brake(m, m->pending_turn, &out);
            } else {
                out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
            }
            break;
        }

        case MAZE_STATE_DEAD_END_ADVANCE: {
            m->state_ticks++;
            /* Early-abort guard: if another maze tape sits just ahead of the dead-end tip,
             * stop advancing immediately so we never cross onto an adjacent corridor. */
            if (norm_mask != 0x00U) {
                m->dead_end_obst_cnt++;
            } else {
                m->dead_end_obst_cnt = 0U;
            }

            if ((m->state_ticks >= MAZE_DEAD_END_ADVANCE_TICKS) || (m->dead_end_obst_cnt >= 2U)) {
                start_pre_brake(m, MAZE_DEC_BACK, &out);
            } else {
                out.speed_l = MAZE_JUNCTION_CREEP_SPEED;
                out.speed_r = MAZE_JUNCTION_CREEP_SPEED;
            }
            break;
        }

        case MAZE_STATE_PRE_BRAKE: {
            m->state_ticks++;
            if (m->state_ticks >= MAZE_TURN_PRE_BRAKE_TICKS) {
                start_turn_state_run1(m, norm_mask, &out);
            } else if (m->state_ticks <= MAZE_TURN_PRE_REV_TICKS) {
                /* Symmetric forward-kill reverse pulse (both motors Fast Decay since MOTOR_*_INVERT=0) */
                out.speed_l = -MAZE_TURN_PRE_REV_SPEED;
                out.speed_r = -MAZE_TURN_PRE_REV_SPEED;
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
            uint16_t min_ticks = is_back_turn ? MAZE_TURN_180_MIN_TICKS : MAZE_TURN_90_MIN_TICKS;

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
                /* On 180-deg U-turns, reject wide bars (popcount >= 5) so grazing a perpendicular
                 * junction bar behind a short dead end never triggers a false early stop. */
                uint8_t cnt = popcount8(norm_mask);
                bool line_width_ok = (!is_back_turn) || ((cnt >= 1U) && (cnt <= 4U));

                /* 1) Dead-center capture (bits 3..4) checked FIRST even during slowdown brake pulse */
                if (((norm_mask & 0x18U) != 0U) && line_width_ok) {
                    m->state                   = MAZE_STATE_POST_BRAKE;
                    m->state_ticks             = 0U;
                    m->post_brake_target_ticks = MAZE_TURN_POST_BRAKE_TICKS;
                    m->post_has_best_pos       = true;
                    m->post_best_pos           = line_pos;
                    m->post_brake_latched      = false;
                    m->last_valid_pos          = line_pos;
                    out.brake                  = true;
                    break;
                }

                /* 2) First outer-edge touch arms an 8 ms Active Short Brake pulse to kill spin
                 *    inertia, then creeps gently at 24% straight into dead center 0x18. */
                bool edge_hit = is_left_turn ? ((norm_mask & 0x07U) != 0U) : ((norm_mask & 0xE0U) != 0U);
                if (edge_hit && line_width_ok && !m->turn_slowdown) {
                    m->turn_slowdown          = true;
                    m->turn_brake_pulse_ticks = MAZE_TURN_SLOWDOWN_BRAKE_TICKS;
                }
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            float base_spin = (m->state == MAZE_STATE_TURN_BACK)
                              ? MAZE_TURN_180_SPEED
                              : MAZE_TURN_SPEED;
            float spin = m->turn_slowdown ? MAZE_TURN_CAPTURE_SPEED : base_spin;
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
                        /* CCW turn moves line_pos RIGHT (+). Any step back LEFT latches short brake. */
                        if (line_pos > m->post_best_pos) {
                            m->post_best_pos = line_pos;
                        } else if (line_pos <= (m->post_best_pos - 0.49f)) {
                            m->post_brake_latched = true;
                        }
                    } else {
                        /* CW turn moves line_pos LEFT (-). Any step back RIGHT latches short brake. */
                        if (line_pos < m->post_best_pos) {
                            m->post_best_pos = line_pos;
                        } else if (line_pos >= (m->post_best_pos + 0.49f)) {
                            m->post_brake_latched = true;
                        }
                    }
                }
            }

            /* Velocity-aware auto-latched counter-torque arrest (disabled for RECOVER):
             * Only fires inside +-1.5 and permanently latches to Active Short Brake on any reversal. */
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
            if (m->state_ticks >= target_ticks) {
                reset_pid_state(&m->pid);
                if (line_seen) {
                    m->last_valid_pos = line_pos;
                } else if (fabsf(m->last_valid_pos) < 0.5f) {
                    /* Fallback only if we exited on 0x00 without observing a real exit side */
                    m->last_valid_pos = is_left_turn ? 3.5f : -3.5f;
                }
                m->smooth_pos         = m->last_valid_pos;
                m->outer_edge_ticks   = (!line_seen || ((norm_mask & 0x81U) != 0U))
                                        ? MAZE_OUTER_EDGE_HOLD_TICKS : 0U;
                /* If the turn landed cleanly centered on interior sensors, pre-credit center tracking
                 * so an ultra-short dead end right after a 90-deg turn triggers DEAD_END immediately. */
                bool landed_centered  = line_seen && ((norm_mask & 0x3CU) != 0U) && ((norm_mask & 0x81U) == 0U);
                m->center_track_ticks = landed_centered ? MAZE_DEAD_END_CENTER_TICKS : 0U;
                m->junc_debounce      = 0U;
                m->dead_end_ticks     = 0U;
                if (m->pending_turn == MAZE_DEC_BACK) {
                    m->junction_cooldown_ticks = MAZE_TURN_BACK_COOLDOWN_TICKS;
                } else if (from_recover) {
                    m->junction_cooldown_ticks = 10U;
                } else {
                    m->junction_cooldown_ticks = MAZE_JUNCTION_COOLDOWN_TICKS;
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

            /* 1) Capture on center (0x18) or wide junction bar -> pure Active Short Brake (no pinball) */
            if (((norm_mask & 0x18U) != 0U) || (popcount8(norm_mask) >= 4U)) {
                m->pending_turn            = MAZE_DEC_NONE;
                m->post_brake_target_ticks = MAZE_RECOVER_BRAKE_TICKS;
                m->post_brake_latched      = true;
                m->post_has_best_pos       = false;
                m->state                   = MAZE_STATE_POST_BRAKE;
                m->state_ticks             = 0U;
                if (line_seen) {
                    m->last_valid_pos = line_pos;
                }
                out.brake = true;
                break;
            }

            /* 2) Outer-edge touch -> 6 ms brake pulse + gentle capture creep */
            bool edge_hit = spin_ccw ? ((norm_mask & 0x07U) != 0U) : ((norm_mask & 0xE0U) != 0U);
            if (edge_hit && !m->recover_slowdown) {
                m->recover_slowdown       = true;
                m->turn_brake_pulse_ticks = 3U;
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            float spin = m->recover_slowdown ? MAZE_RECOVER_CAPTURE_SPEED : MAZE_RECOVER_SPEED;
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
   RUN 2: MAXIMUM-SPEED REPLAY (ZERO CLASSIFICATION PAUSES)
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
            float spd = run2_step_speed_ramp(m);
            uint8_t cnt = popcount8(norm_mask);

            /* ---- Final straight after all turns: race into FINISH PAD ---- */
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
                char next_mv   = m->path[m->replay_idx];
                bool trig_l    = is_left_trigger(norm_mask);
                bool trig_r    = is_right_trigger(norm_mask);
                bool trig_wide = (cnt >= 7U);

                bool expected_trig = false;
                bool opposite_trig = false;

                if (next_mv == 'R') {
                    expected_trig = trig_r || trig_wide;
                    opposite_trig = trig_l && !expected_trig;
                } else if (next_mv == 'L') {
                    expected_trig = trig_l || trig_wide;
                    opposite_trig = trig_r && !expected_trig;
                } else if (next_mv == 'S') {
                    expected_trig = trig_l || trig_r || trig_wide;
                } else {
                    expected_trig = trig_l || trig_r || trig_wide;
                }

                if (expected_trig) {
                    m->opposite_wait_ticks = 0U;
                    m->junc_debounce++;

                    if (m->junc_debounce >= RUN2_NODE_DEBOUNCE_TICKS) {
                        m->junc_debounce   = 0U;
                        m->seg_boost_ticks = 0U;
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
                        } else if (next_mv == 'R') {
                            maze_log_event(m, t_ms, raw_mask, norm_mask, MAZE_NODE_R, MAZE_DEC_RIGHT, 0U);
                            start_pre_brake(m, MAZE_DEC_RIGHT, &out);
                        } else if (next_mv == 'L') {
                            maze_log_event(m, t_ms, raw_mask, norm_mask, MAZE_NODE_L, MAZE_DEC_LEFT, 0U);
                            start_pre_brake(m, MAZE_DEC_LEFT, &out);
                        } else {
                            maze_log_event(m, t_ms, raw_mask, norm_mask, MAZE_NODE_DEAD_END, MAZE_DEC_BACK, 0U);
                            start_pre_brake(m, MAZE_DEC_BACK, &out);
                        }
                        break;
                    }

                    /* Hold straight during 1-tick debounce so PD never swerves */
                    out.speed_l = spd;
                    out.speed_r = spd;
                    break;
                }

                m->junc_debounce = 0U;

                /* Skewed T/+ guard: if opposite edge hits a few ms before expected edge, hold straight */
                if (opposite_trig && (m->opposite_wait_ticks < 15U)) {
                    m->opposite_wait_ticks++;
                    out.speed_l = m->run2_entry_speed;
                    out.speed_r = m->run2_entry_speed;
                    break;
                }
                m->opposite_wait_ticks = 0U;
            }

            if (line_seen) {
                m->last_valid_pos = line_pos;
                apply_pd_mixing(m, spd, line_pos, &out);
            } else {
                /* No dead ends exist in simplified Run 2 path -> controlled braked spin-back recovery */
                m->recover_slowdown       = false;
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
            break;
        }

        case MAZE_STATE_STRAIGHT_MASK: {
            m->state_ticks++;
            float spd = run2_step_speed_ramp(m);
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
                m->junction_cooldown_ticks = RUN2_S_COOLDOWN_TICKS;
            }
            break;
        }

        case MAZE_STATE_PRE_BRAKE: {
            m->state_ticks++;
            if (m->state_ticks >= RUN2_PRE_BRAKE_TICKS) {
                start_pivot_state_run2(m, &out);
            } else if (m->state_ticks <= RUN2_PRE_REV_TICKS) {
                out.speed_l = -MAZE_TURN_PRE_REV_SPEED;
                out.speed_r = -MAZE_TURN_PRE_REV_SPEED;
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
            uint16_t min_ticks = is_back_turn ? MAZE_TURN_180_MIN_TICKS : RUN2_PIVOT_MIN_TICKS;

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

            /* Phase 2: Dead-center capture (0x18), with 6 ms brake pulse on outer-sensor touch */
            if (m->turn_left_old_line && (m->state_ticks >= min_ticks)) {
                if ((norm_mask & 0x18U) != 0U) {
                    m->state                   = MAZE_STATE_POST_BRAKE;
                    m->state_ticks             = 0U;
                    m->post_brake_target_ticks = RUN2_POST_BRAKE_TICKS;
                    m->last_valid_pos          = line_pos;
                    out.brake                  = true;
                    break;
                }

                bool edge_hit = is_left_turn ? ((norm_mask & 0x07U) != 0U) : ((norm_mask & 0xE0U) != 0U);
                if (edge_hit && !m->turn_slowdown) {
                    m->turn_slowdown          = true;
                    m->turn_brake_pulse_ticks = RUN2_PIVOT_SLOWDOWN_BRAKE_TICKS;
                }
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            if (is_back_turn) {
                float spin = m->turn_slowdown ? MAZE_TURN_CAPTURE_SPEED : MAZE_TURN_180_SPEED;
                out.speed_l =  spin;
                out.speed_r = -spin;
            } else {
                float outer = m->turn_slowdown ? m->run2_pivot_capture : m->run2_pivot_outer;
                float inner = m->run2_pivot_inner; /* 0.0f -> DRV8833 Active Short Brake lock */
                if (is_left_turn) {
                    out.speed_l = inner;
                    out.speed_r = outer;
                } else {
                    out.speed_l = outer;
                    out.speed_r = inner;
                }
            }
            break;
        }

        case MAZE_STATE_POST_BRAKE: {
            m->state_ticks++;
            out.brake = true;
            if (line_seen) {
                m->last_valid_pos = line_pos;
            }

            uint8_t target_ticks = (m->post_brake_target_ticks > 0U)
                                   ? m->post_brake_target_ticks
                                   : RUN2_POST_BRAKE_TICKS;
            if (m->state_ticks >= target_ticks) {
                reset_pid_state(&m->pid);
                if (line_seen) {
                    m->last_valid_pos = line_pos;
                } else if (fabsf(m->last_valid_pos) < 0.5f) {
                    m->last_valid_pos = (m->pending_turn == MAZE_DEC_LEFT) ? 3.5f : -3.5f;
                }
                m->smooth_pos          = m->last_valid_pos;
                m->junc_debounce       = 0U;
                m->opposite_wait_ticks = 0U;
                m->current_speed       = RUN2_EXIT_START_SPEED;
                if (m->pending_turn == MAZE_DEC_NONE) {
                    /* Coming out of mid-segment RECOVER: keep current segment & replay_idx intact */
                    m->junction_cooldown_ticks = 10U;
                } else {
                    m->junction_cooldown_ticks = RUN2_TURN_COOLDOWN_TICKS;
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
                m->turn_brake_pulse_ticks = 3U;
            }

            if (m->turn_brake_pulse_ticks > 0U) {
                m->turn_brake_pulse_ticks--;
                out.brake = true;
                break;
            }

            float spin = m->recover_slowdown ? MAZE_RECOVER_CAPTURE_SPEED : RUN2_RECOVER_SPEED;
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
        case MAZE_STATE_JUNC_CROSS:       return "J_CROSS";
        case MAZE_STATE_JUNC_CENTER:      return "J_CTR";
        case MAZE_STATE_DEAD_END_ADVANCE: return "DE_ADV";
        case MAZE_STATE_PRE_BRAKE:        return "PRE_BRK";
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
