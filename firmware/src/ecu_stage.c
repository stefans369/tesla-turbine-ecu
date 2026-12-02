/*
 * ecu_stage.c - how many nozzles should be open.
 *
 * The valves are on/off and an open nozzle is choked, so the turbine can
 * only make torque in whole steps. The load is not in whole steps. This
 * module measures the shaft load in units of one nozzle (a load of 1.4 needs
 * more than one nozzle and less than two) and decides what to do about the
 * fraction.
 *
 * There are exactly two honest answers, and both are implemented:
 *
 *   HOLD     Open the next whole number of nozzles and leave them open. The
 *            turbine makes more than the load wants and the ballast resistor
 *            burns the difference. Speed is held at the target and no valve
 *            moves while the load is steady. The cost is steam.
 *
 *   ECONOMY  Open and close the marginal nozzle so that the average flow
 *            matches the load. With one nozzle too few the rotor slows on
 *            its own inertia; with one too many it speeds up again. Speed
 *            saws slowly between two limits inside the band and nothing is
 *            burnt in the ballast. The cost is valve operations.
 *
 * "Hunting" is what happens when a controller tries to do the second while
 * believing it is doing the first: it chases a speed it cannot hold and
 * toggles as fast as its own lag allows. The defences here are:
 *
 *   - Stage decisions in HOLD are made on measured load, not on speed, so
 *     the controller is not reacting to the consequences of its own valves.
 *   - Stepping up is immediate (a turbine short of torque can stall);
 *     stepping down needs the lower stage to be enough by a margin, for a
 *     time. Up and down thresholds differ, so a load sitting on a boundary
 *     does not toggle.
 *   - Direction reversals are counted. Too many in a window (a load that
 *     really is cycling across a boundary) locks out stepping down, and the
 *     lockout doubles each time it has to be used again.
 *   - ECONOMY pulsing turns round on speed limits a fixed distance apart, so
 *     its period is set by rotor inertia and cannot be faster than the rotor
 *     allows. If pulses do come round too quickly, economy is suspended.
 *   - Every valve opening is paid for from a budget that refills at a fixed
 *     rate. A discretionary pulse that the budget cannot cover is not made;
 *     the ballast takes the surplus until the budget recovers.
 */
#include <math.h>

#include "ecu_private.h"

/* Valve openings in one complete pulse between n_low and n_low + 1 nozzles.
 * 0<->1 and 1<->2 move one valve. 2<->3 moves three: LEFT and RIGHT open on
 * the way up and TOP reopens on the way back. */
static float pulse_cost(uint32_t n_low)
{
    return (n_low >= 2u) ? 3.0f : 1.0f;
}

static uint32_t clamp_stage(float x, uint32_t max_stage)
{
    if (!(x > 0.0f)) {
        return 0u;
    }
    if (x >= (float)max_stage) {
        return max_stage;
    }
    return (uint32_t)x;
}

void ecu_stage_reset(ecu_stage_t *st, const ecu_config_t *c, uint32_t initial_stage)
{
    st->n = initial_stage;
    st->policy = (uint32_t)ECU_POLICY_HOLD;
    st->dwell_ticks = 0u;
    st->down_ticks = 0u;
    st->last_dir = 0;
    st->reversals = 0u;
    st->window_ticks = 0u;
    st->lockout_ticks = 0u;
    st->lockout_len_ticks = ecu_ms_to_ticks(c, c->hunt_lockout_ms);
    st->quiet_ticks = 0u;
    st->since_up_ticks = ECU_TICKS_SATURATED;
    st->fast_pulses = 0u;
    st->suspend_ticks = 0u;
    st->flow_limited = 0u;
    st->budget_blocked = 0u;
    st->tokens = c->valve_ops_burst;
    st->load_units = 0.0f;
    st->load_at_change = 0.0f;
}

void ecu_stage_step(ecu_stage_t *st, const ecu_config_t *c, const ecu_steam_t *steam,
                    float rpm, float load_torque_nm, uint32_t max_stage,
                    uint32_t ballast_saturated, uint32_t valve_openings)
{
    const float t1 = steam->t1_target_nm;
    const float lo_rpm = c->rpm_target - c->dither_half_rpm;
    const float hi_rpm = c->rpm_target + c->dither_half_rpm;
    /* Past these the model is evidently wrong and speed alone decides. They
     * sit between the turn-round speeds and the edges of the band, so they
     * act before load shedding or the ballast ceiling has to. */
    const float backstop_lo = lo_rpm - c->backstop_rpm;
    const float backstop_hi = hi_rpm + c->backstop_rpm;
    uint32_t n = st->n;
    uint32_t dwell_ok, settled;
    int32_t dir = 0;
    float s_raw, s;

    /* ---- shaft load in units of one nozzle ----------------------------- */
    s_raw = (t1 > 1.0e-4f) ? ((load_torque_nm + steam->drag_target_nm) / t1)
                           : ((float)ECU_NUM_VALVES + 1.0f);
    st->load_units = ecu_lowpass(st->load_units, s_raw, c->load_filt_tau_s, c->dt_s);
    s = st->load_units;
    /* A load step takes a few filter time constants to arrive. Jumping
     * stages on the way there would open valves that are closed again a
     * moment later, so HOLD waits for the estimate to settle before it
     * jumps. The rotor's inertia makes a tenth of a second irrelevant. */
    settled = (fabsf(s_raw - s) < (2.0f * c->ff_margin_units)) ? 1u : 0u;

    /* ---- valve operation budget ---------------------------------------- */
    st->tokens -= (float)valve_openings;
    st->tokens += c->valve_ops_per_hour * (c->dt_s / 3600.0f);
    st->tokens = ecu_clampf(st->tokens, 0.0f, c->valve_ops_burst);
    st->budget_blocked = 0u;

    /* ---- timers --------------------------------------------------------- */
    st->dwell_ticks = ecu_tick_up(st->dwell_ticks);
    st->since_up_ticks = ecu_tick_up(st->since_up_ticks);
    st->quiet_ticks = ecu_tick_up(st->quiet_ticks);
    if (st->lockout_ticks > 0u) {
        st->lockout_ticks--;
    }
    if (st->suspend_ticks > 0u) {
        st->suspend_ticks--;
    }
    st->window_ticks++;
    if (st->window_ticks >= ecu_ms_to_ticks(c, c->hunt_window_ms)) {
        st->window_ticks = 0u;
        st->reversals = 0u;
    }
    if (st->quiet_ticks >= ecu_ms_to_ticks(c, c->hunt_quiet_ms)) {
        st->lockout_len_ticks = ecu_ms_to_ticks(c, c->hunt_lockout_ms);
    }
    dwell_ok = (st->dwell_ticks >= ecu_ms_to_ticks(c, c->stage_min_dwell_ms)) ? 1u : 0u;

    st->policy = ((c->economy_enable != 0u) && (st->suspend_ticks == 0u) && (st->lockout_ticks == 0u))
               ? (uint32_t)ECU_POLICY_ECONOMY : (uint32_t)ECU_POLICY_HOLD;

    /* A valve was lost: the stage it belonged to no longer exists. */
    if (n > max_stage) {
        n = max_stage;
        dir = -1;
    }

    if (st->policy == (uint32_t)ECU_POLICY_ECONOMY) {
        /* The load lies between n_lo and n_hi nozzles, and pulsing alternates
         * between those two. The valves move only when the rotor reaches a
         * turn-round speed. Nothing the load does in between moves a valve,
         * so the time between operations is set by rotor inertia and cannot
         * be shortened by a load that flickers across a stage boundary. */
        uint32_t n_lo = clamp_stage(floorf(s), max_stage);
        uint32_t n_hi = clamp_stage(ceilf(s), max_stage);

        if (dir != 0) {
            /* already changed */
        } else if ((rpm <= lo_rpm) && (n < max_stage) &&
                   (((float)n < s) || ((rpm <= backstop_lo) && (dwell_ok != 0u)))) {
            /* Bottom of the saw: open enough nozzles to carry the load. The
             * second condition is the backstop for when the model says this
             * stage is enough and the speed says otherwise. */
            n = (n_hi > n) ? n_hi : (n + 1u);
            dir = 1;
            if (st->since_up_ticks < ecu_ms_to_ticks(c, c->economy_min_period_ms)) {
                st->fast_pulses++;
            } else {
                st->fast_pulses = 0u;
            }
            st->since_up_ticks = 0u;
            if (st->fast_pulses >= 2u) {
                st->suspend_ticks = ecu_ms_to_ticks(c, c->economy_suspend_ms);
                st->fast_pulses = 0u;
            }
        } else if ((rpm >= hi_rpm) && (n > 0u) && (dwell_ok != 0u) &&
                   (((float)n > s) || (rpm >= backstop_hi))) {
            /* Top of the saw: drop to the stage just below the load, if the
             * pulse this starts can be paid for. */
            uint32_t n_new = (n_lo < n) ? n_lo : (n - 1u);
            if (st->tokens >= pulse_cost(n_new)) {
                n = n_new;
                dir = -1;
            } else {
                st->budget_blocked = 1u;
            }
        } else {
            /* between the turn-round speeds: leave the valves alone */
        }
    } else {
        /* HOLD: the smallest stage that carries the load with reserve. */
        uint32_t n_req = clamp_stage(ceilf(s / (1.0f - c->reserve_frac)), max_stage);
        float down_level = ((float)n - 1.0f) * (1.0f - c->reserve_frac - c->stage_hyst_frac);

        if (dir != 0) {
            /* already changed */
        } else if ((n < n_req) && (settled != 0u)) {
            n = n_req;
            dir = 1;
        } else if ((n > (n_req + 1u)) && (settled != 0u)) {
            /* More than a whole nozzle of surplus (load rejection): shed it
             * now. The last step down still goes through the slow path. */
            n = n_req + 1u;
            dir = -1;
        } else if ((n > 0u) && (s < down_level)) {
            st->down_ticks = ecu_tick_up(st->down_ticks);
            if ((st->down_ticks >= ecu_ms_to_ticks(c, c->stage_down_delay_ms)) &&
                (dwell_ok != 0u) && (st->lockout_ticks == 0u)) {
                n--;
                dir = -1;
            }
        } else {
            st->down_ticks = 0u;
        }

        /* Speed backstops, for when the model and the machine disagree. */
        if ((dir == 0) && (dwell_ok != 0u)) {
            if ((rpm <= backstop_lo) && (n < max_stage)) {
                n++;
                dir = 1;
            } else if ((rpm >= backstop_hi) && (ballast_saturated != 0u) && (n > 0u)) {
                n--;
                dir = -1;
            } else {
                /* nothing to do */
            }
        }
    }

    if ((dir != 0) && (n != st->n)) {
        /* A reversal is hunting only if the load has hardly moved since the
         * previous change. Following a load that really went up and came
         * back down is the scheduler doing its job. */
        if ((st->policy == (uint32_t)ECU_POLICY_HOLD) && (st->last_dir != 0) && (dir != st->last_dir) &&
            (fabsf(s - st->load_at_change) < c->hunt_swing_units)) {
            st->reversals++;
            st->quiet_ticks = 0u;
            if (st->reversals >= c->hunt_reversal_limit) {
                /* Hunting: stop stepping down for a while, longer each time. */
                uint32_t max_len = ecu_ms_to_ticks(c, c->hunt_lockout_max_ms);
                st->lockout_ticks = st->lockout_len_ticks;
                st->lockout_len_ticks = (st->lockout_len_ticks > (max_len / 2u))
                                      ? max_len : (st->lockout_len_ticks * 2u);
                st->reversals = 0u;
                st->window_ticks = 0u;
            }
        }
        st->last_dir = dir;
        st->load_at_change = s;
        st->dwell_ticks = 0u;
        st->down_ticks = 0u;
        st->n = n;
    }

    st->flow_limited = ((st->n >= max_stage) && (s > (float)max_stage)) ? 1u : 0u;
}
