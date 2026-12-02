/*
 * ecu.c - controller instance, reference configuration and the state machine.
 */
#include <string.h>

#include "ecu_private.h"

#define SPEED_SIGNAL_FAULTS (ECU_FAULT_TACH_LOSS | ECU_FAULT_TACH_NOISE | ECU_FAULT_SPEED_MISMATCH)

size_t ecu_sizeof(void) { return sizeof(struct ecu); }
size_t ecu_inputs_sizeof(void) { return sizeof(ecu_inputs_t); }
size_t ecu_outputs_sizeof(void) { return sizeof(ecu_outputs_t); }
size_t ecu_config_sizeof(void) { return sizeof(ecu_config_t); }

/*
 * Reference design: 3 kW generator set, 24 stainless discs of 200 mm,
 * four nozzles, steam at 10 bar absolute and 200 C exhausting to atmosphere,
 * 23,000 rpm. docs/design.md derives each number and sim/sizing.py
 * recomputes them; tests/test_model_consistency.py checks the two agree.
 */
void ecu_default_config(ecu_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));

    cfg->dt_s = 0.001f;

    cfg->disc_radius_m = 0.100f;
    cfg->momentum_eff = 0.75f;
    cfg->nozzle_k = 3.0166e-7f;           /* Cd*A = 9.71 mm^2 per nozzle           */
    cfg->nozzle_velocity_coeff = 0.85f;
    cfg->steam_gamma = 1.30f;
    cfg->steam_r = 461.5f;
    cfg->exhaust_pa = 101325.0f;
    cfg->loss_c0_nm = 0.010f;
    cfg->loss_c1 = 4.0e-6f;
    cfg->loss_c2 = 9.5e-9f;
    cfg->gen_kt_nm_per_a = 0.17853f;      /* 430 V open circuit at 23,000 rpm      */
    cfg->gen_rs_ohm = 4.0f;
    cfg->ballast_r_ohm = 40.0f;           /* 4 kW at 400 V: more than the machine  */

    cfg->rpm_target = 23000.0f;
    cfg->band_half_rpm = 1000.0f;
    cfg->dither_half_rpm = 600.0f;

    cfg->economy_enable = 1u;
    cfg->reserve_frac = 0.04f;
    cfg->stage_hyst_frac = 0.08f;
    cfg->stage_down_delay_ms = 2000u;
    cfg->stage_min_dwell_ms = 1500u;
    cfg->ff_margin_units = 0.05f;
    cfg->backstop_rpm = 150.0f;
    cfg->load_filt_tau_s = 0.05f;
    cfg->spinup_stages = 2u;

    cfg->hunt_window_ms = 60000u;
    cfg->hunt_reversal_limit = 3u;
    cfg->hunt_swing_units = 0.6f;
    cfg->hunt_lockout_ms = 30000u;
    cfg->hunt_lockout_max_ms = 600000u;
    cfg->hunt_quiet_ms = 300000u;
    cfg->economy_min_period_ms = 20000u;
    cfg->economy_suspend_ms = 120000u;
    cfg->valve_ops_per_hour = 240.0f;
    cfg->valve_ops_burst = 12.0f;

    cfg->valve_overlap_max_ms = 500u;
    cfg->valve_fault_ms = 350u;

    cfg->bal_kp = 230.0f;                 /* inertia * speed * 3 rad/s crossover   */
    cfg->bal_ki = 170.0f;
    cfg->ballast_cap_offset_rpm = 150.0f;

    cfg->steam_min_pa = 4.0e5f;
    cfg->steam_max_pa = 13.0e5f;
    cfg->steam_temp_min_k = 323.15f;
    cfg->steam_temp_max_k = 673.15f;
    cfg->superheat_start_k = 5.0f;
    cfg->superheat_warn_k = 3.0f;
    cfg->steam_ready_ms = 1000u;
    cfg->steam_sensor_ms = 50u;

    cfg->rpm_filt_tau_s = 0.005f;
    cfg->steam_filt_tau_s = 0.10f;

    cfg->tach_ppr = 2u;                   /* 4-pole generator                      */
    cfg->tach_window_us = 5000u;
    cfg->tach_timeout_us = 250000u;       /* below 120 rpm reads as standstill     */
    cfg->tach_max_step_rpm = 600.0f;
    cfg->tach_resync_count = 8u;          /* 40 ms of agreement before a jump is believed */
    cfg->tach_noise_limit = 40u;
    cfg->tach_decay_edges = 8u;

    cfg->overspeed_trip_rpm = 25300.0f;   /* 110 % */
    cfg->overspeed_debounce = 2u;
    cfg->tach_loss_us = 50000u;
    cfg->tach_loss_arm_rpm = 3000.0f;
    cfg->speed_mismatch_rpm = 2500.0f;
    cfg->speed_mismatch_ms = 200u;
    cfg->emf_overspeed_rpm = 26450.0f;    /* 115 %, behind the frequency trip      */
    cfg->emf_overspeed_ms = 20u;
    cfg->underspeed_rpm = 18000.0f;
    cfg->underspeed_ms = 3000u;

    cfg->init_ms = 100u;
    cfg->start_fail_ms = 5000u;
    cfg->start_timeout_ms = 180000u;
    cfg->run_entry_tol_rpm = 300.0f;
    cfg->run_entry_ms = 500u;
    cfg->standstill_rpm = 300.0f;
    cfg->fault_blind_hold_ms = 600000u;

    cfg->load_nominal_w[0] = 750.0f;
    cfg->load_nominal_w[1] = 750.0f;
    cfg->load_nominal_w[2] = 750.0f;
    cfg->load_nominal_w[3] = 750.0f;
    cfg->shed_err_rpm = 500.0f;
    cfg->shed_delay_ms = 150u;
    cfg->shed_hard_rpm = 22050.0f;
    cfg->shed_cooldown_ms = 300u;
    cfg->restore_tol_rpm = 800.0f;
    cfg->restore_margin = 1.25f;
    cfg->restore_hold_ms = 3000u;
    cfg->restore_hold_max_ms = 48000u;
    cfg->restore_backoff_window_ms = 5000u;
    cfg->connect_interval_ms = 250u;
}

static void enter_state(ecu_t *e, ecu_state_t s)
{
    e->state = (uint32_t)s;
    e->state_ticks = 0u;
    e->in_band_ticks = 0u;
}

void ecu_init(ecu_t *ecu, const ecu_config_t *cfg)
{
    memset(ecu, 0, sizeof(*ecu));
    ecu->cfg = *cfg;
    ecu_tach_reset(&ecu->tach);
    ecu_steam_reset(&ecu->steam);
    ecu_valves_reset(&ecu->valves);
    ecu_stage_reset(&ecu->stage, &ecu->cfg, 0u);
    ecu_ballast_reset(&ecu->ballast);
    ecu_loads_reset(&ecu->loads, &ecu->cfg);
    ecu_protect_reset(&ecu->prot);
    enter_state(ecu, ECU_STATE_INIT);
}

void ecu_step(ecu_t *e, const ecu_inputs_t *in, ecu_outputs_t *out)
{
    const ecu_config_t *c = &e->cfg;
    const float w_target = c->rpm_target * ECU_RPM_TO_RADS;
    float rpm, w, load_torque_nm;
    uint32_t max_stage, steam_ready, i;
    /* Safe values. A state has to earn anything else. */
    uint32_t stages = 0u;
    uint32_t valves_enable = 0u;
    float ballast_duty = 0.0f;
    uint32_t trip_open = 0u;
    uint32_t load_mask = 0u;
    uint32_t warnings = 0u;

    /* ---- measurements ------------------------------------------------- */
    ecu_tach_update(&e->tach, c, in);
    rpm = e->tach.rpm_filt;
    w = rpm * ECU_RPM_TO_RADS;

    ecu_steam_update(&e->steam, c, in->steam_pa, in->steam_temp_k);

    if (e->filters_primed == 0u) {
        e->load_filt_a = in->load_a;
        e->filters_primed = 1u;
    } else {
        e->load_filt_a = ecu_lowpass(e->load_filt_a, in->load_a, c->rpm_filt_tau_s, c->dt_s);
    }
    /* Generator torque the load is asking for, referred to the target speed.
     * A constant-power load draws more current as speed sags; scaling by
     * speed takes that out, so the stage decision does not chase it. */
    load_torque_nm = c->gen_kt_nm_per_a * ecu_clampf(e->load_filt_a, 0.0f, 1.0e4f) * (w / w_target);

    max_stage = ecu_valves_max_stage(&e->valves);
    /* Fit to admit: enough pressure and enough superheat, on the raw and
     * the filtered readings alike, and for long enough to be believed. */
    if ((e->steam.p_filt_pa >= c->steam_min_pa) && (in->steam_pa >= c->steam_min_pa) &&
        (e->steam.superheat_k >= c->superheat_start_k)) {
        e->steam_ready_ticks = ecu_tick_up(e->steam_ready_ticks);
    } else {
        e->steam_ready_ticks = 0u;
    }
    steam_ready = (e->steam_ready_ticks >= ecu_ms_to_ticks(c, c->steam_ready_ms)) ? 1u : 0u;

    /* ---- protection --------------------------------------------------- */
    e->faults |= ecu_protect_step(&e->prot, c, &e->tach, in, e->state, e->state_ticks,
                                  e->last_ballast_duty, e->valves.stuck_open);
    if ((e->faults != 0u) && (e->state != (uint32_t)ECU_STATE_FAULT)) {
        enter_state(e, ECU_STATE_FAULT);
    }

    /* ---- state machine ------------------------------------------------ */
    switch ((ecu_state_t)e->state) {
    case ECU_STATE_INIT:
        if (e->state_ticks >= ecu_ms_to_ticks(c, c->init_ms)) {
            enter_state(e, ECU_STATE_STANDBY);
        }
        break;

    case ECU_STATE_STANDBY:
        if (in->run_request != 0u) {
            if ((steam_ready != 0u) && (max_stage > 0u)) {
                uint32_t n0 = (c->spinup_stages < max_stage) ? c->spinup_stages : max_stage;
                ecu_stage_reset(&e->stage, c, n0);
                ecu_ballast_reset(&e->ballast);
                enter_state(e, ECU_STATE_SPINUP);
            } else {
                /* Cold or wet steam, or no pressure: do not admit it. */
                warnings |= ECU_WARN_NOT_READY;
            }
        }
        break;

    case ECU_STATE_SPINUP:
        if (in->run_request == 0u) {
            enter_state(e, ECU_STATE_SHUTDOWN);
            break;
        }
        trip_open = 1u;
        valves_enable = 1u;
        stages = (e->stage.n < max_stage) ? e->stage.n : max_stage;
        /* The ballast is the only thing that stops the run-up at the target. */
        ballast_duty = ecu_ballast_step(&e->ballast, c, rpm, c->rpm_target, 0.0f, in->bus_v);

        e->in_band_ticks = (rpm > (c->rpm_target - c->run_entry_tol_rpm)) ? (e->in_band_ticks + 1u) : 0u;
        if (e->in_band_ticks >= ecu_ms_to_ticks(c, c->run_entry_ms)) {
            e->stage.n = stages;
            ecu_loads_reset(&e->loads, c);
            enter_state(e, ECU_STATE_RUN);
        }
        break;

    case ECU_STATE_RUN: {
        float setpoint_rpm, feedforward_w, spare_w;

        if (in->run_request == 0u) {
            enter_state(e, ECU_STATE_SHUTDOWN);
            break;
        }
        trip_open = 1u;
        valves_enable = 1u;

        ecu_stage_step(&e->stage, c, &e->steam, rpm, load_torque_nm, max_stage,
                       e->ballast.saturated, e->valves.opened_now);
        stages = e->stage.n;

        if (e->stage.policy == (uint32_t)ECU_POLICY_ECONOMY) {
            /* Ballast only as a ceiling just above the upper turn-round. */
            setpoint_rpm = c->rpm_target + c->dither_half_rpm + c->ballast_cap_offset_rpm;
            feedforward_w = 0.0f;
        } else {
            /* Ballast holds the target; feed forward the surplus the open
             * nozzles are expected to make over what the load is taking. */
            float n_open = (float)ecu_popcount4(in->valve_open_mask);
            float t_turbine = n_open * ecu_steam_nozzle_torque(&e->steam, c, w);
            float t_load = c->gen_kt_nm_per_a * e->load_filt_a + ecu_drag_torque(c, w);
            setpoint_rpm = c->rpm_target;
            feedforward_w = (t_turbine - t_load) * w;
        }
        ballast_duty = ecu_ballast_step(&e->ballast, c, rpm, setpoint_rpm, feedforward_w, in->bus_v);

        spare_w = ((float)max_stage - e->stage.load_units) * e->steam.t1_target_nm * w_target;
        load_mask = ecu_loads_step(&e->loads, c, e->stage.flow_limited, spare_w, rpm);

        if (e->stage.flow_limited != 0u) {
            warnings |= ECU_WARN_FLOW_LIMIT;
        }
        if ((e->loads.startup == 0u) && (e->loads.n_enabled < (uint32_t)ECU_NUM_LOADS)) {
            warnings |= ECU_WARN_LOAD_SHED;
        }
        if ((e->stage.lockout_ticks > 0u) || (e->stage.suspend_ticks > 0u)) {
            warnings |= ECU_WARN_HUNT_LOCKOUT;
        }
        if (e->stage.budget_blocked != 0u) {
            warnings |= ECU_WARN_VALVE_BUDGET;
        }
        break;
    }

    case ECU_STATE_SHUTDOWN:
        if (e->tach.rpm_raw < c->standstill_rpm) {
            enter_state(e, ECU_STATE_STANDBY);
        } else {
            ballast_duty = 1.0f;
        }
        break;

    case ECU_STATE_FAULT:
    default: {
        uint32_t blind = ((e->faults & SPEED_SIGNAL_FAULTS) != 0u) ? 1u : 0u;
        uint32_t stopped;

        if (blind != 0u) {
            /* Speed is unknown: brake for the full hold time, then assume stopped. */
            stopped = (e->state_ticks >= ecu_ms_to_ticks(c, c->fault_blind_hold_ms)) ? 1u : 0u;
        } else {
            stopped = (e->tach.rpm_raw < c->standstill_rpm) ? 1u : 0u;
        }
        ballast_duty = (stopped != 0u) ? 0.0f : 1.0f;

        if ((stopped != 0u) && (in->fault_reset != 0u) && (in->run_request == 0u) &&
            (in->estop == 0u)) {
            e->faults = 0u;
            ecu_tach_reset(&e->tach);
            ecu_protect_reset(&e->prot);
            ecu_steam_reset(&e->steam);
            e->valves.failed_closed = 0u; /* give repaired valves another chance */
            e->valves.stuck_open = 0u;
            e->filters_primed = 0u;       /* drop anything a failed sensor left behind */
            enter_state(e, ECU_STATE_STANDBY);
        }
        break;
    }
    }

    e->state_ticks = ecu_tick_up(e->state_ticks);

    /* ---- nozzle valves -------------------------------------------------- */
    ecu_valves_step(&e->valves, c, stages, in->valve_open_mask, valves_enable);

    if (e->steam.p_filt_pa < c->steam_min_pa) {
        warnings |= ECU_WARN_STEAM_LOW;
    }
    if (e->steam.superheat_k < c->superheat_warn_k) {
        warnings |= ECU_WARN_WET_STEAM;
    }
    if (e->valves.failed_closed != 0u) {
        warnings |= ECU_WARN_VALVE_DEGRADED;
    }
    if (ballast_duty > 0.0f) {
        warnings |= ECU_WARN_BALLAST;
    }

    e->last_ballast_duty = ballast_duty;

    /* ---- outputs ------------------------------------------------------ */
    out->valve_mask = e->valves.cmd_mask;
    out->ballast_duty = ballast_duty;
    out->trip_valve_open = trip_open;
    out->load_enable_mask = load_mask;
    out->state = e->state;
    out->faults = e->faults;
    out->warnings = warnings;
    out->loads_enabled = (load_mask != 0u) ? e->loads.n_enabled : 0u;
    out->stage = stages;
    out->policy = e->stage.policy;
    out->valves_available = ecu_valves_available(&e->valves);
    for (i = 0u; i < (uint32_t)ECU_NUM_VALVES; i++) {
        out->valve_ops[i] = e->valves.ops[i];
    }
    out->rpm = rpm;
    out->rpm_raw = e->tach.rpm_raw;
    out->rpm_emf = e->prot.rpm_emf;
    out->load_units = e->stage.load_units;
    out->stage_power_w = e->steam.t1_target_nm * w_target;
    out->steam_flow_kgs = (float)ecu_popcount4(in->valve_open_mask) * e->steam.mdot1_kgs;
    out->jet_velocity_mps = e->steam.v_jet_mps;
    out->superheat_k = e->steam.superheat_k;
    out->ballast_power_w = (ballast_duty > 0.0f) ? e->ballast.power_dem_w : 0.0f;
    out->valve_budget = e->stage.tokens;
    out->hunt_lockout_s = (float)e->stage.lockout_ticks * c->dt_s;
}
