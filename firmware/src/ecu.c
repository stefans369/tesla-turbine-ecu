/*
 * ecu.c - controller instance, configuration defaults and the state machine.
 */
#include <string.h>

#include "ecu_private.h"

#define TACH_FAULTS (ECU_FAULT_TACH_LOSS | ECU_FAULT_TACH_NOISE | ECU_FAULT_SPEED_MISMATCH)

size_t ecu_sizeof(void) { return sizeof(struct ecu); }
size_t ecu_inputs_sizeof(void) { return sizeof(ecu_inputs_t); }
size_t ecu_outputs_sizeof(void) { return sizeof(ecu_outputs_t); }
size_t ecu_config_sizeof(void) { return sizeof(ecu_config_t); }

/*
 * Reference design: 8 aluminium discs of 150 mm diameter, one converging
 * slot nozzle, shop air at 8 bar absolute, 400 W / 48 V generator.
 * docs/design.md derives each number.
 */
void ecu_default_config(ecu_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));

    cfg->dt_s = 0.001f;

    cfg->disc_radius_m = 0.075f;
    cfg->jet_velocity_mps = 313.3f;       /* sonic at 20 C stagnation temperature  */
    cfg->momentum_eff = 0.55f;
    cfg->nozzle_k_kgs_per_pa = 5.830e-8f; /* Cd*A = 24.7 mm^2                      */
    cfg->valve_k_kgs_per_pa = 9.442e-8f;  /* Cd*A = 40 mm^2 fully open             */
    cfg->atm_pa = 101325.0f;
    cfg->loss_c0_nm = 0.002f;
    cfg->loss_c1 = 3.0e-6f;
    cfg->loss_c2 = 1.4e-9f;
    cfg->gen_kt_nm_per_a = 0.0239f;
    cfg->gen_rs_ohm = 0.25f;
    cfg->dump_r_ohm = 4.0f;

    cfg->rpm_target = 20000.0f;
    cfg->band_half_rpm = 1500.0f;

    cfg->spd_kp = 0.0044f;               /* inertia * 4 rad/s crossover            */
    cfg->spd_ki = 0.0044f;               /* integral corner at 1 rad/s             */

    cfg->prs_kp = 6.0e-7f;
    cfg->prs_ki = 1.0e-6f;               /* slow on purpose, see docs/design.md    */
    cfg->prs_trim_limit = 0.5f;
    cfg->plenum_max_pa = 7.2e5f;
    cfg->plenum_max_supply_frac = 0.90f;
    cfg->spinup_plenum_max_pa = 4.0e5f;

    cfg->rpm_filt_tau_s = 0.005f;
    cfg->prs_filt_tau_s = 0.005f;
    cfg->cur_filt_tau_s = 0.005f;

    cfg->tach_ppr = 1u;
    cfg->tach_timeout_us = 250000u;       /* below 240 rpm reads as standstill     */
    cfg->tach_max_step_rpm = 600.0f;
    cfg->tach_resync_count = 3u;
    cfg->tach_noise_limit = 40u;
    cfg->tach_decay_edges = 4u;

    cfg->overspeed_trip_rpm = 23000.0f;   /* 115 % */
    cfg->overspeed_debounce = 2u;
    cfg->tach_loss_us = 50000u;
    cfg->tach_loss_arm_rpm = 3000.0f;
    cfg->prs_sensor_min_pa = 0.5e5f;
    cfg->prs_sensor_max_pa = 12.0e5f;
    cfg->prs_sensor_ms = 20u;
    cfg->valve_stuck_err = 0.20f;
    cfg->valve_stuck_ms = 400u;
    cfg->valve_model_tau_s = 0.05f;
    cfg->underspeed_rpm = 16000.0f;
    cfg->underspeed_ms = 2000u;
    cfg->supply_low_pa = 5.0e5f;
    cfg->speed_mismatch_rpm = 2500.0f;
    cfg->speed_mismatch_ms = 200u;
    cfg->emf_overspeed_rpm = 24000.0f;    /* 120 %, behind the tachometer trip     */
    cfg->emf_overspeed_ms = 20u;

    cfg->init_ms = 100u;
    cfg->spinup_ramp_rpm_s = 1500.0f;
    cfg->start_fail_ms = 3000u;
    cfg->start_timeout_ms = 40000u;
    cfg->run_entry_tol_rpm = 400.0f;
    cfg->run_entry_ms = 500u;
    cfg->standstill_rpm = 300.0f;
    cfg->fault_blind_hold_ms = 180000u;

    cfg->dump_start_rpm = 21000.0f;
    cfg->dump_full_rpm = 22000.0f;
    cfg->shutdown_dump_duty = 1.0f;

    cfg->load_nominal_w[0] = 100.0f;
    cfg->load_nominal_w[1] = 100.0f;
    cfg->load_nominal_w[2] = 120.0f;
    cfg->load_nominal_w[3] = 80.0f;
    cfg->shed_err_rpm = 400.0f;
    cfg->shed_delay_ms = 150u;
    cfg->shed_hard_rpm = 18800.0f;
    cfg->shed_cooldown_ms = 300u;
    cfg->restore_tol_rpm = 200.0f;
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
    ecu_governor_reset(&ecu->gov, &ecu->cfg);
    ecu_loads_reset(&ecu->loads, &ecu->cfg);
    ecu_protect_reset(&ecu->prot);
    enter_state(ecu, ECU_STATE_INIT);
}

void ecu_step(ecu_t *e, const ecu_inputs_t *in, ecu_outputs_t *out)
{
    const ecu_config_t *c = &e->cfg;
    float rpm;
    /* Safe values. A state has to earn anything else. */
    float valve_cmd = 0.0f;
    float dump_duty = 0.0f;
    uint32_t trip_open = 0u;
    uint32_t load_mask = 0u;
    uint32_t warnings = 0u;

    /* ---- measurements ------------------------------------------------- */
    ecu_tach_update(&e->tach, c, in);
    rpm = e->tach.rpm_filt;

    if (e->filters_primed == 0u) {
        e->plenum_filt_pa = in->plenum_pa;
        e->load_filt_a = in->load_a;
        e->filters_primed = 1u;
    } else {
        e->plenum_filt_pa = ecu_lowpass(e->plenum_filt_pa, in->plenum_pa, c->prs_filt_tau_s, c->dt_s);
        e->load_filt_a = ecu_lowpass(e->load_filt_a, in->load_a, c->cur_filt_tau_s, c->dt_s);
    }

    /* ---- protection --------------------------------------------------- */
    e->faults |= ecu_protect_step(&e->prot, c, &e->tach, in, e->state, e->state_ticks,
                                  e->last_valve_cmd, e->last_dump_duty);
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
            ecu_governor_reset(&e->gov, c);
            e->rpm_setpoint = rpm; /* also correct for a restart while coasting */
            enter_state(e, ECU_STATE_SPINUP);
        }
        break;

    case ECU_STATE_SPINUP:
        if (in->run_request == 0u) {
            enter_state(e, ECU_STATE_SHUTDOWN);
            break;
        }
        trip_open = 1u;
        e->rpm_setpoint += c->spinup_ramp_rpm_s * c->dt_s;
        if (e->rpm_setpoint > c->rpm_target) {
            e->rpm_setpoint = c->rpm_target;
        }
        valve_cmd = ecu_governor_step(&e->gov, c, e->rpm_setpoint, rpm, c->spinup_plenum_max_pa,
                                      e->plenum_filt_pa, in->supply_pa, 0.0f);
        dump_duty = ecu_dump_duty(c, rpm);

        if ((e->rpm_setpoint >= c->rpm_target) &&
            (rpm > (c->rpm_target - c->run_entry_tol_rpm)) &&
            (rpm < (c->rpm_target + c->run_entry_tol_rpm))) {
            e->in_band_ticks++;
        } else {
            e->in_band_ticks = 0u;
        }
        if (e->in_band_ticks >= ecu_ms_to_ticks(c, c->run_entry_ms)) {
            ecu_loads_reset(&e->loads, c);
            enter_state(e, ECU_STATE_RUN);
        }
        break;

    case ECU_STATE_RUN:
        if (in->run_request == 0u) {
            enter_state(e, ECU_STATE_SHUTDOWN);
            break;
        }
        trip_open = 1u;
        e->rpm_setpoint = c->rpm_target;
        valve_cmd = ecu_governor_step(&e->gov, c, e->rpm_setpoint, rpm, c->plenum_max_pa,
                                      e->plenum_filt_pa, in->supply_pa, e->load_filt_a);
        load_mask = ecu_loads_step(&e->loads, c, &e->gov, rpm);
        dump_duty = ecu_dump_duty(c, rpm);

        if (e->gov.flow_limited != 0u) {
            warnings |= ECU_WARN_FLOW_LIMIT;
        }
        if ((e->loads.startup == 0u) && (e->loads.n_enabled < (uint32_t)ECU_NUM_LOADS)) {
            warnings |= ECU_WARN_LOAD_SHED;
        }
        break;

    case ECU_STATE_SHUTDOWN:
        e->rpm_setpoint = 0.0f;
        if (e->tach.rpm_raw < c->standstill_rpm) {
            enter_state(e, ECU_STATE_STANDBY);
        } else {
            dump_duty = c->shutdown_dump_duty;
        }
        break;

    case ECU_STATE_FAULT:
    default: {
        uint32_t blind = ((e->faults & TACH_FAULTS) != 0u) ? 1u : 0u;
        uint32_t stopped;

        e->rpm_setpoint = 0.0f;
        if (blind != 0u) {
            /* Speed is unknown: brake for the full hold time, then assume stopped. */
            stopped = (e->state_ticks >= ecu_ms_to_ticks(c, c->fault_blind_hold_ms)) ? 1u : 0u;
        } else {
            stopped = (e->tach.rpm_raw < c->standstill_rpm) ? 1u : 0u;
        }
        dump_duty = (stopped != 0u) ? 0.0f : 1.0f;

        if ((stopped != 0u) && (in->fault_reset != 0u) && (in->run_request == 0u) &&
            (in->estop == 0u)) {
            e->faults = 0u;
            ecu_tach_reset(&e->tach);
            ecu_protect_reset(&e->prot);
            e->filters_primed = 0u; /* drop anything a failed sensor left behind */
            enter_state(e, ECU_STATE_STANDBY);
        }
        break;
    }
    }

    if (e->state_ticks < 0xFFFFFFFFu) {
        e->state_ticks++;
    }

    if (in->supply_pa < c->supply_low_pa) {
        warnings |= ECU_WARN_SUPPLY_LOW;
    }
    if (dump_duty > 0.0f) {
        warnings |= ECU_WARN_DUMP_ACTIVE;
    }

    e->last_valve_cmd = valve_cmd;
    e->last_dump_duty = dump_duty;

    /* ---- outputs ------------------------------------------------------ */
    out->valve_cmd = valve_cmd;
    out->dump_duty = dump_duty;
    out->trip_valve_open = trip_open;
    out->load_enable_mask = load_mask;
    out->state = e->state;
    out->faults = e->faults;
    out->warnings = warnings;
    out->loads_enabled = (load_mask != 0u) ? e->loads.n_enabled : 0u;
    out->rpm = rpm;
    out->rpm_raw = e->tach.rpm_raw;
    out->rpm_emf = e->prot.rpm_emf;
    out->rpm_setpoint = e->rpm_setpoint;
    out->torque_demand_nm = (trip_open != 0u) ? e->gov.torque_dem_nm : 0.0f;
    out->torque_ff_nm = (trip_open != 0u) ? e->gov.torque_ff_nm : 0.0f;
    out->torque_max_nm = (trip_open != 0u) ? e->gov.torque_max_nm : 0.0f;
    out->plenum_set_pa = (trip_open != 0u) ? e->gov.plenum_set_pa : c->atm_pa;
}
