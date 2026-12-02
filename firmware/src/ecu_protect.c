/*
 * ecu_protect.c - fault monitors.
 *
 * Each monitor returns a fault bit that ecu.c latches. A latched fault closes
 * both valves, drops the loads and applies the dump resistor, whatever the
 * governor wants.
 *
 * This is the software layer of overspeed protection. A rotor that can burst
 * also needs a trip that does not depend on this processor (see
 * docs/design.md, "What this does not protect against").
 */
#include <math.h>

#include "ecu_private.h"

void ecu_protect_reset(ecu_protect_t *p)
{
    p->overspeed_count = 0u;
    p->prs_sensor_ticks = 0u;
    p->valve_stuck_ticks = 0u;
    p->underspeed_ticks = 0u;
    p->mismatch_ticks = 0u;
    p->emf_overspeed_ticks = 0u;
    p->valve_model = 0.0f;
    p->rpm_emf = 0.0f;
}

uint32_t ecu_protect_step(ecu_protect_t *p, const ecu_config_t *c,
                          const ecu_tach_t *t, const ecu_inputs_t *in,
                          uint32_t state, uint32_t state_ticks,
                          float last_valve_cmd, float last_dump_duty)
{
    uint32_t faults = 0u;
    uint32_t turning = ((state == (uint32_t)ECU_STATE_SPINUP) ||
                        (state == (uint32_t)ECU_STATE_RUN)) ? 1u : 0u;
    uint32_t prs_bad;
    float emf;

    if (in->estop != 0u) {
        faults |= ECU_FAULT_ESTOP;
    }

    /* Overspeed: N consecutive accepted tachometer samples at or above the
     * trip speed. Active in every state. */
    if (t->fresh != 0u) {
        p->overspeed_count = (t->rpm_raw >= c->overspeed_trip_rpm) ? (p->overspeed_count + 1u) : 0u;
    }
    if (p->overspeed_count >= c->overspeed_debounce) {
        faults |= ECU_FAULT_OVERSPEED;
    }

    /* Tachometer silence. A rotor above the arming speed cannot stop within
     * tach_loss_us, so silence there means the signal is gone, and with it
     * both speed control and overspeed protection. */
    if (((turning != 0u) || (state == (uint32_t)ECU_STATE_SHUTDOWN)) &&
        (t->rpm_last_good > c->tach_loss_arm_rpm) && (t->edge_age_us > c->tach_loss_us)) {
        faults |= ECU_FAULT_TACH_LOSS;
    }
    if ((turning != 0u) && (t->noisy != 0u)) {
        faults |= ECU_FAULT_TACH_NOISE;
    }

    /* Second opinion on speed. A permanent-magnet generator's EMF is
     * proportional to speed, and EMF = bus voltage + source resistance *
     * total current. This catches the one tachometer failure the edge logic
     * cannot see: a signal that is clean and consistent but wrong (for
     * example every other edge missing, which reads as half speed and would
     * make the governor drive the rotor to twice the target). It is also a
     * backup overspeed trip that does not need the tachometer at all. */
    emf = in->bus_v + c->gen_rs_ohm * (in->load_a + last_dump_duty * in->bus_v / c->dump_r_ohm);
    p->rpm_emf = ecu_lowpass(p->rpm_emf, emf / (c->gen_kt_nm_per_a * ECU_RPM_TO_RADS),
                             c->rpm_filt_tau_s, c->dt_s);

    if ((turning != 0u) && (fabsf(p->rpm_emf - t->rpm_filt) > c->speed_mismatch_rpm)) {
        p->mismatch_ticks++;
    } else {
        p->mismatch_ticks = 0u;
    }
    if (p->mismatch_ticks >= ecu_ms_to_ticks(c, c->speed_mismatch_ms)) {
        faults |= ECU_FAULT_SPEED_MISMATCH;
    }

    p->emf_overspeed_ticks = (p->rpm_emf >= c->emf_overspeed_rpm) ? (p->emf_overspeed_ticks + 1u) : 0u;
    if (p->emf_overspeed_ticks >= ecu_ms_to_ticks(c, c->emf_overspeed_ms)) {
        faults |= ECU_FAULT_OVERSPEED;
    }

    /* Pressure transducers out of their electrical range (open or shorted). */
    /* Written as "inside the range" so that a NaN reading also counts as bad. */
    prs_bad = ((in->plenum_pa >= c->prs_sensor_min_pa) && (in->plenum_pa <= c->prs_sensor_max_pa) &&
               (in->supply_pa >= c->prs_sensor_min_pa) && (in->supply_pa <= c->prs_sensor_max_pa)) ? 0u : 1u;
    p->prs_sensor_ticks = (prs_bad != 0u) ? (p->prs_sensor_ticks + 1u) : 0u;
    if (p->prs_sensor_ticks >= ecu_ms_to_ticks(c, c->prs_sensor_ms)) {
        faults |= ECU_FAULT_PRESSURE_SENSOR;
    }

    /* Control valve not following its command. The command is passed through
     * a model of the valve's own lag first, so a fast move is not a fault. */
    p->valve_model = ecu_lowpass(p->valve_model, last_valve_cmd, c->valve_model_tau_s, c->dt_s);
    if ((turning != 0u) && (fabsf(p->valve_model - in->valve_fb) > c->valve_stuck_err)) {
        p->valve_stuck_ticks++;
    } else {
        p->valve_stuck_ticks = 0u;
    }
    if (p->valve_stuck_ticks >= ecu_ms_to_ticks(c, c->valve_stuck_ms)) {
        faults |= ECU_FAULT_VALVE_STUCK;
    }

    /* Start supervision. */
    if (state == (uint32_t)ECU_STATE_SPINUP) {
        if ((state_ticks >= ecu_ms_to_ticks(c, c->start_fail_ms)) &&
            (t->rpm_last_good < c->standstill_rpm)) {
            faults |= ECU_FAULT_START_FAIL;
        }
        if (state_ticks >= ecu_ms_to_ticks(c, c->start_timeout_ms)) {
            faults |= ECU_FAULT_START_TIMEOUT;
        }
    }

    /* Sustained underspeed in RUN: the supply has collapsed and shedding
     * every load did not help. */
    if ((state == (uint32_t)ECU_STATE_RUN) && (t->rpm_filt < c->underspeed_rpm)) {
        p->underspeed_ticks++;
    } else {
        p->underspeed_ticks = 0u;
    }
    if (p->underspeed_ticks >= ecu_ms_to_ticks(c, c->underspeed_ms)) {
        faults |= ECU_FAULT_UNDERSPEED;
    }

    return faults;
}
