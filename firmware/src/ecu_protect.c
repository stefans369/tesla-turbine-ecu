/*
 * ecu_protect.c - fault monitors.
 *
 * Each monitor returns a fault bit that ecu.c latches. A latched fault closes
 * the main stop valve and every nozzle valve, drops the loads and applies
 * the ballast resistor at full duty, whatever the scheduler wants.
 *
 * Overspeed matters more on this machine than on most. The discs are run as
 * fast as their material sensibly allows, because that is where the turbine
 * is efficient, and an unloaded rotor with a nozzle open accelerates toward
 * a speed the discs would not survive. This file is the software layer of
 * that protection. A rotor that can burst also needs a trip that does not
 * depend on this processor (see docs/design.md, "What this does not protect
 * against").
 */
#include <math.h>

#include "ecu_private.h"

void ecu_protect_reset(ecu_protect_t *p)
{
    p->overspeed_count = 0u;
    p->steam_sensor_ticks = 0u;
    p->overpressure_ticks = 0u;
    p->underspeed_ticks = 0u;
    p->mismatch_ticks = 0u;
    p->emf_overspeed_ticks = 0u;
    p->rpm_emf = 0.0f;
}

uint32_t ecu_protect_step(ecu_protect_t *p, const ecu_config_t *c,
                          const ecu_tach_t *t, const ecu_inputs_t *in,
                          uint32_t state, uint32_t state_ticks,
                          float last_ballast_duty, uint32_t valves_stuck_open)
{
    uint32_t faults = 0u;
    uint32_t turning = ((state == (uint32_t)ECU_STATE_SPINUP) ||
                        (state == (uint32_t)ECU_STATE_RUN)) ? 1u : 0u;
    uint32_t steam_bad;
    float emf;

    if (in->estop != 0u) {
        faults |= ECU_FAULT_ESTOP;
    }

    /* Overspeed: N consecutive accepted speed samples at or above the trip
     * speed. Active in every state. */
    if (t->fresh != 0u) {
        p->overspeed_count = (t->rpm_raw >= c->overspeed_trip_rpm) ? (p->overspeed_count + 1u) : 0u;
    }
    if (p->overspeed_count >= c->overspeed_debounce) {
        faults |= ECU_FAULT_OVERSPEED;
    }

    /* Speed signal silent. A rotor above the arming speed cannot stop within
     * tach_loss_us, so silence there means the signal is gone, and with it
     * both speed control and overspeed protection. */
    if (((turning != 0u) || (state == (uint32_t)ECU_STATE_SHUTDOWN)) &&
        (t->rpm_last_good > c->tach_loss_arm_rpm) && (t->edge_age_us > c->tach_loss_us)) {
        faults |= ECU_FAULT_TACH_LOSS;
    }
    if ((turning != 0u) && (t->noisy != 0u)) {
        faults |= ECU_FAULT_TACH_NOISE;
    }

    /* Second opinion on speed. Speed is measured from the generator's
     * frequency; the generator's voltage is an independent measure of the
     * same thing, because a permanent-magnet machine's EMF is proportional
     * to speed and EMF = bus voltage + source resistance * total current.
     * This catches the one failure the edge logic cannot see: a frequency
     * signal that is clean and consistent but wrong (a detector that fires
     * on every other crossing reads half speed, and the scheduler would then
     * pile on nozzles). It is also a backup overspeed trip that needs no
     * frequency signal at all. */
    emf = in->bus_v + c->gen_rs_ohm * (in->load_a + last_ballast_duty * in->bus_v / c->ballast_r_ohm);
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

    /* Steam transducers outside their plausible range (open, shorted, NaN).
     * Written as "inside the range" so that a NaN reading also counts as bad. */
    steam_bad = ((in->steam_pa >= 0.5e5f) && (in->steam_pa <= 40.0e5f) &&
                 (in->steam_temp_k >= c->steam_temp_min_k) &&
                 (in->steam_temp_k <= c->steam_temp_max_k)) ? 0u : 1u;
    p->steam_sensor_ticks = (steam_bad != 0u) ? (p->steam_sensor_ticks + 1u) : 0u;
    if (p->steam_sensor_ticks >= ecu_ms_to_ticks(c, c->steam_sensor_ms)) {
        faults |= ECU_FAULT_STEAM_SENSOR;
    }

    /* Chest pressure above what the housing and valves are rated for. */
    p->overpressure_ticks = (in->steam_pa > c->steam_max_pa) ? (p->overpressure_ticks + 1u) : 0u;
    if (p->overpressure_ticks >= ecu_ms_to_ticks(c, c->steam_sensor_ms)) {
        faults |= ECU_FAULT_STEAM_OVERPRESSURE;
    }

    /* A nozzle valve that will not close. */
    if (valves_stuck_open != 0u) {
        faults |= ECU_FAULT_VALVE_STUCK_OPEN;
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

    /* Sustained underspeed in RUN: the steam supply has collapsed and
     * shedding every load did not help. */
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
