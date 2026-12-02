/*
 * ecu_loads.c - the ballast resistor (fine speed trim) and load shedding.
 *
 * Ballast. On/off valves give torque in steps; the ballast resistor on the
 * DC bus gives the part in between. It is a PWM-switched resistor that the
 * ECU can load the generator with in one control period, far faster than any
 * valve. It has three jobs:
 *   - in HOLD, absorb the surplus of the stage in use, holding speed at the
 *     target (PI on speed, with the expected surplus fed forward);
 *   - in ECONOMY, do nothing unless speed climbs past the upper turn-round
 *     point, where it acts as a ceiling;
 *   - in every state, catch a load rejection while the valves are still
 *     closing, and brake the rotor after a trip.
 *
 * Because the nozzles are choked, the steam a stage uses does not depend on
 * what the ballast does. Burning the surplus costs nothing extra; the steam
 * was already spent when the stage was chosen.
 *
 * Load shedding. When every available nozzle is open and the load still asks
 * for more, the only way to hold the band is to carry less. Branches are
 * shed in reverse priority and reconnected in priority order once there is
 * measured spare capacity, with a back-off so that a branch that cannot be
 * carried is retried less and less often.
 */
#include <math.h>

#include "ecu_private.h"

void ecu_ballast_reset(ecu_ballast_t *b)
{
    b->integ_w = 0.0f;
    b->power_dem_w = 0.0f;
    b->saturated = 0u;
}

float ecu_ballast_step(ecu_ballast_t *b, const ecu_config_t *c, float rpm, float rpm_setpoint,
                       float feedforward_w, float bus_v)
{
    const float w_err = (rpm - rpm_setpoint) * ECU_RPM_TO_RADS; /* positive: too fast */
    float p_max, unsat, p;

    if (!(bus_v > 20.0f)) {
        /* No bus to speak of: the resistor cannot take power either way. */
        b->power_dem_w = 0.0f;
        b->saturated = 0u;
        return (w_err > 0.0f) ? 1.0f : 0.0f;
    }

    p_max = bus_v * bus_v / c->ballast_r_ohm;
    unsat = feedforward_w + c->bal_kp * w_err + b->integ_w;
    p = ecu_clampf(unsat, 0.0f, p_max);

    if (!((unsat >= p_max) && (w_err > 0.0f)) && !((unsat <= 0.0f) && (w_err < 0.0f))) {
        b->integ_w += c->bal_ki * w_err * c->dt_s;
    }
    b->integ_w = ecu_clampf(b->integ_w, -p_max, p_max);

    b->power_dem_w = p;
    b->saturated = (unsat >= p_max) ? 1u : 0u;
    return p / p_max;
}

void ecu_loads_reset(ecu_loads_t *l, const ecu_config_t *c)
{
    l->n_enabled = 0u;
    l->startup = 1u;
    l->shed_ticks = 0u;
    l->cooldown_ticks = 0u;
    l->restore_ticks = 0u;
    l->since_restore_ticks = ECU_TICKS_SATURATED;
    l->restore_hold_ticks = ecu_ms_to_ticks(c, c->restore_hold_ms);
}

uint32_t ecu_loads_step(ecu_loads_t *l, const ecu_config_t *c, uint32_t flow_limited,
                        float spare_w, float rpm)
{
    const uint32_t base_hold = ecu_ms_to_ticks(c, c->restore_hold_ms);
    const uint32_t max_hold = ecu_ms_to_ticks(c, c->restore_hold_max_ms);
    const uint32_t backoff_window = ecu_ms_to_ticks(c, c->restore_backoff_window_ms);
    uint32_t hard_low = (rpm < c->shed_hard_rpm) ? 1u : 0u;
    uint32_t starved = ((flow_limited != 0u) && (rpm < (c->rpm_target - c->shed_err_rpm))) ? 1u : 0u;

    if (l->cooldown_ticks > 0u) {
        l->cooldown_ticks--;
    }
    l->since_restore_ticks = ecu_tick_up(l->since_restore_ticks);

    /* ---- shed --------------------------------------------------------- */
    l->shed_ticks = (starved != 0u) ? (l->shed_ticks + 1u) : 0u;

    if ((l->n_enabled > 0u) && (l->cooldown_ticks == 0u) &&
        ((hard_low != 0u) || (l->shed_ticks >= ecu_ms_to_ticks(c, c->shed_delay_ms)))) {
        l->n_enabled--;
        l->cooldown_ticks = ecu_ms_to_ticks(c, c->shed_cooldown_ms);
        l->shed_ticks = 0u;
        l->restore_ticks = 0u;
        l->startup = 0u;
        if (l->since_restore_ticks < backoff_window) {
            /* The last reconnection did not hold: wait longer next time. */
            l->restore_hold_ticks = (l->restore_hold_ticks > (max_hold / 2u))
                                  ? max_hold : (l->restore_hold_ticks * 2u);
        }
        l->since_restore_ticks = ECU_TICKS_SATURATED;
    }

    /* ---- reconnect ---------------------------------------------------- */
    if (l->n_enabled < (uint32_t)ECU_NUM_LOADS) {
        float need_w = c->load_nominal_w[l->n_enabled] * c->restore_margin;
        uint32_t hold = (l->startup != 0u) ? ecu_ms_to_ticks(c, c->connect_interval_ms)
                                           : l->restore_hold_ticks;
        uint32_t ok = ((fabsf(rpm - c->rpm_target) < c->restore_tol_rpm) &&
                       (spare_w > need_w) && (l->cooldown_ticks == 0u)) ? 1u : 0u;

        l->restore_ticks = (ok != 0u) ? (l->restore_ticks + 1u) : 0u;
        if (l->restore_ticks >= hold) {
            l->n_enabled++;
            l->restore_ticks = 0u;
            if (l->startup == 0u) {
                l->since_restore_ticks = 0u;
            }
        }
    } else {
        l->startup = 0u;
        l->restore_ticks = 0u;
        /* Everything connected and holding: forget earlier back-off. */
        if (l->since_restore_ticks >= backoff_window) {
            l->restore_hold_ticks = base_hold;
        }
    }

    return (1u << l->n_enabled) - 1u;
}
