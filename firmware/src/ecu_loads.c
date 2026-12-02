/*
 * ecu_loads.c - load shedding, reconnection and the dump resistor.
 *
 * The governor keeps speed by adding air. When the load asks for more than
 * the air supply can give, more air is not available and the only way to
 * hold the band is to carry less load. Branches are shed in reverse priority
 * (highest index first) and reconnected in priority order once there is
 * measured spare capacity for them.
 *
 * Shedding is fast and reconnecting is slow on purpose. If a reconnection
 * has to be undone shortly afterwards, the wait before the next attempt
 * doubles (up to a limit), so a load that cannot be carried is retried less
 * and less often instead of cycling its contactor.
 */
#include <math.h>

#include "ecu_private.h"

#define TICKS_SATURATED 0x7FFFFFFFu

void ecu_loads_reset(ecu_loads_t *l, const ecu_config_t *c)
{
    l->n_enabled = 0u;
    l->startup = 1u;
    l->shed_ticks = 0u;
    l->cooldown_ticks = 0u;
    l->restore_ticks = 0u;
    l->since_restore_ticks = TICKS_SATURATED;
    l->restore_hold_ticks = ecu_ms_to_ticks(c, c->restore_hold_ms);
}

uint32_t ecu_loads_step(ecu_loads_t *l, const ecu_config_t *c,
                        const ecu_governor_t *g, float rpm)
{
    const uint32_t base_hold = ecu_ms_to_ticks(c, c->restore_hold_ms);
    const uint32_t max_hold = ecu_ms_to_ticks(c, c->restore_hold_max_ms);
    const uint32_t backoff_window = ecu_ms_to_ticks(c, c->restore_backoff_window_ms);
    uint32_t hard_low = (rpm < c->shed_hard_rpm) ? 1u : 0u;
    uint32_t starved = ((g->flow_limited != 0u) && (rpm < (c->rpm_target - c->shed_err_rpm))) ? 1u : 0u;

    if (l->cooldown_ticks > 0u) {
        l->cooldown_ticks--;
    }
    if (l->since_restore_ticks < TICKS_SATURATED) {
        l->since_restore_ticks++;
    }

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
            l->restore_hold_ticks *= 2u;
            if (l->restore_hold_ticks > max_hold) {
                l->restore_hold_ticks = max_hold;
            }
        }
        l->since_restore_ticks = TICKS_SATURATED;
    }

    /* ---- reconnect ---------------------------------------------------- */
    if (l->n_enabled < (uint32_t)ECU_NUM_LOADS) {
        float spare_w = (g->torque_max_nm - g->torque_dem_nm) * rpm * ECU_RPM_TO_RADS;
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
        if ((l->since_restore_ticks >= backoff_window) && (l->restore_hold_ticks != base_hold)) {
            l->restore_hold_ticks = base_hold;
        }
    }

    return (1u << l->n_enabled) - 1u;
}

/*
 * Dump resistor duty: zero inside the normal band, rising linearly to full
 * between dump_start_rpm and dump_full_rpm. It reacts within one control
 * period, which the air path cannot, and so takes the top off a load
 * rejection while the plenum empties.
 */
float ecu_dump_duty(const ecu_config_t *c, float rpm)
{
    float span = c->dump_full_rpm - c->dump_start_rpm;

    if ((rpm <= c->dump_start_rpm) || (span <= 0.0f)) {
        return 0.0f;
    }
    return ecu_clampf((rpm - c->dump_start_rpm) / span, 0.0f, 1.0f);
}
