/*
 * ecu_tach.c - shaft speed from tachometer edges.
 *
 * The interrupt side only counts edges and stamps the latest one. Each
 * control period this module turns "edges since last time" and "time between
 * the first and last of them" into rpm. Measuring edge to edge rather than
 * counting edges per period gives a resolution set by the timer (1 us), not
 * by the control rate.
 *
 * Three things make the number safe to control and trip on:
 *   - A sample that jumps further than the rotor physically can is treated as
 *     an outlier (a false or missed edge) and ignored. Only when several
 *     outliers in a row agree with each other is the new level believed.
 *     False edges give scattered values and never agree; a signal that comes
 *     back after a dropout does.
 *   - While no edge arrives, the reported speed is capped by the speed at
 *     which tach_decay_edges edges would already have arrived, so a stalling
 *     rotor reads as slowing down rather than holding its last value, while
 *     one or two missed edges change nothing.
 *   - After the standstill timeout the next edge is only a reference; a
 *     period that spans a stop is never converted to a speed.
 */
#include <math.h>

#include "ecu_private.h"

void ecu_tach_reset(ecu_tach_t *t)
{
    t->have_ref = 0u;
    t->prev_count = 0u;
    t->prev_edge_us = 0u;
    t->edge_age_us = 0u;
    t->fresh = 0u;
    t->cand_count = 0u;
    t->cand_rpm = 0.0f;
    t->outliers_window = 0u;
    t->window_ticks = 0u;
    t->noisy = 0u;
    t->rpm_raw = 0.0f;
    t->rpm_last_good = 0.0f;
    t->rpm_filt = 0.0f;
}

void ecu_tach_update(ecu_tach_t *t, const ecu_config_t *c, const ecu_inputs_t *in)
{
    const float rpm_us = 60.0e6f / (float)c->tach_ppr; /* rpm * period_us for one edge */
    uint32_t dcount = in->tach_edge_count - t->prev_count; /* wraps correctly */

    t->fresh = 0u;

    if (dcount != 0u) {
        uint32_t dt_us = in->tach_last_edge_us - t->prev_edge_us;
        uint32_t usable = t->have_ref;

        t->prev_count = in->tach_edge_count;
        t->prev_edge_us = in->tach_last_edge_us;
        t->have_ref = 1u;

        if ((usable != 0u) && (dt_us != 0u)) {
            float rpm = rpm_us * (float)dcount / (float)dt_us;
            uint32_t accept = 1u;

            if (fabsf(rpm - t->rpm_raw) > c->tach_max_step_rpm) {
                if ((t->cand_count > 0u) && (fabsf(rpm - t->cand_rpm) <= c->tach_max_step_rpm)) {
                    t->cand_count++;
                } else {
                    t->cand_count = 1u;
                }
                t->cand_rpm = rpm;
                if (t->cand_count < c->tach_resync_count) {
                    t->outliers_window++;
                    accept = 0u;
                }
            }
            if (accept != 0u) {
                t->rpm_raw = rpm;
                t->rpm_last_good = rpm;
                t->cand_count = 0u;
                t->fresh = 1u;
            }
        }
    }

    t->edge_age_us = in->now_us - t->prev_edge_us;

    if (dcount == 0u) {
        if ((t->have_ref == 0u) || (t->edge_age_us > c->tach_timeout_us)) {
            /* Standstill: forget the reference so the next edge only re-arms. */
            t->rpm_raw = 0.0f;
            t->rpm_last_good = 0.0f;
            t->have_ref = 0u;
            t->cand_count = 0u;
        } else if (t->edge_age_us != 0u) {
            float ceiling = rpm_us * (float)c->tach_decay_edges / (float)t->edge_age_us;
            if (t->rpm_raw > ceiling) {
                t->rpm_raw = ceiling;
            }
        }
    }

    /* Outlier rate over a one second window. */
    t->window_ticks++;
    if (t->window_ticks >= ecu_ms_to_ticks(c, 1000u)) {
        t->noisy = (t->outliers_window > c->tach_noise_limit) ? 1u : 0u;
        t->outliers_window = 0u;
        t->window_ticks = 0u;
    }

    t->rpm_filt = ecu_lowpass(t->rpm_filt, t->rpm_raw, c->rpm_filt_tau_s, c->dt_s);
}
