/*
 * ecu_steam.c - what one open nozzle is worth, from steam chest pressure and
 *               temperature.
 *
 * Each nozzle valve is either shut or wide open, and an open nozzle runs
 * choked. Its mass flow therefore depends only on the steam in the chest:
 *
 *     mdot_1 = k_nozzle * p / sqrt(T)
 *
 * The jet leaves at a fixed fraction of the spouting velocity, the velocity
 * an ideal expansion from chest conditions to exhaust pressure would give:
 *
 *     c0    = sqrt( 2 * cp * T * (1 - (p_exhaust / p) ^ ((g-1)/g)) )
 *     v_jet = nozzle_velocity_coeff * c0
 *
 * and the torque of one nozzle at shaft speed w follows from the momentum
 * the discs take out of that jet:
 *
 *     T_1(w) = eps * r_o * mdot_1 * (v_jet - w * r_o)
 *
 * Everything the stage scheduler decides is in units of T_1, so a boiler
 * that sags or steam that cools moves the stage thresholds by itself.
 *
 * Superheated steam is treated as an ideal gas with constant gamma. That is
 * good to a few percent at the pressures a small boiler makes. Saturation
 * temperature uses the classic fit T_sat[C] = 100 * p[bar]^0.25, which is
 * within 3 K from 2 to 20 bar and needs only square roots.
 */
#include <math.h>

#include "ecu_private.h"

void ecu_steam_reset(ecu_steam_t *s)
{
    s->p_filt_pa = 0.0f;
    s->t_filt_k = 0.0f;
    s->primed = 0u;
    s->mdot1_kgs = 0.0f;
    s->v_jet_mps = 0.0f;
    s->superheat_k = 0.0f;
    s->t1_target_nm = 0.0f;
    s->drag_target_nm = 0.0f;
}

float ecu_drag_torque(const ecu_config_t *c, float w)
{
    return c->loss_c0_nm + c->loss_c1 * w + c->loss_c2 * w * w;
}

float ecu_steam_nozzle_torque(const ecu_steam_t *s, const ecu_config_t *c, float w)
{
    return c->momentum_eff * c->disc_radius_m * s->mdot1_kgs * (s->v_jet_mps - w * c->disc_radius_m);
}

void ecu_steam_update(ecu_steam_t *s, const ecu_config_t *c, float steam_pa, float steam_temp_k)
{
    const float w_target = c->rpm_target * ECU_RPM_TO_RADS;
    const float cp = c->steam_gamma * c->steam_r / (c->steam_gamma - 1.0f);
    float p, t, ratio, drop, p_bar;

    if (s->primed == 0u) {
        s->p_filt_pa = steam_pa;
        s->t_filt_k = steam_temp_k;
        s->primed = 1u;
    } else {
        s->p_filt_pa = ecu_lowpass(s->p_filt_pa, steam_pa, c->steam_filt_tau_s, c->dt_s);
        s->t_filt_k = ecu_lowpass(s->t_filt_k, steam_temp_k, c->steam_filt_tau_s, c->dt_s);
    }

    /* Keep the arithmetic defined whatever the sensors say; the range checks
     * in ecu_protect.c deal with readings that are actually wrong. */
    p = ecu_clampf(s->p_filt_pa, c->exhaust_pa, 100.0e5f);
    t = ecu_clampf(s->t_filt_k, 273.15f, 1000.0f);

    if (p < c->steam_min_pa) {
        /* Not enough pressure to count on a choked nozzle: worth nothing. */
        s->mdot1_kgs = 0.0f;
        s->v_jet_mps = 0.0f;
    } else {
        ratio = c->exhaust_pa / p;
        drop = 1.0f - powf(ratio, (c->steam_gamma - 1.0f) / c->steam_gamma);
        s->mdot1_kgs = c->nozzle_k * p / sqrtf(t);
        s->v_jet_mps = c->nozzle_velocity_coeff * sqrtf(2.0f * cp * t * drop);
    }

    /* Saturation at the higher of the raw and filtered pressure, so that a
     * rising pressure can never make steam look drier than it is. */
    p_bar = ((steam_pa > p) ? ecu_clampf(steam_pa, c->exhaust_pa, 100.0e5f) : p) * 1.0e-5f;
    s->superheat_k = t - (273.15f + 100.0f * sqrtf(sqrtf(p_bar)));

    s->t1_target_nm = ecu_steam_nozzle_torque(s, c, w_target);
    s->drag_target_nm = ecu_drag_torque(c, w_target);
}
