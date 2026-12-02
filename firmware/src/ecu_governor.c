/*
 * ecu_governor.c - speed governor.
 *
 * Cascade of two loops.
 *
 * Outer loop (speed -> torque):
 *     torque = feed-forward + PI(speed error)
 * The feed-forward is the torque the generator is taking right now
 * (kt * measured load current) plus the modelled drag, so a load step is met
 * with air before the speed has moved. The PI term only has to remove what
 * the model gets wrong.
 *
 * Torque -> plenum pressure:
 * With the nozzle choked, mass flow is proportional to plenum pressure and
 * the jet leaves at a fixed velocity, so at a given shaft speed
 *     torque = eps * r_o * k_nozzle * (v_jet - w * r_o) * p_plenum
 * and the torque demand converts to a pressure setpoint by one division.
 * Below the choking pressure (about 1.9 bar absolute) both flow and jet
 * velocity fall away and torque reaches zero while the plenum is still above
 * atmospheric, at the pressure where the jet is only as fast as the disc
 * rim. That light-load stretch is modelled as a straight line between those
 * two points, which keeps the loop gain the same at idle as at full load.
 *
 * Inner loop (pressure -> valve):
 *     valve = inverse valve map(p_set, p_supply) + PI(pressure error)
 * The inverse map does most of the work and removes the strong nonlinearity
 * of the valve (choked at low plenum pressure, nearly flat near supply
 * pressure). It also makes a sagging supply a feed-forward correction rather
 * than a disturbance.
 *
 * Both integrators stop integrating while their output is saturated in the
 * direction of the error (conditional integration anti-windup).
 */
#include <math.h>

#include "ecu_private.h"

/* Critical pressure ratio for air (gamma = 1.4). */
#define R_CRIT 0.528282f
/* R_CRIT ^ (1/3.5): value of y in zero_torque_pressure() at the choking point. */
#define R_CRIT_ROOT 0.833333f
#define FLOW_TABLE_N 17
/* sqrt(1 - R_CRIT): table abscissa at the choking point. */
#define FLOW_TABLE_S_MAX 0.686817f

/*
 * Compressible orifice flow function divided by its choked value, tabulated
 * against s = sqrt(1 - r), r = downstream/upstream absolute pressure.
 * In s the curve is close to linear near r = 1, where it has a vertical
 * tangent in r, so 17 points interpolate to better than 0.1 %.
 * tests/test_flow_table.py regenerates the table from the formula and
 * compares.
 */
static const float flow_table[FLOW_TABLE_N] = {
    0.000000f, 0.088570f, 0.176614f, 0.263599f, 0.348985f, 0.432210f,
    0.512695f, 0.589825f, 0.662950f, 0.731365f, 0.794305f, 0.850921f,
    0.900260f, 0.941235f, 0.972579f, 0.992782f, 1.000000f
};

float ecu_flow_fn_norm(float pressure_ratio)
{
    float pos;
    int idx;
    float frac;

    if (!(pressure_ratio > R_CRIT)) { /* also catches NaN */
        return 1.0f;
    }
    if (pressure_ratio >= 1.0f) {
        return 0.0f;
    }

    pos = sqrtf(1.0f - pressure_ratio) * ((float)(FLOW_TABLE_N - 1) / FLOW_TABLE_S_MAX);
    idx = (int)pos;
    if (idx >= (FLOW_TABLE_N - 1)) {
        return 1.0f;
    }
    frac = pos - (float)idx;
    return flow_table[idx] + frac * (flow_table[idx + 1] - flow_table[idx]);
}

/*
 * Plenum pressure at which the jet velocity equals the rim speed, i.e. where
 * the turbine makes no torque. From the isentropic nozzle relation,
 *     p_zero = p_atm * (1 - (u / v_jet)^2 * (g-1)/(g+1)) ^ (-g/(g-1))
 * and for air the exponent is -3.5, which needs only a square root.
 */
static float zero_torque_pressure(const ecu_config_t *c, float w)
{
    float x = (w * c->disc_radius_m) / c->jet_velocity_mps;
    float y = 1.0f - x * x * (1.0f / 6.0f);

    if (y < R_CRIT_ROOT) {
        return c->atm_pa / R_CRIT; /* rim at or beyond jet speed */
    }
    return c->atm_pa / (y * y * y * sqrtf(y));
}

void ecu_governor_reset(ecu_governor_t *g, const ecu_config_t *c)
{
    g->spd_integ_nm = 0.0f;
    g->prs_integ = 0.0f;
    g->torque_dem_nm = 0.0f;
    g->torque_ff_nm = 0.0f;
    g->torque_max_nm = 0.0f;
    g->plenum_set_pa = c->atm_pa;
    g->flow_limited = 0u;
}

float ecu_governor_step(ecu_governor_t *g, const ecu_config_t *c,
                        float rpm_setpoint, float rpm, float plenum_limit_pa,
                        float plenum_pa, float supply_pa, float load_a)
{
    const float w = rpm * ECU_RPM_TO_RADS;
    const float w_err = (rpm_setpoint - rpm) * ECU_RPM_TO_RADS;
    float slip, k_tp, p_max, t_max, t_unsat, t_dem, p_set, p_choke, t_choke;
    float mdot_req, valve_cap, x_ff, p_err, x_unsat, x;
    uint32_t sat_hi, sat_lo;

    /* --- torque per pascal at this speed ------------------------------ */
    slip = c->jet_velocity_mps - w * c->disc_radius_m;
    if (slip < 0.2f * c->jet_velocity_mps) {
        slip = 0.2f * c->jet_velocity_mps; /* keep the gain finite when far overspeed */
    }
    k_tp = c->momentum_eff * c->disc_radius_m * c->nozzle_k_kgs_per_pa * slip;

    /* --- what the air supply can deliver right now -------------------- */
    p_max = c->plenum_max_supply_frac * supply_pa;
    if (p_max > plenum_limit_pa) {
        p_max = plenum_limit_pa;
    }
    if (p_max < c->atm_pa) {
        p_max = c->atm_pa;
    }
    t_max = k_tp * p_max;

    /* --- outer loop: speed -> torque ---------------------------------- */
    g->torque_ff_nm = c->gen_kt_nm_per_a * load_a
                    + c->loss_c0_nm + c->loss_c1 * w + c->loss_c2 * w * w;

    t_unsat = g->torque_ff_nm + c->spd_kp * w_err + g->spd_integ_nm;
    t_dem = ecu_clampf(t_unsat, 0.0f, t_max);
    sat_hi = (t_unsat >= t_max) ? 1u : 0u;
    sat_lo = (t_unsat <= 0.0f) ? 1u : 0u;

    if (!((sat_hi != 0u) && (w_err > 0.0f)) && !((sat_lo != 0u) && (w_err < 0.0f))) {
        g->spd_integ_nm += c->spd_ki * w_err * c->dt_s;
    }
    g->spd_integ_nm = ecu_clampf(g->spd_integ_nm, -t_max, t_max);

    g->torque_dem_nm = t_dem;
    g->torque_max_nm = t_max;
    g->flow_limited = sat_hi;

    /* --- torque -> plenum pressure ------------------------------------ */
    p_choke = c->atm_pa / R_CRIT;
    t_choke = k_tp * p_choke;
    if (t_dem <= 0.0f) {
        p_set = c->atm_pa; /* no torque wanted: no air */
    } else if (t_dem < t_choke) {
        float p_zero = zero_torque_pressure(c, w);
        p_set = p_zero + (p_choke - p_zero) * (t_dem / t_choke);
    } else {
        p_set = t_dem / k_tp;
    }
    g->plenum_set_pa = p_set;

    /* --- inner loop: pressure -> valve -------------------------------- */
    /* Flow the nozzle passes at p_set (unchoked below about 1.9 bar)... */
    mdot_req = c->nozzle_k_kgs_per_pa * p_set * ecu_flow_fn_norm(c->atm_pa / p_set);
    /* ...over the flow the fully open valve would pass into p_set. */
    valve_cap = (supply_pa > c->atm_pa)
              ? c->valve_k_kgs_per_pa * supply_pa * ecu_flow_fn_norm(p_set / supply_pa)
              : 0.0f;
    x_ff = (valve_cap > mdot_req) ? (mdot_req / valve_cap) : ((mdot_req > 0.0f) ? 1.0f : 0.0f);

    p_err = p_set - plenum_pa;
    x_unsat = x_ff + c->prs_kp * p_err + g->prs_integ;
    x = ecu_clampf(x_unsat, 0.0f, 1.0f);

    if (!((x_unsat >= 1.0f) && (p_err > 0.0f)) && !((x_unsat <= 0.0f) && (p_err < 0.0f))) {
        g->prs_integ += c->prs_ki * p_err * c->dt_s;
    }
    g->prs_integ = ecu_clampf(g->prs_integ, -c->prs_trim_limit, c->prs_trim_limit);

    return x;
}
