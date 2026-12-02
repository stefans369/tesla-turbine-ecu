/*
 * ecu_private.h - controller state and internal module interfaces.
 */
#ifndef ECU_PRIVATE_H
#define ECU_PRIVATE_H

#include "ecu.h"

#define ECU_RPM_TO_RADS 0.104719755f /* 2*pi/60 */

/* ---- tachometer ------------------------------------------------------- */
typedef struct {
    uint32_t have_ref;        /* a reference edge has been taken              */
    uint32_t prev_count;
    uint32_t prev_edge_us;
    uint32_t edge_age_us;     /* time since the latest edge                   */
    uint32_t fresh;           /* a measurement was accepted this step         */
    uint32_t cand_count;      /* consecutive rejected samples that agree      */
    float cand_rpm;           /* the level they agree on                      */
    uint32_t outliers_window; /* rejected measurements in the current second  */
    uint32_t window_ticks;
    uint32_t noisy;           /* outlier rate exceeded the limit              */
    float rpm_raw;            /* last accepted value, decayed while no edges  */
    float rpm_last_good;      /* last accepted value, no decay                */
    float rpm_filt;
} ecu_tach_t;

void ecu_tach_reset(ecu_tach_t *t);
void ecu_tach_update(ecu_tach_t *t, const ecu_config_t *c, const ecu_inputs_t *in);

/* ---- governor --------------------------------------------------------- */
typedef struct {
    float spd_integ_nm;
    float prs_integ;
    float torque_dem_nm;
    float torque_ff_nm;
    float torque_max_nm;
    float plenum_set_pa;
    uint32_t flow_limited;    /* demand is clamped at the available torque    */
} ecu_governor_t;

void ecu_governor_reset(ecu_governor_t *g, const ecu_config_t *c);
float ecu_governor_step(ecu_governor_t *g, const ecu_config_t *c,
                        float rpm_setpoint, float rpm, float plenum_limit_pa,
                        float plenum_pa, float supply_pa, float load_a);
float ecu_flow_fn_norm(float pressure_ratio);

/* ---- load management -------------------------------------------------- */
typedef struct {
    uint32_t n_enabled;       /* branches 0..n_enabled-1 are connected        */
    uint32_t startup;         /* first connection sequence still in progress  */
    uint32_t shed_ticks;
    uint32_t cooldown_ticks;
    uint32_t restore_ticks;
    uint32_t since_restore_ticks;
    uint32_t restore_hold_ticks;
} ecu_loads_t;

void ecu_loads_reset(ecu_loads_t *l, const ecu_config_t *c);
uint32_t ecu_loads_step(ecu_loads_t *l, const ecu_config_t *c,
                        const ecu_governor_t *g, float rpm);
float ecu_dump_duty(const ecu_config_t *c, float rpm);

/* ---- protection ------------------------------------------------------- */
typedef struct {
    uint32_t overspeed_count;
    uint32_t prs_sensor_ticks;
    uint32_t valve_stuck_ticks;
    uint32_t underspeed_ticks;
    uint32_t mismatch_ticks;
    uint32_t emf_overspeed_ticks;
    float valve_model;        /* where the valve should be by now             */
    float rpm_emf;            /* speed inferred from generator voltage        */
} ecu_protect_t;

void ecu_protect_reset(ecu_protect_t *p);
uint32_t ecu_protect_step(ecu_protect_t *p, const ecu_config_t *c,
                          const ecu_tach_t *t, const ecu_inputs_t *in,
                          uint32_t state, uint32_t state_ticks,
                          float last_valve_cmd, float last_dump_duty);

/* ---- controller instance ---------------------------------------------- */
struct ecu {
    ecu_config_t cfg;
    ecu_tach_t tach;
    ecu_governor_t gov;
    ecu_loads_t loads;
    ecu_protect_t prot;
    uint32_t state;
    uint32_t state_ticks;     /* control periods spent in the current state   */
    uint32_t faults;
    uint32_t in_band_ticks;
    float rpm_setpoint;
    float plenum_filt_pa;
    float load_filt_a;
    float last_valve_cmd;
    float last_dump_duty;
    uint32_t filters_primed;
};

/* Shared helpers */
static inline uint32_t ecu_ms_to_ticks(const ecu_config_t *c, uint32_t ms)
{
    return (uint32_t)(((float)ms * 0.001f / c->dt_s) + 0.5f);
}

/* Returns lo for NaN, so a bad measurement can never reach an actuator. */
static inline float ecu_clampf(float x, float lo, float hi)
{
    if (!(x >= lo)) {
        return lo;
    }
    return (x > hi) ? hi : x;
}

static inline float ecu_lowpass(float y, float x, float tau_s, float dt_s)
{
    return y + (x - y) * (dt_s / (tau_s + dt_s));
}

#endif /* ECU_PRIVATE_H */
