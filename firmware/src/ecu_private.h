/*
 * ecu_private.h - controller state and internal module interfaces.
 */
#ifndef ECU_PRIVATE_H
#define ECU_PRIVATE_H

#include "ecu.h"

#define ECU_RPM_TO_RADS 0.104719755f /* 2*pi/60 */
#define ECU_ALL_VALVES ((1u << ECU_NUM_VALVES) - 1u)
#define ECU_TICKS_SATURATED 0x7FFFFFFFu

/* ---- speed measurement -------------------------------------------------- */
typedef struct {
    uint32_t have_ref;        /* a reference edge has been taken              */
    uint32_t ref_count;       /* edge count and time at the start of the      */
    uint32_t ref_edge_us;     /*   current averaging window                   */
    uint32_t last_count;      /* latest edge count seen                       */
    uint32_t last_edge_us;
    uint32_t edge_age_us;     /* time since the latest edge                   */
    uint32_t fresh;           /* a measurement was accepted this step         */
    uint32_t cand_count;      /* consecutive rejected samples that agree      */
    uint32_t outliers_window; /* rejected measurements in the current second  */
    uint32_t window_ticks;
    uint32_t noisy;           /* outlier rate exceeded the limit              */
    float cand_rpm;           /* the level the rejected samples agree on      */
    float rpm_raw;            /* last accepted value, decayed while no edges  */
    float rpm_last_good;      /* last accepted value, no decay                */
    float rpm_filt;
} ecu_tach_t;

void ecu_tach_reset(ecu_tach_t *t);
void ecu_tach_update(ecu_tach_t *t, const ecu_config_t *c, const ecu_inputs_t *in);

/* ---- steam map ----------------------------------------------------------- */
typedef struct {
    float p_filt_pa;
    float t_filt_k;
    uint32_t primed;
    float mdot1_kgs;          /* flow through one open nozzle                 */
    float v_jet_mps;          /* nozzle exit velocity                         */
    float superheat_k;        /* steam temperature above saturation           */
    float t1_target_nm;       /* torque of one nozzle at the target speed     */
    float drag_target_nm;     /* rotor drag at the target speed               */
} ecu_steam_t;

void ecu_steam_reset(ecu_steam_t *s);
void ecu_steam_update(ecu_steam_t *s, const ecu_config_t *c, float steam_pa, float steam_temp_k);
float ecu_steam_nozzle_torque(const ecu_steam_t *s, const ecu_config_t *c, float w);
float ecu_drag_torque(const ecu_config_t *c, float w);

/* ---- nozzle valves ------------------------------------------------------- */
typedef struct {
    uint32_t cmd_mask;        /* valves commanded open right now              */
    uint32_t target_mask;     /* pattern being moved to                       */
    uint32_t overlap_ticks;   /* time spent with old and new valves both open */
    uint32_t failed_closed;   /* valves that did not open when commanded      */
    uint32_t stuck_open;      /* valves that did not close when commanded     */
    uint32_t disagree_ticks[ECU_NUM_VALVES];
    uint32_t ops[ECU_NUM_VALVES];
    uint32_t opened_now;      /* openings commanded in this step              */
} ecu_valves_t;

void ecu_valves_reset(ecu_valves_t *v);
uint32_t ecu_valves_available(const ecu_valves_t *v);
uint32_t ecu_valves_max_stage(const ecu_valves_t *v);
void ecu_valves_step(ecu_valves_t *v, const ecu_config_t *c, uint32_t stages,
                     uint32_t open_fb_mask, uint32_t enable);
uint32_t ecu_popcount4(uint32_t mask);

/* ---- stage scheduler ----------------------------------------------------- */
typedef struct {
    uint32_t n;               /* nozzles requested                            */
    uint32_t policy;          /* ecu_policy_t in force                        */
    uint32_t dwell_ticks;     /* since the last stage change                  */
    uint32_t down_ticks;      /* hold: how long the lower stage has sufficed  */
    int32_t last_dir;         /* direction of the last change: +1, -1 or 0    */
    uint32_t reversals;       /* direction reversals in the current window    */
    uint32_t window_ticks;
    uint32_t lockout_ticks;   /* stage-down lockout time remaining            */
    uint32_t lockout_len_ticks; /* length of the next lockout (backs off)     */
    uint32_t quiet_ticks;     /* since the last reversal                      */
    uint32_t since_up_ticks;  /* economy: since the last pulse began          */
    uint32_t fast_pulses;     /* economy: pulses that came round too quickly  */
    uint32_t suspend_ticks;   /* economy suspended for this long              */
    uint32_t flow_limited;    /* every available nozzle open and still short  */
    uint32_t budget_blocked;  /* a pulse was skipped for lack of valve budget */
    float tokens;             /* valve operations in hand                     */
    float load_units;         /* filtered shaft load, in nozzles              */
    float load_at_change;     /* load_units when the stage last changed       */
} ecu_stage_t;

void ecu_stage_reset(ecu_stage_t *st, const ecu_config_t *c, uint32_t initial_stage);
void ecu_stage_step(ecu_stage_t *st, const ecu_config_t *c, const ecu_steam_t *steam,
                    float rpm, float load_torque_nm, uint32_t max_stage,
                    uint32_t ballast_saturated, uint32_t valve_openings);

/* ---- ballast trim and load management ------------------------------------ */
typedef struct {
    float integ_w;
    float power_dem_w;
    uint32_t saturated;
} ecu_ballast_t;

void ecu_ballast_reset(ecu_ballast_t *b);
float ecu_ballast_step(ecu_ballast_t *b, const ecu_config_t *c, float rpm, float rpm_setpoint,
                       float feedforward_w, float bus_v);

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
uint32_t ecu_loads_step(ecu_loads_t *l, const ecu_config_t *c, uint32_t flow_limited,
                        float spare_w, float rpm);

/* ---- protection ---------------------------------------------------------- */
typedef struct {
    uint32_t overspeed_count;
    uint32_t steam_sensor_ticks;
    uint32_t overpressure_ticks;
    uint32_t underspeed_ticks;
    uint32_t mismatch_ticks;
    uint32_t emf_overspeed_ticks;
    float rpm_emf;            /* speed inferred from generator voltage        */
} ecu_protect_t;

void ecu_protect_reset(ecu_protect_t *p);
uint32_t ecu_protect_step(ecu_protect_t *p, const ecu_config_t *c,
                          const ecu_tach_t *t, const ecu_inputs_t *in,
                          uint32_t state, uint32_t state_ticks,
                          float last_ballast_duty, uint32_t valves_stuck_open);

/* ---- controller instance ------------------------------------------------- */
struct ecu {
    ecu_config_t cfg;
    ecu_tach_t tach;
    ecu_steam_t steam;
    ecu_valves_t valves;
    ecu_stage_t stage;
    ecu_ballast_t ballast;
    ecu_loads_t loads;
    ecu_protect_t prot;
    uint32_t state;
    uint32_t state_ticks;     /* control periods spent in the current state   */
    uint32_t faults;
    uint32_t in_band_ticks;
    uint32_t steam_ready_ticks;
    float load_filt_a;
    float last_ballast_duty;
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

static inline uint32_t ecu_tick_up(uint32_t ticks)
{
    return (ticks < ECU_TICKS_SATURATED) ? (ticks + 1u) : ticks;
}

#endif /* ECU_PRIVATE_H */
