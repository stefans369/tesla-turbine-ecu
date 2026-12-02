/*
 * ecu.h - ECU for a 3 kW steam Tesla turbine generator set with staged
 *         nozzle admission: public interface.
 *
 * The turbine has four nozzles, each behind an on/off steam valve. The ECU
 * never throttles. It chooses how many nozzles are open (0, 1, 2 or 3) and
 * which ones, so that admission stays symmetric about the rotor, and it uses
 * a ballast resistor on the DC bus for the fine trim that on/off valves
 * cannot give.
 *
 * The controller is a pure step function. The caller (a 1 kHz timer task on
 * the target, or the simulation harness on a PC) fills in ecu_inputs_t, calls
 * ecu_step() once per control period and applies ecu_outputs_t. The core
 * never touches hardware, never allocates memory and has no global state, so
 * the same object code runs on the bench and in the software-in-the-loop
 * tests.
 *
 * Units are SI unless the field name says otherwise (rpm, us, ms).
 * Every field of the three public structs is 32 bits wide, which keeps the
 * layout identical on every compiler and lets the test harness read this
 * header directly.
 */
#ifndef ECU_H
#define ECU_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ECU_NUM_VALVES 4
#define ECU_NUM_LOADS 4

/*
 * Nozzle valves, as bit positions in every valve mask. Looking at the
 * housing along the shaft, BOTTOM, LEFT and RIGHT are 120 degrees apart and
 * TOP is opposite BOTTOM:
 *
 *              TOP (12 o'clock)
 *      LEFT (10)            RIGHT (2)
 *             BOTTOM (6 o'clock)
 *
 *   1x = BOTTOM              2x = BOTTOM + TOP        3x = BOTTOM + LEFT + RIGHT
 */
#define ECU_VALVE_BOTTOM 0
#define ECU_VALVE_TOP    1
#define ECU_VALVE_LEFT   2
#define ECU_VALVE_RIGHT  3

/* Operating states (ecu_outputs_t.state) */
typedef enum {
    ECU_STATE_INIT = 0,     /* power-on checks, all outputs safe             */
    ECU_STATE_STANDBY = 1,  /* ready, steam shut off                         */
    ECU_STATE_SPINUP = 2,   /* running up on a fixed stage, loads off        */
    ECU_STATE_RUN = 3,      /* holding the speed band, stages and loads managed */
    ECU_STATE_SHUTDOWN = 4, /* normal stop: steam off, braking to standstill */
    ECU_STATE_FAULT = 5     /* latched trip, needs standstill and a reset    */
} ecu_state_t;

/* How the gap between two stages is covered (ecu_outputs_t.policy) */
typedef enum {
    ECU_POLICY_HOLD = 0,    /* stay on the higher stage, ballast takes the surplus */
    ECU_POLICY_ECONOMY = 1  /* pulse the marginal stage slowly inside the band     */
} ecu_policy_t;

/* Latched faults (ecu_outputs_t.faults). Any bit forces ECU_STATE_FAULT. */
#define ECU_FAULT_OVERSPEED        (1u << 0)
#define ECU_FAULT_TACH_LOSS        (1u << 1)
#define ECU_FAULT_TACH_NOISE       (1u << 2)
#define ECU_FAULT_STEAM_SENSOR     (1u << 3)
#define ECU_FAULT_VALVE_STUCK_OPEN (1u << 4) /* a nozzle valve will not close   */
#define ECU_FAULT_START_FAIL       (1u << 5) /* steam admitted, rotor never turned */
#define ECU_FAULT_START_TIMEOUT    (1u << 6)
#define ECU_FAULT_UNDERSPEED       (1u << 7)
#define ECU_FAULT_ESTOP            (1u << 8)
#define ECU_FAULT_SPEED_MISMATCH   (1u << 9) /* frequency and voltage disagree  */
#define ECU_FAULT_STEAM_OVERPRESSURE (1u << 10)

/* Non-latching status (ecu_outputs_t.warnings) */
#define ECU_WARN_STEAM_LOW     (1u << 0) /* inlet pressure below the run minimum      */
#define ECU_WARN_FLOW_LIMIT    (1u << 1) /* every available nozzle is open            */
#define ECU_WARN_LOAD_SHED     (1u << 2)
#define ECU_WARN_BALLAST       (1u << 3) /* ballast resistor is dissipating           */
#define ECU_WARN_WET_STEAM     (1u << 4) /* superheat below the warning margin        */
#define ECU_WARN_VALVE_DEGRADED (1u << 5) /* a nozzle valve failed closed; derated    */
#define ECU_WARN_HUNT_LOCKOUT  (1u << 6) /* stage changes are being held off          */
#define ECU_WARN_NOT_READY     (1u << 7) /* run requested but steam is not fit to start */
#define ECU_WARN_VALVE_BUDGET  (1u << 8) /* valve operation budget is exhausted       */

typedef struct {
    /* Free-running microsecond timer. Wraps every ~71.6 minutes; the core
     * only ever uses differences, so the wrap is harmless. */
    uint32_t now_us;

    /* Shaft speed, taken from the generator's electrical frequency: a
     * zero-crossing detector on one phase drives a timer input capture.
     * Total number of edges seen, and the timer value at the latest edge. */
    uint32_t tach_edge_count;
    uint32_t tach_last_edge_us;

    /* Steam at the turbine inlet, upstream of the main stop valve */
    float steam_pa;        /* absolute pressure                              */
    float steam_temp_k;    /* temperature                                    */

    /* DC bus (generator, rectifier) */
    float bus_v;
    float load_a;          /* current to the load feeder, excluding ballast  */

    /* Nozzle valve open-limit switches, one bit per valve */
    uint32_t valve_open_mask;

    /* Commands */
    uint32_t run_request;  /* 1 = run, 0 = stop                              */
    uint32_t estop;        /* 1 = emergency stop input active                */
    uint32_t fault_reset;  /* 1 = operator acknowledges a latched fault      */
} ecu_inputs_t;

typedef struct {
    /* Actuator commands */
    uint32_t valve_mask;        /* bit i = energise nozzle valve i (open)    */
    float ballast_duty;         /* ballast resistor PWM duty, 0..1           */
    uint32_t trip_valve_open;   /* 1 = energise the fail-closed main stop valve */
    uint32_t load_enable_mask;  /* bit i = close contactor of load branch i  */

    /* Status */
    uint32_t state;             /* ecu_state_t */
    uint32_t faults;
    uint32_t warnings;
    uint32_t loads_enabled;     /* number of branches currently enabled      */
    uint32_t stage;             /* nozzles requested: 0..3                   */
    uint32_t policy;            /* ecu_policy_t in force right now           */
    uint32_t valves_available;  /* mask of valves not marked failed          */
    uint32_t valve_ops[ECU_NUM_VALVES]; /* openings commanded, per valve     */

    /* Telemetry */
    float rpm;                  /* filtered speed used for control           */
    float rpm_raw;              /* latest accepted measurement               */
    float rpm_emf;              /* speed inferred from generator voltage     */
    float load_units;           /* shaft load in units of one nozzle         */
    float stage_power_w;        /* shaft power of one nozzle at target speed */
    float steam_flow_kgs;       /* modelled steam flow through open valves   */
    float jet_velocity_mps;
    float superheat_k;
    float ballast_power_w;      /* power the ballast is being asked to take  */
    float valve_budget;         /* valve operations currently in hand        */
    float hunt_lockout_s;       /* time left on the anti-hunting lockout     */
} ecu_outputs_t;

typedef struct {
    float dt_s;                     /* control period */

    /* Turbine and steam path model (identified on the rig) */
    float disc_radius_m;            /* disc outer radius r_o                         */
    float momentum_eff;             /* share of jet momentum the discs pick up       */
    float nozzle_k;                 /* one choked nozzle: mdot = k * p / sqrt(T)     */
    float nozzle_velocity_coeff;    /* jet velocity over ideal (spouting) velocity   */
    float steam_gamma;              /* ratio of specific heats, superheated steam    */
    float steam_r;                  /* specific gas constant, J/(kg K)               */
    float exhaust_pa;               /* exhaust (back) pressure                       */
    float loss_c0_nm;               /* drag torque = c0 + c1*w + c2*w^2 (w in rad/s) */
    float loss_c1;
    float loss_c2;
    float gen_kt_nm_per_a;          /* generator torque per amp of DC current        */
    float gen_rs_ohm;               /* generator and rectifier source resistance     */
    float ballast_r_ohm;

    /* Speed targets */
    float rpm_target;
    float band_half_rpm;            /* the band the machine must stay inside         */
    float dither_half_rpm;          /* economy pulsing turns round at target +/- this */

    /* Stage scheduler */
    uint32_t economy_enable;        /* 1 = pulse the marginal stage, 0 = hold        */
    float reserve_frac;             /* hold: surplus a stage must have to carry a load */
    float stage_hyst_frac;          /* hold: extra margin before stepping down       */
    uint32_t stage_down_delay_ms;   /* hold: how long the lower stage must be enough */
    uint32_t stage_min_dwell_ms;    /* shortest time between stage changes           */
    float ff_margin_units;          /* load estimate must be this settled before a jump */
    float backstop_rpm;             /* past a turn-round by this much: act on speed alone */
    float load_filt_tau_s;
    uint32_t spinup_stages;         /* nozzles used for the run-up                   */

    /* Anti-hunting */
    uint32_t hunt_window_ms;        /* reversals are counted over this window        */
    uint32_t hunt_reversal_limit;   /* this many in one window starts a lockout      */
    float hunt_swing_units;         /* a reversal after less load change than this is hunting */
    uint32_t hunt_lockout_ms;       /* first lockout; doubles on each repeat         */
    uint32_t hunt_lockout_max_ms;
    uint32_t hunt_quiet_ms;         /* no reversals for this long resets the back-off */
    uint32_t economy_min_period_ms; /* pulsing faster than this suspends economy     */
    uint32_t economy_suspend_ms;
    float valve_ops_per_hour;       /* sustained valve operation budget              */
    float valve_ops_burst;          /* operations that may be spent at once          */

    /* Valve sequencing and health */
    uint32_t valve_overlap_max_ms;  /* longest wait for "open" before closing others */
    uint32_t valve_fault_ms;        /* command and limit switch disagree this long   */

    /* Ballast speed trim */
    float bal_kp;                   /* W per rad/s */
    float bal_ki;                   /* W per rad   */
    float ballast_cap_offset_rpm;   /* economy: ballast acts this far above turn-round */

    /* Steam limits */
    float steam_min_pa;             /* below this the nozzles are not usable         */
    float steam_max_pa;             /* trip                                          */
    float steam_temp_min_k;         /* sensor plausibility                           */
    float steam_temp_max_k;
    float superheat_start_k;        /* start is refused below this superheat         */
    float superheat_warn_k;
    uint32_t steam_ready_ms;        /* steam must be fit to admit for this long first */
    uint32_t steam_sensor_ms;

    /* Measurement filters (first-order time constants) */
    float rpm_filt_tau_s;
    float steam_filt_tau_s;

    /* Speed measurement */
    uint32_t tach_ppr;              /* edges per revolution (generator pole pairs)   */
    uint32_t tach_window_us;        /* edges are averaged over at least this long    */
    uint32_t tach_timeout_us;       /* no edge for this long means standstill        */
    float tach_max_step_rpm;        /* larger jump between samples is an outlier     */
    uint32_t tach_resync_count;     /* agreeing outliers before one is believed      */
    uint32_t tach_noise_limit;      /* outliers per second that count as a fault     */
    uint32_t tach_decay_edges;      /* missing edges tolerated before speed decays   */

    /* Protection */
    float overspeed_trip_rpm;
    uint32_t overspeed_debounce;    /* consecutive samples at or above the trip speed */
    uint32_t tach_loss_us;          /* silence that cannot be a real deceleration    */
    float tach_loss_arm_rpm;        /* only above this speed is silence implausible  */
    float speed_mismatch_rpm;       /* frequency vs generator voltage disagreement   */
    uint32_t speed_mismatch_ms;
    float emf_overspeed_rpm;        /* backup overspeed trip from generator voltage  */
    uint32_t emf_overspeed_ms;
    float underspeed_rpm;
    uint32_t underspeed_ms;

    /* Sequencing */
    uint32_t init_ms;
    uint32_t start_fail_ms;
    uint32_t start_timeout_ms;
    float run_entry_tol_rpm;
    uint32_t run_entry_ms;
    float standstill_rpm;
    uint32_t fault_blind_hold_ms;   /* wait before reset when speed is unknown       */

    /* Load management. Branch 0 has the highest priority and is shed last. */
    float load_nominal_w[ECU_NUM_LOADS];
    float shed_err_rpm;             /* this far below target while out of steam: shed */
    uint32_t shed_delay_ms;
    float shed_hard_rpm;            /* below this, shed at once                      */
    uint32_t shed_cooldown_ms;
    float restore_tol_rpm;
    float restore_margin;           /* spare power needed, as a multiple of the load */
    uint32_t restore_hold_ms;
    uint32_t restore_hold_max_ms;
    uint32_t restore_backoff_window_ms;
    uint32_t connect_interval_ms;   /* spacing of the first connections after start  */
} ecu_config_t;

/* Controller instance. The definition is in ecu_private.h; firmware that
 * wants a static instance includes that header for the size only. */
typedef struct ecu ecu_t;

size_t ecu_sizeof(void);
size_t ecu_inputs_sizeof(void);
size_t ecu_outputs_sizeof(void);
size_t ecu_config_sizeof(void);

/* Fill cfg with the reference design values (see docs/design.md). */
void ecu_default_config(ecu_config_t *cfg);

/* Reset the controller to ECU_STATE_INIT with the given configuration. */
void ecu_init(ecu_t *ecu, const ecu_config_t *cfg);

/* Run one control period. Always writes every field of out. */
void ecu_step(ecu_t *ecu, const ecu_inputs_t *in, ecu_outputs_t *out);

/* Valve pattern for a number of nozzles, given which valves are usable.
 * Returns the mask and writes the number of nozzles actually obtained. */
uint32_t ecu_valve_pattern(uint32_t stages, uint32_t available_mask, uint32_t *obtained);

#ifdef __cplusplus
}
#endif

#endif /* ECU_H */
