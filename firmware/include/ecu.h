/*
 * ecu.h - Tesla turbine speed governor: public interface.
 *
 * The controller is a pure step function. The caller (a 1 kHz timer task on
 * the target, or the simulation harness on a PC) fills in ecu_inputs_t, calls
 * ecu_step() once per control period and applies ecu_outputs_t to the
 * actuators. The core never touches hardware, never allocates memory and has
 * no global state, so the same object code runs on the bench and in the
 * software-in-the-loop tests.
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

#define ECU_NUM_LOADS 4

/* Operating states (ecu_outputs_t.state) */
typedef enum {
    ECU_STATE_INIT = 0,     /* power-on checks, all outputs safe            */
    ECU_STATE_STANDBY = 1,  /* ready, turbine stopped or coasting           */
    ECU_STATE_SPINUP = 2,   /* speed setpoint ramping to target, loads off  */
    ECU_STATE_RUN = 3,      /* holding the speed band, loads managed        */
    ECU_STATE_SHUTDOWN = 4, /* normal stop: air off, braking to standstill  */
    ECU_STATE_FAULT = 5     /* latched trip, needs standstill and a reset   */
} ecu_state_t;

/* Latched faults (ecu_outputs_t.faults). Any bit forces ECU_STATE_FAULT. */
#define ECU_FAULT_OVERSPEED       (1u << 0)
#define ECU_FAULT_TACH_LOSS       (1u << 1)
#define ECU_FAULT_TACH_NOISE      (1u << 2)
#define ECU_FAULT_PRESSURE_SENSOR (1u << 3)
#define ECU_FAULT_VALVE_STUCK     (1u << 4)
#define ECU_FAULT_START_FAIL      (1u << 5) /* air applied, rotor never turned */
#define ECU_FAULT_START_TIMEOUT   (1u << 6) /* turning, but never reached band */
#define ECU_FAULT_UNDERSPEED      (1u << 7)
#define ECU_FAULT_ESTOP           (1u << 8)
#define ECU_FAULT_SPEED_MISMATCH  (1u << 9) /* tachometer and generator voltage disagree */

/* Non-latching status (ecu_outputs_t.warnings) */
#define ECU_WARN_SUPPLY_LOW  (1u << 0)
#define ECU_WARN_FLOW_LIMIT  (1u << 1) /* governor is asking for all the air there is */
#define ECU_WARN_LOAD_SHED   (1u << 2)
#define ECU_WARN_DUMP_ACTIVE (1u << 3)

typedef struct {
    /* Free-running microsecond timer. Wraps every ~71.6 minutes; the core
     * only ever uses differences, so the wrap is harmless. */
    uint32_t now_us;

    /* Tachometer, captured by a timer input-capture interrupt:
     * total number of edges seen, and the timer value at the latest edge. */
    uint32_t tach_edge_count;
    uint32_t tach_last_edge_us;

    /* Analog measurements */
    float plenum_pa;   /* absolute pressure between control valve and nozzle */
    float supply_pa;   /* absolute supply pressure upstream of the valve     */
    float bus_v;       /* DC bus voltage (telemetry only)                    */
    float load_a;      /* DC current to the load feeder, excluding dump load */
    float valve_fb;    /* control valve position feedback, 0..1              */

    /* Commands */
    uint32_t run_request;  /* 1 = run, 0 = stop                             */
    uint32_t estop;        /* 1 = emergency stop input active               */
    uint32_t fault_reset;  /* 1 = operator acknowledges a latched fault     */
} ecu_inputs_t;

typedef struct {
    /* Actuator commands */
    float valve_cmd;            /* proportional control valve, 0..1          */
    float dump_duty;            /* brake resistor PWM duty, 0..1             */
    uint32_t trip_valve_open;   /* 1 = energise the fail-closed shutoff valve */
    uint32_t load_enable_mask;  /* bit i = close contactor of load branch i  */

    /* Status */
    uint32_t state;             /* ecu_state_t */
    uint32_t faults;
    uint32_t warnings;
    uint32_t loads_enabled;     /* number of branches currently enabled      */

    /* Telemetry */
    float rpm;                  /* filtered speed used by the governor       */
    float rpm_raw;              /* latest accepted tachometer measurement    */
    float rpm_emf;              /* speed inferred from generator voltage     */
    float rpm_setpoint;
    float torque_demand_nm;     /* governor output                           */
    float torque_ff_nm;         /* feed-forward part of it                   */
    float torque_max_nm;        /* what the available air can deliver        */
    float plenum_set_pa;
} ecu_outputs_t;

typedef struct {
    float dt_s;                     /* control period */

    /* Turbine and air path model (identified on the rig) */
    float disc_radius_m;            /* disc outer radius r_o                         */
    float jet_velocity_mps;         /* nozzle exit velocity with the nozzle choked   */
    float momentum_eff;             /* fraction of jet momentum the discs pick up    */
    float nozzle_k_kgs_per_pa;      /* choked nozzle: mdot = k * plenum pressure     */
    float valve_k_kgs_per_pa;       /* choked valve, fully open: mdot = k * supply   */
    float atm_pa;
    float loss_c0_nm;               /* drag torque = c0 + c1*w + c2*w^2 (w in rad/s) */
    float loss_c1;
    float loss_c2;
    float gen_kt_nm_per_a;          /* generator torque per amp of DC current        */
    float gen_rs_ohm;               /* generator and rectifier source resistance     */
    float dump_r_ohm;               /* dump resistor                                 */

    /* Speed target */
    float rpm_target;
    float band_half_rpm;            /* half-width of the efficiency band (reporting) */

    /* Speed loop (outer): PI on speed error, output is shaft torque */
    float spd_kp;                   /* N.m per rad/s */
    float spd_ki;                   /* N.m per rad   */

    /* Plenum pressure loop (inner): PI trim around the inverse valve map */
    float prs_kp;                   /* valve fraction per Pa   */
    float prs_ki;                   /* valve fraction per Pa.s */
    float prs_trim_limit;           /* bound on the integral trim, valve fraction */
    float plenum_max_pa;
    float plenum_max_supply_frac;   /* never ask for more than this share of supply  */
    float spinup_plenum_max_pa;

    /* Measurement filters (first-order time constants) */
    float rpm_filt_tau_s;
    float prs_filt_tau_s;
    float cur_filt_tau_s;

    /* Tachometer */
    uint32_t tach_ppr;              /* edges per revolution                          */
    uint32_t tach_timeout_us;       /* no edge for this long means standstill        */
    float tach_max_step_rpm;        /* larger jump between samples is an outlier     */
    uint32_t tach_resync_count;     /* consecutive outliers before one is believed   */
    uint32_t tach_noise_limit;      /* outliers per second that count as a fault     */
    uint32_t tach_decay_edges;      /* missing edges tolerated before speed decays   */

    /* Protection */
    float overspeed_trip_rpm;
    uint32_t overspeed_debounce;    /* consecutive samples at or above the trip speed */
    uint32_t tach_loss_us;          /* silence that cannot be a real deceleration    */
    float tach_loss_arm_rpm;        /* only above this speed is silence implausible  */
    float prs_sensor_min_pa;
    float prs_sensor_max_pa;
    uint32_t prs_sensor_ms;
    float valve_stuck_err;          /* |expected - feedback| position error          */
    uint32_t valve_stuck_ms;
    float valve_model_tau_s;        /* expected valve response time constant         */
    float underspeed_rpm;
    uint32_t underspeed_ms;
    float supply_low_pa;
    float speed_mismatch_rpm;       /* tachometer vs generator voltage disagreement  */
    uint32_t speed_mismatch_ms;
    float emf_overspeed_rpm;        /* backup overspeed trip from generator voltage  */
    uint32_t emf_overspeed_ms;

    /* Sequencing */
    uint32_t init_ms;
    float spinup_ramp_rpm_s;
    uint32_t start_fail_ms;
    uint32_t start_timeout_ms;
    float run_entry_tol_rpm;
    uint32_t run_entry_ms;
    float standstill_rpm;
    uint32_t fault_blind_hold_ms;   /* wait before reset when speed is unknown       */

    /* Dump (brake) resistor */
    float dump_start_rpm;
    float dump_full_rpm;
    float shutdown_dump_duty;

    /* Load management. Branch 0 has the highest priority and is shed last. */
    float load_nominal_w[ECU_NUM_LOADS];
    float shed_err_rpm;             /* this far below target while out of air: shed  */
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

#ifdef __cplusplus
}
#endif

#endif /* ECU_H */
