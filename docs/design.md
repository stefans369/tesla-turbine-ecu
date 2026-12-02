# Design note

This note explains what the controller is controlling, why it is built the way it is, and where its limits are. The measured behaviour is in [validation.md](validation.md).

## 1. The reference machine

The controller is designed around one concrete machine so that every number has a source. Nothing in the code depends on these values; they are all fields of `ecu_config_t`.

| | |
|---|---|
| Rotor | 8 aluminium discs, 150 mm diameter, 0.8 mm thick |
| Nozzle | one converging slot, 2 mm x 13 mm, discharge coefficient 0.95 |
| Air supply | 8 bar absolute, 20 °C |
| Control valve | proportional, effective area 40 mm² fully open, 40 ms response |
| Plenum | 0.3 litre between valve and nozzle |
| Rotor inertia | 1.1e-3 kg m², of which the discs are 0.86e-3 |
| Generator | permanent-magnet machine with rectifier, 48 V DC at 20,000 rpm under rated load |
| Rated electrical load | 400 W in four switched branches of 100, 100, 120 and 80 W |
| Target speed | 20,000 rpm, band of ±1,500 rpm |

At the rated point the plenum sits at 5.68 bar, the nozzle passes 33 g/s, the shaft delivers 447 W and the loads receive 400 W. With the valve wide open the plenum reaches 7.2 bar, which is 29 % more torque than rated load needs. That margin is what the governor has to work with.

The rotor stores 2.4 kJ at speed, about 5.4 seconds of rated shaft power. That is a lot of inertia for a 400 W machine and it is the reason a 1 kHz loop with a 40 ms valve is comfortably fast enough: if the whole load disappears and nothing responds, speed rises at about 1,700 rpm per second.

## 2. Plant model

`sim/plant.py` is the model the controller is tested against. The equations are below so that the simplifications are visible.

**Flow through an orifice** (used for both the valve and the nozzle), with `r` the ratio of downstream to upstream absolute pressure:

```
mdot = Cd * A * p_up / sqrt(R * T0) * psi(r)

psi(r) = sqrt(g) * (2 / (g+1)) ^ ((g+1) / (2 (g-1)))           r <= 0.528   (choked)
psi(r) = sqrt( 2g/(g-1) * ( r^(2/g) - r^((g+1)/g) ) )          r >  0.528
```

**Plenum**, treated as isothermal:

```
dp/dt = R * T0 / V * (mdot_valve - mdot_nozzle)
```

**Jet velocity** from a converging nozzle, which cannot exceed sonic:

```
v_jet = sqrt( 2 * cp * T0 * (1 - max(r, 0.528) ^ ((g-1)/g)) )
```

Once the nozzle is choked this is a constant 313 m/s.

**Turbine torque.** The discs are treated as a device that recovers a fixed fraction `eps` of the change in the air's angular momentum between the jet and the rim:

```
T_turbine = eps * mdot * r_o * (v_jet - w * r_o)
```

This is the Euler turbine equation with one empirical coefficient. It gives a torque that falls linearly with speed at fixed flow and a power curve that peaks where the rim moves at half the jet velocity. With `eps = 0.55` the peak rotor efficiency is 27.5 % of jet kinetic power, which is in the range small air-driven disc turbines are reported to reach. A real rotor's `eps` varies with flow and speed; that variation is covered by the robustness study rather than by a more elaborate model.

**Drag** from bearings and windage:

```
T_drag = c0 + c1 * w + c2 * w^2          (30 W at 20,000 rpm)
```

**Generator and loads.** The machine and rectifier are a DC source `k_e * w` behind a resistance, feeding the connected branches and the dump resistor in parallel:

```
V_bus  = k_e * w / (1 + R_s * G_total)
T_gen  = k_e * V_bus * G_total
```

**Rotor:**

```
J * dw/dt = T_turbine - T_gen - T_drag
```

The model also includes the valve's first-order lag and slew limit, the shutoff valve's closing time, sensor noise, and a tachometer that emits discrete edges stamped to the microsecond at the instant the rotor crosses the mark.

## 3. Why a band, and why this one

At a fixed flow, gross rotor power is a parabola in speed with its peak where the rim speed is half the jet velocity. For a 150 mm disc and a 313 m/s jet that is 19,950 rpm. The parabola is flat on top, which is what makes a band a sensible target.

Drag moves the peak. Net of drag, the best speed at rated flow is about 18,600 rpm, and it falls further at light load because drag does not shrink when the flow does.

![Efficiency against speed](img/efficiency_map.png)

The target is kept at 20,000 rpm. At rated load that costs 0.6 % against the true optimum, and it is the speed at which the generator gives 48 V. At half load the cost is 2 %. Below about a quarter load the nozzle is no longer choked, the jet slows down, and no fixed speed is right: throttling one nozzle is simply not an efficient way to run this turbine at light load. Section 9 comes back to that.

The other reason for a band is voltage. Generator EMF is proportional to speed, so holding speed within ±1,500 rpm holds the unregulated bus within ±7.5 %.

## 4. Governor

### 4.1 Structure

A single PI loop from speed error to valve position would work near one operating point and badly elsewhere, because the valve's gain varies by a factor of ten across its stroke and the supply pressure is not constant. The governor is therefore split into the two things that are physically separate.

The **outer loop** decides how much torque the shaft needs. The **inner loop** makes the air path deliver it. Between them sits a model of the turbine that converts one into the other. Each piece is linear, or made linear, on its own.

### 4.2 Speed loop and feed-forward

```
T_demand = k_t * I_load  +  T_drag(w)  +  Kp * (w_set - w)  +  Ki * integral(w_set - w)
           \_______ feed-forward ______/   \____________ feedback ______________/
```

Generator torque is proportional to its current. The load current is measured, so when a branch switches, the torque it adds is known within one control period. Feeding that forward means the valve moves at the same time as the disturbance arrives, not after the speed has sagged far enough to produce an error.

The current is measured downstream of the dump resistor on purpose. If dump current were included, the governor would add air to carry the dump load, which is the opposite of what the dump resistor is for.

With feed-forward doing the fast work, feedback can be slow and well damped. Removing the feed-forward (`tests/test_governor.py`) more than doubles the dip on a load step.

### 4.3 Torque to pressure, and pressure to valve

With the nozzle choked:

```
mdot  = k_nozzle * p_plenum
T     = eps * r_o * (v_jet - w * r_o) * k_nozzle * p_plenum
```

so the pressure setpoint is the torque demand divided by a gain that depends only on speed.

Below about 1.9 bar the nozzle unchokes. Flow and jet velocity both fall, and torque reaches zero while the plenum is still above atmospheric, at the pressure where the jet is only as fast as the rim. For air that pressure has a closed form that needs only a square root:

```
y       = 1 - (w * r_o / v_jet)^2 / 6
p_zero  = p_atm / (y^3 * sqrt(y))                    (1.18 bar at 20,000 rpm)
```

The light-load stretch between `p_zero` and the choking pressure is modelled as a straight line. Without it the loop gain at idle was about 2.7 times the gain at full load, and the first version of the governor hunted at light load for that reason.

The inner loop converts the pressure setpoint to a valve position:

```
x_ff   = mdot_nozzle(p_set) / mdot_valve_fully_open(p_supply, p_set)
valve  = x_ff + Kp_p * (p_set - p) + Ki_p * integral(p_set - p)
```

`x_ff` uses the same compressible-flow function as section 2 for both orifices. In the firmware that function is a 17-point table indexed by `sqrt(1 - r)`, which straightens out the vertical tangent the function has at `r = 1` and holds the interpolation error under 0.2 % (`tests/test_flow_table.py`). Because the map takes the measured supply pressure as an input, a supply that sags is corrected by the map, not discovered later as a speed error.

Both integrators use conditional integration: they stop when their output is saturated and the error would push further into saturation.

### 4.4 Tuning, and what the robustness study found

The speed loop is tuned for a crossover of 4 rad/s on the nominal inertia (`Kp = J * 4`), with the integral corner at 1 rad/s. The air path behind it, valve plus plenum, has about 100 ms of lag, which leaves roughly 55° of phase margin by hand calculation.

The first tuning was nearly three times faster and used a pressure-loop integrator six times stronger. It passed every nominal test. Run against 50 randomly perturbed plants, more than a third never settled: they sat in a 2 Hz oscillation with plenum pressure swinging by several bar. Halving the speed-loop gain was not enough to cure it. The failures clustered where the valve was slow and the plenum large, and on a handful of plants built to be bad in exactly that way, switching the pressure integrator off removed the oscillation with the speed-loop gains unchanged. The integrator was adding phase lag to the inner loop just where the outer loop crossed over.

The fix was to slow that integrator down by a factor of six, so that its only job is trimming static error in the valve map, and to bring the speed loop back to a crossover the air path can support. With the final values the loop settles on all 50 plants, and still settles with both speed-loop gains halved or doubled (REQ-13). In the gain sweep that followed it stayed stable up to a crossover of 8 rad/s and failed at 12.

## 5. Speed measurement

The tachometer gives one edge per revolution. An interrupt counts edges and records the timer value at the latest one; the control loop does the arithmetic:

```
rpm = 60e6 * edges_since_last_step / (ppr * microseconds_between_first_and_last_of_them)
```

Measuring edge to edge gives a resolution set by the timer, about 7 rpm at 20,000 rpm with a 1 µs timer, independent of the control rate. All differences are taken in unsigned 32-bit arithmetic, so the timer wrapping every 71.6 minutes is harmless (REQ-14).

What makes the number fit to trip on:

- A sample that differs from the last accepted one by more than 600 rpm is an outlier. The rotor cannot change speed that fast, so it is a false or missing edge, and it is ignored.
- If three outliers in a row agree with each other, the new level is accepted. False edges produce scattered values and never agree; a signal that returns after a dropout does.
- While no edge arrives, the reported speed is capped by the speed at which four edges would already have arrived. A stalling rotor therefore reads as slowing, and one or two missing edges change nothing.
- After the standstill timeout the next edge is only a reference. A period that spans a stop is never turned into a speed.
- More than 40 outliers in a second is a fault in its own right.

## 6. Protection

Protection is layered, and each layer is tested with the layers in front of it disabled (REQ-07 and REQ-08 are the same event with and without the first two layers).

| Failure | What happens without protection | Detection | Response |
|---|---|---|---|
| Load rejected | Speed rises at up to 1,700 rpm/s | Feed-forward sees the current drop | Valve closes; dump resistor above 21,000 rpm |
| Valve stuck open | Runs away towards 37,000 rpm when load drops | Position feedback against a model of the valve, 0.4 s | Trip |
| Overspeed, any cause | Rotor burst | Two consecutive tachometer samples at 23,000 rpm | Trip |
| Tachometer signal lost | Governor reads zero speed and opens the valve | No edge for 50 ms while above 3,000 rpm | Trip |
| Tachometer noisy | False readings | Outlier rate | Ignored up to a limit, then trip |
| Tachometer reads low (missing every other edge) | Governor drives the rotor to twice target | Disagreement with generator voltage, 0.2 s | Trip |
| Tachometer dead and valve open | No speed information at all | Generator voltage above the equivalent of 24,000 rpm | Trip |
| Pressure sensor open, shorted or NaN | Garbage valve command | Out of range for 20 ms | Trip; the valve command is clamped in the meantime |
| Rotor does not turn on start | Air wasted, or a seized rotor | No rotation 3 s after air is applied | Trip |
| Demand exceeds supply | Speed falls out of the band, voltage collapses | Governor at its limit and speed 400 rpm low | Shed load |
| Supply pressure collapses | As above, then stall | Shedding exhausted and speed below 16,000 rpm for 2 s | Trip |

A trip closes the control valve and the separate fail-closed shutoff valve, opens every load contactor and applies the dump resistor at full duty. It is latched. Reset needs the operator's acknowledgement, no run request, no e-stop and a rotor at standstill. If the trip was a tachometer fault the ECU cannot know the rotor has stopped, so it waits out a fixed hold time before a reset is accepted.

The generator-voltage cross-check deserves a sentence. Edge-level filtering cannot catch a tachometer that is clean and consistent but wrong. A permanent-magnet generator's EMF is proportional to speed, and `EMF = V_bus + R_s * I_total`, so the bus measurements give a second, independent speed estimate at no hardware cost. It is too coarse to control on and good enough to notice a factor of two.

### What this does not protect against

All of the above runs on one processor. A turbine whose rotor can burst also needs an overspeed trip that does not depend on that processor or its software: typically a separate frequency-to-trip circuit on a second pickup, wired directly to the shutoff valve. The shutoff valve output here is meant to be in series with that circuit, not instead of it. Likewise a hardware watchdog should drop the shutoff valve if the control loop stops running.

For scale: by the thin-disc formula with a small bore, hoop stress at the bore of the reference aluminium disc is about 55 MPa at 20,000 rpm, 73 MPa at the trip speed and 187 MPa at the free-running speed, against a yield near 275 MPa for 6061-T6. That is a sanity check on the trip threshold, not a rotor qualification; exhaust ports and fastener holes raise the real figure.

## 7. Load management

Branches have a fixed priority. Branch 0 is shed last.

A branch is shed when the governor is already asking for all the air there is and speed is still 400 rpm low for 150 ms, or at once if speed falls below 18,800 rpm. A branch is reconnected when speed is back within 200 rpm of target and the spare torque the governor reports, converted to power, exceeds 1.25 times the branch's rating for 3 seconds.

If a reconnected branch has to be shed again within 5 seconds, the wait before the next attempt doubles, up to 48 seconds. A load that cannot be carried is therefore retried less and less often and does not cycle its contactor. At start the same logic connects the branches one at a time, 250 ms apart, so the turbine never sees the whole load as one step from cold.

## 8. States

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> STANDBY: 100 ms
    STANDBY --> SPINUP: run request
    SPINUP --> RUN: at target for 0.5 s
    SPINUP --> SHUTDOWN: run request removed
    RUN --> SHUTDOWN: run request removed
    SHUTDOWN --> STANDBY: standstill
    INIT --> FAULT: any fault
    STANDBY --> FAULT: any fault
    SPINUP --> FAULT: any fault
    RUN --> FAULT: any fault
    SHUTDOWN --> FAULT: any fault
    FAULT --> STANDBY: reset at standstill
```

Every control period starts with the outputs set to their safe values: valve closed, shutoff valve closed, loads off. A state has to assign something else explicitly. A new state, or a path through an existing one that forgets an output, therefore fails safe.

In SPINUP the speed setpoint ramps at 1,500 rpm/s with plenum pressure limited to 4 bar, and no load is connected. The same governor runs in SPINUP and RUN, so there is no hand-over transient between them.

## 9. Limits

Things a reader should know before trusting the numbers further than they go.

- **Nothing here has run on hardware.** The plant model is physically motivated and deliberately richer than the controller's own model, but it is still a model, and the torque law in particular is a one-coefficient simplification.
- **Momentum transfer is constant in the model.** In a real disc turbine it depends on flow rate and on the speed ratio. The robustness study varies it by ±15 % between runs but not within a run.
- **Light-load efficiency is poor by construction.** Throttling a single nozzle wastes supply pressure across the valve, and below a quarter load the nozzle unchokes and the efficient speed drops away from the band. The proper fix is mechanical: several nozzles switched in stages, each run choked. The governor's torque-to-pressure map would become a torque-to-(nozzle count, pressure) map and the rest would stand.
- **The generator is a DC equivalent.** Rectifier commutation, ripple and the dynamics of a bus capacitor are not modelled. A constant-power load (a downstream converter) has negative incremental resistance and would need its own stability check.
- **The air is ideal and dry at constant supply temperature.** Steam, or air cooling as a receiver blows down, changes `v_jet` and with it the efficient speed.
- **One tachometer mark per revolution** gives a fresh speed sample every 3 ms at 20,000 rpm and makes the overspeed trip two revolutions slow. More marks would be faster but need equal spacing, or a per-revolution average.

## 10. Hardware port

The core is written to be dropped behind a board support layer. Nothing below exists in this repository yet.

| Core needs | Typical source on a Cortex-M class microcontroller |
|---|---|
| `now_us` | 32-bit timer at 1 MHz, free running |
| `tach_edge_count`, `tach_last_edge_us` | Input capture on that timer; the interrupt increments a counter and stores the capture value |
| `plenum_pa`, `supply_pa`, `bus_v`, `load_a`, `valve_fb` | ADC channels, sampled in step with the control tick |
| `valve_cmd` | DAC or PWM to the proportional valve driver |
| `dump_duty` | PWM to a low-side switch |
| `trip_valve_open` | GPIO to a fail-closed solenoid, in series with an independent overspeed circuit |
| `load_enable_mask` | GPIOs to contactors or solid-state switches |
| 1 kHz tick | Timer interrupt or RTOS task: read inputs, `ecu_step()`, write outputs, kick the watchdog |

The count and the capture value must be read as a consistent pair, with the capture interrupt masked for the two reads.

Before the first run under control, the model constants in `ecu_config_t` should be replaced with measured ones:

1. **Nozzle constant.** Hold several plenum pressures with the rotor locked and measure mass flow. The slope is `nozzle_k_kgs_per_pa`.
2. **Drag.** Spin up, shut the air off and record the run-down with the generator open-circuit. Deceleration times inertia gives the drag curve.
3. **Momentum transfer.** At several steady loads, generator torque plus drag divided by `mdot * r_o * (v_jet - w * r_o)` is `momentum_eff`. How much it moves across the operating range says how far to trust section 2.
4. **Valve.** Step the valve at fixed supply pressure and record plenum pressure. This gives `valve_k_kgs_per_pa` and the two lags that set the limit on speed-loop gain.
5. **Generator.** Open-circuit voltage against speed gives `gen_kt_nm_per_a`; voltage droop under load gives `gen_rs_ohm`.

## 11. Background reading

- N. Tesla, "Turbine", US Patent 1,061,206, 1913.
- W. Rice, "An analytical and experimental investigation of multiple-disk turbines", *Journal of Engineering for Power* 87(1), 1965.
- G. P. Hoya and A. Guha, "The design of a test rig and study of the performance and efficiency of a Tesla disc turbine", *Proc. IMechE Part A* 223(4), 2009.
- S. Sengupta and A. Guha, "A theory of Tesla disc turbines", *Proc. IMechE Part A* 226(5), 2012.
- K. J. Åström and R. M. Murray, *Feedback Systems*, Princeton University Press. Chapters on PID control and anti-windup.
