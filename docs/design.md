# Design note

This note explains what the ECU is controlling, why it is built the way it is, and where its limits are. The measured behaviour is in [validation.md](validation.md).

## 1. The machine

The ECU is designed around one concrete machine so that every number has a source. None of the code depends on these values; they are all fields of `ecu_config_t`, and `python -m sim.sizing` recomputes everything in this section.

These are design assumptions for a 3 kW set. They have not been measured on hardware.

| | |
|---|---|
| Working fluid | Steam, 10 bar absolute, 200 °C (about 20 K of superheat), exhausting to atmosphere |
| Rotor | 24 discs, 200 mm diameter, 1.0 mm thick, 17-4 PH stainless |
| Nozzles | Four, each behind its own on/off valve; effective throat area 9.7 mm² each |
| Housing | Hexagonal, nozzle inlets on its faces, exhaust around the shaft. Design patent pending |
| Rotor inertia | 0.032 kg m² with shaft and generator rotor |
| Generator | 4-pole permanent-magnet machine and rectifier, 400 V DC at rated load |
| Rated electrical load | 3 kW in four switched branches of 750 W, drawn as constant power |
| Ballast | 40 Ω resistor on the DC bus, PWM switched (4 kW at 400 V) |
| Target speed | 23,000 rpm; band 22,000 to 24,000 rpm; overspeed trip 25,300 rpm |

What the three stages are worth at the target speed:

| Stage | Nozzles open | Steam, g/s | Shaft power, W | Electrical capacity, W |
|---|---|---|---|---|
| 1x | bottom | 13.8 | 1,270 | 1,060 |
| 2x | bottom, top | 27.4 | 2,500 | 2,210 |
| 3x | bottom, left, right | 40.4 | 3,680 | 3,230 |

Three nozzles carry the 3 kW rating with about 7 % in reserve. The stages are not exact multiples of one another because inlet pressure droops slightly as more steam is drawn (10.0 bar with one nozzle open, 9.7 bar with three), which is one reason the ECU measures inlet pressure and does not assume it.

The rotor stores 93 kJ at speed, about 27 seconds of rated shaft power. That much inertia is the reason on/off valves are workable at all: if the whole load disappears and nothing responds, speed rises at about 430 rpm per second, which leaves a valve with a 130 ms stroke plenty of time.

## 2. Why 23,000 rpm

The speed target is the first question for a machine like this, and the answer is not an aerodynamic optimum.

**How fast the steam is.** The spouting velocity `c0` is the speed an ideal nozzle would give the steam in expanding from inlet conditions to exhaust pressure:

```
c0 = sqrt( 2 * cp * T * (1 - (p_exhaust / p) ^ ((g-1)/g)) )
   = 877 m/s        for 10 bar abs, 200 C, exhaust to atmosphere
```

A real nozzle delivers a fraction of that. The reference design assumes a velocity coefficient of 0.85, so the jet arrives at 745 m/s.

**How fast the rim should be.** In the torque model of section 3 the discs take momentum from the jet in proportion to the difference between jet speed and rim speed. Gross power peaks where the rim moves at half the jet speed, 370 m/s. Drag power grows with the cube of speed and brings the peak of net power down to about 319 m/s.

**How fast the rim can be.** The peak hoop stress in a thin disc with a small central hole is

```
sigma = (3 + nu) / 4 * rho * u^2
```

For 17-4 PH stainless (7,800 kg/m³, yield near 1,000 MPa) that is 372 MPa at 241 m/s and 654 MPa at 319 m/s. The discs reach yield at about 395 m/s.

![Efficiency and disc stress against speed](img/sizing.png)

At a rim speed of 241 m/s, which is 23,000 rpm on a 200 mm disc, the model gives 22.5 % net efficiency against the isentropic power of the steam, 94 % of its best. Disc stress is 37 % of yield, and 45 % at the overspeed trip. Going to the efficiency peak would gain about seven percent in efficiency and raise stress by 76 %. The target is set where the efficiency curve has started to flatten and the stress curve has not yet taken the margin away.

The target is a rim speed, so it scales inversely with disc diameter:

| Disc diameter | Speed for 241 m/s at the rim |
|---|---|
| 150 mm | 30,700 rpm |
| 200 mm | 23,000 rpm |
| 250 mm | 18,400 rpm |
| 300 mm | 15,300 rpm |

Two points of comparison from the literature. Tesla's 200 horsepower steam turbine of 1911 ran 18-inch discs at 9,000 rpm, a rim speed of 215 m/s. Recent experimental work reports overall isentropic efficiencies from under 10 % for simple builds to a little under 50 % for a carefully developed 5 kW rig, with nozzle losses the largest single item; the 22.5 % assumed here sits in the middle of that range.

**The runaway speed is not survivable.** With no load, the model's rotor settles at 47,000 rpm on one nozzle and 59,000 rpm on three. The discs yield at about 37,700 rpm. This machine is efficient only near a speed from which an uncontrolled acceleration ends in a burst rotor, and that is why section 10 is as long as it is.

## 3. Plant model

`sim/plant.py` is the model the controller is tested against. The equations are below so that the simplifications are visible. Superheated steam is treated as an ideal gas with `g = 1.30` and `R = 461.5 J/(kg K)`.

**One nozzle.** Above an inlet pressure of about 1.9 bar the nozzle is choked and its flow depends only on upstream conditions:

```
mdot_1 = Cd*A * p / sqrt(R * T) * 0.667
v_jet  = 0.85 * c0(p, T)
```

**Valves.** Each nozzle valve has a 30 ms dead time and a 100 ms stroke. Flow through a part-open valve is proportional to its travel. The open-limit switch makes at 90 % travel. The main stop valve upstream closes in 100 ms.

**Steam supply.** Inlet pressure is boiler pressure less a drop proportional to the square of total flow (0.3 bar with three nozzles open). The pressure transducer is at the inlet, upstream of the stop valve. The temperature sensor sits in a thermowell with a 3 s time constant.

**Turbine torque.** The discs are treated as a device that recovers a fixed fraction `eps` of the change in the steam's angular momentum between the jet and the rim:

```
T_turbine = eps * r_o * (v_jet - w * r_o) * sum of mdot over open nozzles
```

This is the Euler turbine equation with one empirical coefficient (`eps = 0.75`). It gives a torque that falls linearly with speed at a fixed number of nozzles, which is the shape disc turbines are reported to have. A real rotor's `eps` varies with flow and speed, and partial admission has losses of its own; that is covered by the robustness study, not by a more elaborate model.

**Drag** from bearings and disc friction:

```
T_drag = c0 + c1 * w + c2 * w^2          (180 W at 23,000 rpm)
```

**Generator and loads.** The machine and rectifier are a DC source `k_e * w` behind a resistance. The loads draw constant power, as a converter or inverter does, and the ballast is a resistor switched at duty `d`:

```
V_bus * (1 + R_s * d / R_ballast) = k_e * w - R_s * P_load / V_bus
T_gen = k_e * (P_load / V_bus + d * V_bus / R_ballast)
```

A constant-power load draws more current as voltage falls. If the bus falls below 280 V the load's converter cuts out, and comes back above 340 V.

**Rotor:**

```
J * dw/dt = T_turbine - T_gen - T_drag
```

**Speed signal.** A zero-crossing detector on one generator phase gives two edges per revolution, stamped to the microsecond at the instant the rotor crosses.

## 4. Torque in whole steps

A throttle valve matches a turbine to its load by destroying supply pressure. Large steam turbines avoid that with nozzle governing: the first-stage nozzles are divided into groups, each with its own valve, and the valves open in sequence. Efficiency is best at the valve points, where every valve is either shut or wide open, and falls away between them while one valve is part open.

This machine has only valve points. There is no part-open valve, so every open nozzle always sees full inlet pressure and runs choked. The efficiency argument is the same one the large machines make; the difference is that here nothing covers the gap between one valve point and the next.

The ECU therefore measures the load in the turbine's own unit. From inlet pressure and temperature it computes the torque `T_1` that one open nozzle produces at the target speed (`ecu_steam.c`), and expresses the shaft load as a number of nozzles:

```
load_units = (generator torque from load current + drag at target speed) / T_1
```

A load of 1.4 needs more than one nozzle and less than two. Everything in the scheduler is a decision about that number. Because `T_1` is recomputed from the measured steam, the same electrical load is 2.1 nozzles at 10 bar and 2.9 at 7 bar, and the scheduler follows without being told.

Two properties of the choked nozzle matter for what comes next:

- **The steam a stage uses is fixed.** With n nozzles open the flow is n times `mdot_1`, whatever the rotor or the generator are doing. Speed control cannot change steam consumption between stages. Only the stage, or the fraction of time spent on it, can.
- **A stage is self-limiting only on the fast side.** On the side of the power curve this machine runs on, a constant-power load is slowly unstable: if speed sags, the turbine makes less power while the load takes the same, and the sag grows. With 93 kJ in the rotor the time constant is over a minute, so it is easily controlled, but it means a stage that is short of torque will not find its own equilibrium. Something has to act.

## 5. The stage scheduler

`ecu_stage.c` holds a number of nozzles `n` and one of two policies.

### 5.1 HOLD

HOLD opens the smallest whole number of nozzles that carries the load with a reserve, and leaves them open.

```
step up    when  load_units > n * (1 - reserve)                         at once
step down  when  load_units < (n - 1) * (1 - reserve - hysteresis)      for 2 s
```

with `reserve = 4 %` and `hysteresis = 8 %`. Stepping up is immediate because a turbine short of torque can stall. Stepping down waits because being one nozzle over costs only steam. The two thresholds are 8 % of a nozzle apart, so a load sitting on a boundary, or a noisy measurement of one, does not toggle.

The surplus goes to the ballast, which holds speed on the target with a PI loop (section 8). Speed deviation on a steady load is a few rpm, and no valve moves.

Because the scheduler acts on load current and not on speed, a load step changes the stage within the valve's stroke time, before the speed has moved. If more than one whole nozzle of surplus appears (a load rejection), the scheduler drops straight to one above what is needed and takes the last step through the slow path.

### 5.2 ECONOMY

ECONOMY alternates between the two stages either side of the load.

```
at the lower turn-round (22,400 rpm), if n nozzles are not enough:   n = ceil(load_units)
at the upper turn-round (23,600 rpm), if n nozzles are too many:     n = floor(load_units)
between them:                                                        nothing
```

On the low stage the rotor gives up kinetic energy to the load; on the high stage it takes it back. The ballast does nothing unless speed passes a ceiling just above the upper turn-round.

The energy the rotor exchanges per half-cycle is fixed by the two turn-round speeds:

```
dE = J/2 * (w_hi^2 - w_lo^2) = 9.7 kJ
```

and the time a full cycle takes is that energy divided by the power mismatch on each side:

```
period = dE / surplus + dE / deficit  >=  4 * dE / P_1  =  31 s
```

with `P_1` the shaft power of one nozzle, 1.25 kW. The shortest period is at a load exactly halfway between two stages. Near a stage it is minutes. The measured shortest in validation is 34 s.

That bound is the property that makes pulsing safe to offer. A valve can only move when the rotor arrives at a turn-round speed, and the rotor cannot get from one to the other faster than its inertia allows. No pattern of load can shorten it.

### 5.3 Which to use

| | HOLD | ECONOMY |
|---|---|---|
| Speed | on target, within a few rpm | saws across 1,200 rpm, inside the band |
| Bus voltage | steady | follows speed, about ±3 % |
| Steam | whole stages: up to one nozzle wasted | follows the load |
| Valve operations on a steady load | none | about 20 to 120 an hour below two nozzles; up to 310 between two and three, capped at 240 by the budget |
| Ballast | dissipates continuously | idle |

![Steam against load for the two policies](img/policy_sweep.png)

At half load ECONOMY uses 31 % less steam than HOLD, and 86 % less with no load at all, where HOLD keeps one nozzle open into the ballast and ECONOMY opens it for a few seconds a minute. At loads just under a stage the two are nearly the same.

Pulsing between two and three nozzles costs three valve openings a cycle (LEFT and RIGHT on the way up, TOP on the way back) where the lower pairs cost one. Around 2.7 kW that is more than the default budget allows, so there the budget and not the rotor sets the pace, and the ballast takes what is left over.

ECONOMY is the default. HOLD is what the ECU falls back to whenever pulsing is not allowed: during a lockout, when the valve budget is spent, or if `economy_enable` is zero because the load needs a steady voltage or the valves are not rated for the duty.

## 6. Hunting

Hunting is a limit cycle the designer did not choose. On this machine it has a specific cause: a governor that tries to hold one speed using only the nozzle valves. Between stages there is no number of nozzles at which that speed is an equilibrium, so the governor alternates between one too few and one too many at whatever rate its dead band and the valve lag allow. Tightening the dead band makes it faster.

The speed-chasing governor in `sim/runner.py` is that design, with a ±100 rpm dead band. On a steady 1.5 kW it operates a valve about every 0.6 s.

![A flickering load under the naive governor and under HOLD](img/hunting.png)

The ECU's defences, in the order they act:

1. **HOLD decides on load, not speed.** The controller does not see the consequences of its own valve movements in the quantity it decides on, so there is no loop to oscillate.
2. **Asymmetric thresholds and a delay** (section 5.1). A load on a boundary stays on the higher stage.
3. **The load estimate must settle before a jump.** A load step takes a few filter time constants to arrive; acting halfway would open valves that are closed again a moment later.
4. **Reversal counting.** A load that really does cross a boundary repeatedly will move the stage each time. Three reversals inside a minute, each after less than 0.6 of a nozzle of load change, start a lockout during which the stage cannot step down. The first lockout is 30 s and each repeat doubles it, to a limit of 10 minutes; five quiet minutes reset it. A load that swings by more than 0.6 of a nozzle is being followed, not hunted, and does not count.
5. **ECONOMY moves valves only at the turn-round speeds** (section 5.2), which puts a physical lower bound on its period.
6. **Pulse supervision.** If two successive ECONOMY pulses come round in under 20 s, something is not as modelled (a much lighter rotor, a wrong constant), and ECONOMY suspends itself for two minutes.
7. **A valve budget.** Each valve opening is drawn from a token bucket that refills at `valve_ops_per_hour` (240) and holds at most `valve_ops_burst` (12). A discretionary pulse that the bucket cannot pay for in full is not started; the ballast ceiling holds speed until it can. Stepping up to carry a load is never refused.

Is a state that toggles ever acceptable? Yes, on three conditions: its period is bounded below by something physical, its total is bounded by a budget, and the speed excursion it causes is inside the band by a margin. ECONOMY meets all three by construction. A valve rated for a million operations lasts about six months of continuous running at the budget, and the budget is one number in the configuration.

## 7. Valves

**Patterns.** The stages are the sets of nozzles that load the rotor evenly:

![The three stages](img/patterns.png)

The fourth valve exists so that two nozzles can be opposite each other; it is not a fourth stage. All four are open together only for a moment during a change.

**Make-before-break.** A change from two nozzles to three closes TOP and opens LEFT and RIGHT. The new valves are commanded first; the old one is released when their limit switches report open, or after 500 ms. For a fraction of a second more nozzles are open than either pattern needs, and the ballast takes the surplus. The other order would put the turbine on one nozzle in mid-change, under a load that needs more than two.

**Failed closed.** A valve commanded open whose limit switch does not make within 350 ms is marked failed. The pattern table has a preference order for each number of nozzles, and the sequencer takes the first entry that avoids failed valves: if LEFT fails, three nozzles become bottom, top and right; if TOP fails, two become left and right. The machine keeps running with a warning. Unbalanced fallback patterns load the bearings sideways and are a reason to stop at the next opportunity, not to trip.

**Stuck open.** A valve commanded closed whose switch still reports open cannot be designed around: the ECU has lost the ability to take that steam away. It trips, and the main stop valve closes.

**Wear.** BOTTOM is open in every stage and almost never operates. TOP operates on every change between one and two nozzles and on every change between two and three. The ECU counts openings per valve and reports them.

## 8. Ballast

The ballast resistor is the continuous actuator in a system whose main actuators are binary. It responds within one control period.

```
P_ballast = feed-forward + Kp * (w - w_set) + Ki * integral(w - w_set)
duty      = P_ballast * R_ballast / V_bus^2
```

In HOLD the setpoint is the target speed and the feed-forward is the surplus the open nozzles are expected to make over what the load is taking, computed from the same steam map and the valve limit switches. In ECONOMY the setpoint is 150 rpm above the upper turn-round and there is no feed-forward, so the ballast is a ceiling that the pulsing normally never touches. During run-up it is what stops the speed at the target.

The load current is measured downstream of the ballast on purpose. If ballast current were counted as load, the scheduler would add a nozzle to carry the ballast.

The resistor is sized for 4 kW, more than three nozzles can make, so that it can absorb a full load rejection while the valves close and brake the rotor after a trip. In HOLD it dissipates up to one nozzle's power continuously and has to be cooled accordingly. A diversion load that does something useful with the heat, such as preheating feedwater, would serve as well.

## 9. Speed measurement

Speed comes from the generator's electrical frequency. A zero-crossing detector on one phase gives one edge per pole pair per revolution; an interrupt counts edges and records the timer value at the latest one. The control loop averages over a window of at least 5 ms:

```
rpm = 60e6 * edges_in_window / (pole_pairs * microseconds_from_first_edge_to_last)
```

Measuring edge to edge gives a resolution set by the timer, about 5 rpm at 23,000 rpm with a 1 µs timer. All differences are taken in unsigned 32-bit arithmetic, so the timer wrapping every 71.6 minutes is harmless (REQ-19).

What makes the number fit to trip on:

- A sample that differs from the last accepted one by more than 600 rpm is an outlier. The rotor cannot change speed that fast, so it is a false or missing edge, and it is ignored.
- If outliers keep agreeing with each other for eight windows (40 ms), the new level is accepted. The run has to be that long because one false edge in a window shifts the reading by the same amount every time, so a short burst of noise yields windows that agree and are all wrong.
- While no edge arrives, the reported speed is capped by the speed at which eight edges would already have arrived. A stalling rotor therefore reads as slowing, and one or two missing edges change nothing.
- After the standstill timeout the next edge is only a reference. A period that spans a stop is never turned into a speed.
- More than 40 outliers in a second is a fault in its own right.

The generator's voltage is an independent measure of the same speed, because a permanent-magnet machine's EMF is proportional to speed and `EMF = V_bus + R_s * I_total`. The ECU compares the two continuously. Edge-level filtering cannot catch a signal that is clean and consistent but wrong, such as a detector firing on every other crossing; the voltage comparison catches it in a quarter of a second (REQ-16).

## 10. Protection

Protection is layered, and each layer is tested with the layers in front of it disabled (REQ-13 removes the ballast, the valve monitor and the voltage cross-check to exercise the overspeed trip alone).

| Failure | What happens without protection | Detection | Response |
|---|---|---|---|
| Load rejected | Speed rises at 430 rpm/s | Load current drops | Nozzles close; ballast absorbs the surplus meanwhile |
| Nozzle valve stuck open | Steam the ECU cannot remove | Limit switch disagrees with command, 0.35 s | Trip |
| Nozzle valve fails closed | Short of torque, lopsided admission | Limit switch disagrees with command, 0.35 s | Fall back to another pattern, warn |
| Overspeed, any cause | Rotor burst | Two consecutive speed samples at 25,300 rpm | Trip |
| Speed signal lost | Scheduler reads zero speed and opens nozzles | No edge for 50 ms while above 3,000 rpm | Trip |
| Speed signal noisy | False readings | Outlier rate | Ignored up to a limit, then trip |
| Speed signal reads low | Scheduler adds nozzles at a speed that is already correct | Disagreement with generator voltage, 0.2 s | Trip |
| Speed signal dead and steam on | No speed information at all | Generator voltage above the equivalent of 26,450 rpm | Trip |
| Steam sensor open, shorted or NaN | Wrong stage thresholds | Out of range for 50 ms | Trip; actuator commands stay in range meanwhile |
| Inlet overpressure | Housing and valves beyond rating | Above 13 bar for 50 ms | Trip |
| Wet steam at start | Water into a rotor at speed, erosion | Superheat under 5 K | Start refused |
| Steam cools while running | As above, gradually | Superheat under 3 K | Warning |
| Rotor does not turn on start | Steam wasted, or a seized rotor | No rotation 5 s after admission | Trip |
| Demand exceeds three nozzles | Speed falls out of the band, load converter cuts out | Scheduler at its limit and speed 500 rpm low | Shed load |
| Steam supply collapses | As above, then stall | Shedding exhausted and speed below 18,000 rpm for 3 s | Trip |

A trip closes the main stop valve and all four nozzle valves, opens every load contactor and applies the ballast at full duty. It is latched. Reset needs the operator's acknowledgement, no run request, no e-stop and a rotor at standstill. If the trip was a speed-signal fault the ECU cannot know the rotor has stopped, so it waits out a fixed hold time before a reset is accepted.

Every control period starts with all outputs at their safe values. A state has to assign something else explicitly, so a path through the state machine that forgets an output fails safe.

### What this does not protect against

All of the above runs on one processor. A rotor that can burst also needs an overspeed trip that does not depend on that processor or its software: a separate frequency-to-trip circuit on its own pickup, wired directly to the main stop valve. The stop valve output here is meant to be in series with that circuit, not instead of it. A hardware watchdog should drop the stop valve if the control loop stops running. The housing has to contain a disc failure regardless.

The stress figures in section 2 come from the thin-disc formula with a small bore. Exhaust ports and through-bolt holes raise the real stress, and steam temperature lowers the material's strength. They justify where the trip threshold is; they are not a rotor qualification.

## 11. Load management

Branches have a fixed priority. Branch 0 is shed last.

A branch is shed when all available nozzles are open, the load is more than they can carry, and speed is 500 rpm low for 150 ms, or at once if speed falls below 22,050 rpm. A branch is reconnected when speed is back inside the working range and the spare capacity the scheduler reports exceeds 1.25 times the branch's rating for 3 seconds.

If a reconnected branch has to be shed again within 5 seconds, the wait before the next attempt doubles, up to 48 seconds. At start the same logic connects the branches one at a time, 250 ms apart.

## 12. States

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> STANDBY: 100 ms
    STANDBY --> SPINUP: run request, steam fit for 1 s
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

In SPINUP the rotor runs up on the opposed pair of nozzles with no load connected, which takes about a minute, and the ballast stops it at the target. Steam is admitted only if inlet pressure is above 4 bar and superheat above 5 K, on both the raw and the filtered readings, continuously for a second.

Braking after a stop or a trip is by the ballast and takes about three minutes from full speed; a 93 kJ rotor does not stop quickly.

## 13. Limits

Things a reader should know before trusting the numbers further than they go.

- **Nothing here has run on hardware.** The plant model is physically motivated and deliberately richer than the controller's own model, but it is still a model.
- **The turbine torque law is one coefficient.** Real momentum transfer depends on flow rate, speed ratio and disc spacing, and partial admission (one nozzle of four) has losses that full admission does not. The robustness study varies the coefficient by ±13 % between runs but not within a run. On a rig, how much it moves across the three stages decides how far the stage thresholds can be trusted without the speed backstops.
- **The controller does not learn.** If the real nozzle is worth 10 % less than the configured one, the scheduler's thresholds are 10 % off and the speed backstops do the correcting. Estimating nozzle torque online from the rise and fall rates in ECONOMY would remove that, and is the obvious next step.
- **Steam is an ideal gas here.** Near saturation, and through a nozzle where it may begin to condense, it is not. The saturation-temperature fit is good to 3 K, which is why the superheat thresholds are 5 K and 3 K and not finer.
- **Valve life is assumed, not known.** The budget of 240 operations an hour is a placeholder until a valve is chosen. Pulsing also cycles the valve bodies thermally, which is not modelled.
- **The generator is a DC equivalent.** Rectifier commutation, ripple and bus capacitance are not modelled.
- **Efficiency figures are relative.** The 22.5 % is an assumption that fixes the nozzle size for 3 kW. The comparisons between policies do not depend on it; the absolute steam rates do.
- **Thermal behaviour is not modelled.** There is no warm-up, no condensate, and no differential expansion between rotor and housing. A real start sequence would drain and warm the casing before running up.

## 14. Hardware port

The core is written to be dropped behind a board support layer. Nothing below exists in this repository yet.

| Core needs | Typical source on a Cortex-M class microcontroller |
|---|---|
| `now_us` | 32-bit timer at 1 MHz, free running |
| `tach_edge_count`, `tach_last_edge_us` | Comparator on one generator phase into an input capture; the interrupt increments a counter and stores the capture value |
| `steam_pa`, `steam_temp_k` | Pressure transducer (through a siphon) and thermocouple or RTD at the inlet, via ADC |
| `bus_v`, `load_a` | Isolated voltage and current sensing on the DC bus, load current downstream of the ballast |
| `valve_open_mask` | Four open-limit switches on GPIO |
| `valve_mask` | Four GPIOs to solenoid drivers |
| `ballast_duty` | PWM to a low-side switch |
| `trip_valve_open` | GPIO to a fail-closed main stop valve, in series with an independent overspeed circuit |
| `load_enable_mask` | GPIOs to contactors or solid-state switches |
| 1 kHz tick | Timer interrupt or RTOS task: read inputs, `ecu_step()`, write outputs, kick the watchdog |

The edge count and the capture value must be read as a consistent pair, with the capture interrupt masked for the two reads.

Before the first run under control, the model constants in `ecu_config_t` should be replaced with measured ones:

1. **Nozzle constant.** With the rotor locked, open one nozzle at several inlet pressures and measure steam flow (condensate weight over time). The slope against `p / sqrt(T)` is `nozzle_k`. Repeat for each nozzle; they should agree.
2. **Drag.** Run up, shut the steam off and record the run-down with the generator open-circuit. Deceleration times inertia gives the drag curve.
3. **Momentum transfer and jet velocity.** On one nozzle, at several steady ballast loads, record speed and generator torque. Torque against speed is a straight line; its slope and intercept give `momentum_eff` and `nozzle_velocity_coeff`. Repeat on two and three nozzles: the difference between stages is the partial-admission effect the model ignores.
4. **Valves.** Time each valve's opening and closing against its limit switch. These set `valve_fault_ms` and `valve_overlap_max_ms`.
5. **Generator.** Open-circuit voltage against speed gives `gen_kt_nm_per_a`; voltage droop under ballast load gives `gen_rs_ohm`.
6. **Inertia.** From the run-down in step 2 with a known ballast load added. It sets the ballast gains and predicts the ECONOMY period, which is then checked against the first pulses.

## 15. Background reading

- N. Tesla, "Turbine", US Patent 1,061,206, 1913.
- ["The Tesla Steam Turbine"](https://teslauniverse.com/nikola-tesla/articles/tesla-steam-turbine), 1911 article reproduced by Tesla Universe: 18-inch discs, 9,000 rpm, 200 horsepower.
- W. Rice, "An analytical and experimental investigation of multiple-disk turbines", *Journal of Engineering for Power* 87(1), 1965.
- S. Sengupta and A. Guha, "A theory of Tesla disc turbines", *Proc. IMechE Part A* 226(5), 2012.
- [Doctoral thesis on a 5 kW Tesla turbine test facility](https://athene-forschung.unibw.de/doc/147943/document.pdf), Universität der Bundeswehr München.
- [Doctoral thesis on Tesla expanders for micro power generation](https://tesidottorato.depositolegale.it/bitstream/20.500.14242/66763/1/phdunige_4467070.pdf), University of Genoa.
- US Patent 4,940,383, "System for admitting steam into a turbine": partial-arc admission and valve points.
- K. J. Åström and R. M. Murray, *Feedback Systems*, Princeton University Press. Chapters on PID control and anti-windup.
