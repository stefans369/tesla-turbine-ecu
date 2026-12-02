<p align="center">
  <img src="docs/img/tesla-turbine-llc.png" alt="Tesla Turbine LLC" width="420">
</p>

# Tesla turbine generator set ECU

The control unit for a 3 kW steam Tesla turbine generator set with staged nozzle admission. Four on/off steam valves feed four nozzles around the rotor. The ECU decides how many are open, and which, so that the turbine carries a changing electrical load while the rotor stays in a narrow, fast speed band and the steam always enters symmetrically.

The controller is written in portable C99 with no heap, no globals and no hardware access, so the object code that would run on a microcontroller is the same code that is tested here. It is exercised against a physics model of the steam path, turbine, rotor, generator and loads, and twenty requirements are checked automatically on every commit.

**Status: validated in simulation (software-in-the-loop). It has not been run on hardware.** The reference machine's numbers are design assumptions, stated in [the design note](docs/design.md#1-the-machine) with [what the model leaves out](docs/design.md#13-limits).

<p align="center">
  <img src="docs/img/housing.png" alt="Turbine housing with inlet, pressure gauge and siphon" width="520">
</p>

**Patent pending.** The turbine housing shown above is the subject of a pending design patent application by Tesla Turbine LLC. The software in this repository is released under the MIT licence; the housing design, the company name and the logo are not. See [Licence and intellectual property](#licence-and-intellectual-property).

## The problem

A Tesla turbine has no blades. Steam leaves a nozzle tangentially, spirals inward between closely spaced discs and drags them round by friction. Two things about it shape everything the ECU does.

**It wants to run fast.** The jet from a steam nozzle is very fast, about 745 m/s for the reference steam conditions, and the discs take more of its energy the faster their rims move, up to a speed well beyond what a thin disc can safely run. The efficient speed is therefore the highest the rotor can hold with a proper margin. For 200 mm discs that is 23,000 rpm, set by disc stress and not by aerodynamics. An unloaded rotor with a nozzle open does not stop there: it accelerates toward a speed the discs would not survive.

**Its torque comes in whole steps.** The usual way to match a turbine to its load is a throttle valve, which wastes supply pressure and is exactly what this design avoids. Each nozzle here is either shut or wide open, running choked at full pressure, which is where a nozzle is efficient. That is nozzle governing, as large steam turbines do it, taken to its limit: the machine only ever sits at a valve point. The price is that torque is available as zero, one, two or three nozzles' worth and nothing in between, while the load can be anything.

So the control problem is not "open the valve a bit more". It is: given a load of, say, 1.4 nozzles, what do you do with the 0.4?

## Staged, symmetric admission

A jet on one side of the rotor pushes it sideways as well as round. The four valves are placed so that every stage is balanced: one nozzle, two opposite, or three at 120 degrees.

![The three stages](docs/img/patterns.png)

Moving between two and three nozzles means closing one valve and opening two others. The ECU opens the new valves first, waits for their limit switches, and only then releases the old one, so the turbine is never left short of torque in mid-change. If a valve fails closed, the ECU falls back to the best pattern that avoids it and keeps running derated. If a valve fails open, it trips.

## What to do with the fraction

There are two honest answers, and the ECU implements both.

**HOLD.** Open the next whole number of nozzles and leave them open. The turbine makes more than the load wants, and a ballast resistor on the DC bus burns the difference. Speed sits on the target and no valve moves while the load is steady. The cost is steam.

**ECONOMY.** Open and close the marginal nozzle so that the average flow matches the load. With one nozzle too few the rotor coasts down on its own inertia; with one too many it speeds up again. Speed saws slowly between two limits inside the band, and nothing is burnt in the ballast. The cost is valve operations.

![Steam against load for the two policies](docs/img/policy_sweep.png)

Because every open nozzle is choked, the steam a stage uses does not depend on what the ballast does. HOLD's surplus is not an extra loss on top of the stage; the steam was spent the moment the stage was chosen. The only way to use less is to choose fewer nozzles, or to have one open for part of the time.

### Hunting, and when it is acceptable

"RPM hunting" is what happens when a governor chases a speed it cannot hold: it adds a nozzle because speed is low, overshoots, removes it, undershoots, and toggles as fast as its own lag allows. With on/off valves and a load that sits between two stages, any controller that tries to hold one speed using the valves alone will do this, because the speed it wants does not exist.

ECONOMY is also a valve opening and closing in a cycle. The difference is that it is deliberate, bounded and paid for:

- In HOLD, stage decisions are made on measured electrical load, not on speed, so the controller is not reacting to the consequences of its own valves. Stepping up is immediate; stepping down needs the lower stage to be enough by a margin, for a time.
- Reversals are counted. A load that keeps crossing a stage boundary locks out stepping down, and the lockout doubles each time it has to be used again. A load that genuinely swings by more than half a nozzle is followed, not locked out.
- In ECONOMY, valves move only when the rotor reaches one of two turn-round speeds. Nothing the load does in between moves a valve, so the time between operations is set by rotor inertia. For the reference rotor that is never less than about half a minute.
- Every valve opening is drawn from a budget that refills at a fixed rate (240 an hour by default, about two million a year if it ran flat out). A pulse the budget cannot cover is not made, and the ballast takes the surplus until the budget recovers.
- If pulses ever come round faster than the rotor should allow, ECONOMY suspends itself and the ECU holds.

So the answer to "is hunting acceptable" is: uncontrolled, never; as a slow, budgeted pulse of one valve inside the band, yes, and it saves a third of the steam at half load and most of it at idle.

![Ten minutes of load switching under three governors](docs/img/benchmark.png)

<!-- benchmark:begin -->
| | Speed-chasing governor | ECU, HOLD | ECU, ECONOMY |
|---|---|---|---|
| Valve operations in 10 minutes | 700 | 23 | 24 |
| Speed range, rpm | 22,721 to 23,239 | 22,939 to 23,013 | 22,377 to 23,715 |
| Time inside the band | 100 % | 100 % | 100 % |
| Steam used, kg | 13.70 | 18.97 | 13.59 |
| Energy delivered to the loads, kWh | 0.302 | 0.302 | 0.302 |
| Steam per kWh delivered, kg | 45 | 63 | 45 |
| Energy burnt in the ballast, kWh | 0.000 | 0.120 | 0.000 |
<!-- benchmark:end -->

The speed-chasing governor in that comparison is the obvious thing to build first: add a nozzle when speed is 100 rpm low, remove one when it is 100 rpm high. It holds speed tightly, and at that rate a valve rated for a million operations lasts about ten days of running. ECONOMY uses the same steam with a thirtieth of the valve operations. HOLD uses about 40 % more steam and gives a speed that does not move. The brief spikes to four nozzles in the HOLD and ECONOMY traces are the make-before-break overlap during a change between two and three.

## Why 23,000 rpm

![Efficiency and disc stress against speed](docs/img/sizing.png)

Steam at 10 bar absolute and 200 °C expanding to atmosphere has a spouting velocity of 877 m/s. In the turbine model used here, net efficiency keeps rising with speed until about 30,500 rpm for a 200 mm disc. Stress in the disc rises with the square of speed. At 23,000 rpm the turbine gives 94 % of the model's best efficiency at 37 % of the disc's yield stress, and the overspeed trip at 110 % still sits below half of yield. Running at the efficiency peak would gain about seven percent and put the discs at 65 % of yield before any overspeed.

The target is a rim speed, about 240 m/s, so it scales with disc diameter: 30,700 rpm for 150 mm discs, 18,400 for 250 mm, 15,300 for 300 mm. Tesla's own 200 horsepower machine of 1911 ran 18-inch discs at 9,000 rpm, a rim speed of 215 m/s. `python -m sim.sizing --disc-mm 250` recomputes the numbers for another size.

## How the ECU is put together

```mermaid
flowchart LR
    subgraph IN["Measurements"]
        F["Generator frequency<br/>(shaft speed)"]
        E["Bus voltage,<br/>load current"]
        S["Steam pressure,<br/>temperature"]
        L["Valve limit<br/>switches"]
    end
    subgraph ECU["ECU, 1 kHz"]
        MAP["Steam map<br/>what one nozzle is worth now"]
        SCH["Stage scheduler<br/>HOLD or ECONOMY,<br/>anti-hunting, valve budget"]
        SEQ["Valve sequencer<br/>symmetric patterns,<br/>make-before-break, health"]
        BAL["Ballast trim<br/>PI on speed"]
        SHED["Load shedding<br/>by priority"]
        PROT["Protection<br/>overspeed, sensors, valves"]
    end
    S --> MAP --> SCH
    E --> SCH
    F --> SCH
    SCH --> SEQ
    L --> SEQ
    F --> BAL
    SCH --> SHED
    F --> PROT
    E --> PROT
    SEQ --> V["4 nozzle valves"]
    BAL --> R["Ballast resistor"]
    SHED --> C["Load contactors"]
    PROT --> T["Main stop valve"]
```

The **steam map** turns inlet pressure and temperature into the torque one open nozzle is worth at the target speed. Every scheduling decision is made in that unit, so when the boiler sags the stage thresholds move by themselves and a third nozzle comes in without the speed having to fall first. It also checks superheat: steam within 5 K of saturation is not admitted at start.

The **stage scheduler** measures shaft load in nozzles and applies whichever policy is selected. The **valve sequencer** turns a number of nozzles into a pattern and moves between patterns safely. The **ballast trim** does the fine control that on/off valves cannot, and catches a load rejection in one control period while the valves are still closing. **Load shedding** takes over when all three nozzles are open and the load still asks for more.

**Protection** is layered, and each layer is tested with the ones in front of it disabled: ballast, valve monitor, overspeed trip from generator frequency, and a backup overspeed trip from generator voltage that needs no speed signal at all. Speed is measured from the generator's frequency and cross-checked against its voltage, which catches a frequency signal that is clean but wrong. [The design note](docs/design.md#10-protection) has the full table and what it does not cover.

## What is verified

Each requirement is a closed-loop simulation with pass limits, run by `make test` and in CI. [docs/validation.md](docs/validation.md) has every measured value and a plot for most.

<!-- results:begin -->
| | Requirement | Measured |
|---|---|---|
| REQ-01 | Start | 63 s to RUN |
| REQ-02 | Steady load, HOLD | 2 rpm, 0 valve operations |
| REQ-03 | Steady load, ECONOMY | 31 % less steam at half load, 86 % less at no load; pulses 34 s apart or more |
| REQ-04 | Load steps | HOLD within 48 rpm; 7 valve operations for 5 steps |
| REQ-05 | Full-load swing | HOLD within 65 rpm of target |
| REQ-06 | Symmetric admission | transitions take 0.04 s; never below 2 nozzles in a 2-3 change |
| REQ-07 | No hunting, HOLD | 8 valve operations in 400 s (naive governor: 406) |
| REQ-08 | Bounded pulsing, ECONOMY | 16 valve operations in 400 s, inside the budget |
| REQ-09 | Valve fails closed | detected in 0.47 s, carried on with three nozzles |
| REQ-10 | Valve stuck open | tripped in 0.35 s |
| REQ-11 | Steam pressure sag | third nozzle added at 6.5 bar; speed within 13 rpm |
| REQ-12 | Wet steam | start refused at 181 C; warning raised when running steam cooled |
| REQ-13 | Overspeed trip | 14 ms, 34 rpm above threshold |
| REQ-14 | Speed signal lost | 51 ms |
| REQ-15 | Speed signal noise | no fault, 8 rpm deviation |
| REQ-16 | Speed signal reading low | tripped in 0.25 s |
| REQ-17 | Stop and e-stop | yes |
| REQ-18 | Robustness | worst case 62 rpm (HOLD), 821 rpm (ECONOMY) |
| REQ-19 | Timer wrap | yes |
| REQ-20 | Speed target | 94 % of peak efficiency at 45 % of yield |
<!-- results:end -->

Two findings from validation are worth knowing about, because they changed the design.

The speed measurement averages generator zero-crossings over a short window and rejects samples that jump further than the rotor can. The first version believed a new level once three rejected samples in a row agreed with each other. A burst of three false edges in 15 ms produced exactly that: three windows that agreed and were all wrong, a reading 5,700 rpm high, and a stage change in response. Agreement is now required for 40 ms, and the burst is a regression test.

With the plant's momentum transfer drawn 13 % below the controller's model, ECONOMY believed two nozzles were enough when they were not, and let speed fall until load shedding caught it. There is now a speed backstop between each turn-round point and the edge of the band, where speed alone overrides the model.

## Running it

You need a C compiler, `make` and Python 3.10 or newer.

```sh
pip install -r requirements.txt
make test        # builds the controller and runs every check (about two and a half minutes)
make report      # re-runs the scenarios, regenerates docs/validation.md, the figures and the tables above
make sanitize    # the same tests against an undefined-behaviour sanitizer build (Linux; CI runs it)
python -m sim.sizing    # where the reference design's numbers come from
```

To try your own scenario:

```python
from sim import ecu_binding as eb
from sim.runner import Scenario, run
from sim.validation import level, profile

demand = profile([(0.0, level(0.3)), (20.0, level(0.9))])     # 0.9 kW, then 2.7 kW at t = 20 s
result = run(Scenario("my_step", 120.0, demand=demand), cfg=eb.default_config(economy_enable=1))
print(result["rpm"].min(), result["rpm"].max(), result.valve_openings(), result.steam_kg())
```

## Layout

```
firmware/include/ecu.h      public interface: inputs, outputs, configuration, step function
firmware/src/ecu.c          state machine and reference configuration
firmware/src/ecu_stage.c    stage scheduler: HOLD, ECONOMY, anti-hunting, valve budget
firmware/src/ecu_valves.c   symmetric patterns, make-before-break, valve health
firmware/src/ecu_steam.c    steam map: nozzle flow, jet velocity, superheat
firmware/src/ecu_loads.c    ballast trim and load shedding
firmware/src/ecu_tach.c     speed from generator frequency, outlier rejection
firmware/src/ecu_protect.c  fault monitors
sim/plant.py                steam path, turbine, rotor, generator, loads, sensors
sim/runner.py               closed-loop simulation of the compiled controller
sim/sizing.py               reference design derivation
sim/validation.py           requirements and the cases that verify them
sim/report.py               figures, docs/validation.md and the generated tables here
tests/                      unit tests and the requirement tests
docs/design.md              design note
docs/validation.md          generated validation report
```

## Putting it on hardware

The core needs a board support layer that provides a free-running microsecond timer, an input capture on a generator phase zero-crossing, four analog readings, four limit-switch inputs, and a 1 kHz tick that fills `ecu_inputs_t`, calls `ecu_step()` and writes `ecu_outputs_t` to four valve drivers, a PWM channel, the main stop valve and the load contactors. [The design note](docs/design.md#14-hardware-port) lists the details, and the identification tests that replace the model constants with measured ones.

## References

Background on the turbine and on nozzle governing. The lumped torque model used here is a deliberate simplification and is not taken from any of them.

- N. Tesla, "Turbine", US Patent 1,061,206, 1913.
- ["The Tesla Steam Turbine"](https://teslauniverse.com/nikola-tesla/articles/tesla-steam-turbine), 1911 article reproduced by Tesla Universe: the 200 horsepower machine with 18-inch discs at 9,000 rpm.
- W. Rice, "An analytical and experimental investigation of multiple-disk turbines", *Journal of Engineering for Power* 87(1), 1965.
- S. Sengupta and A. Guha, "A theory of Tesla disc turbines", *Proc. IMechE Part A* 226(5), 2012.
- [Doctoral thesis on a 5 kW Tesla turbine test facility](https://athene-forschung.unibw.de/doc/147943/document.pdf), Universität der Bundeswehr München: measured isentropic efficiency just under 50 %, and the benefit of high rotational speed.
- [Doctoral thesis on Tesla expanders for micro power generation](https://tesidottorato.depositolegale.it/bitstream/20.500.14242/66763/1/phdunige_4467070.pdf), University of Genoa: nozzle losses as the largest share of the total, and a 3 kW prototype with a high-speed generator.
- US Patent 4,940,383, "System for admitting steam into a turbine": partial-arc admission and the definition of a valve point.

## Licence and intellectual property

The software in this repository (everything under `firmware/`, `sim/` and `tests/`) is released under the MIT licence. See [LICENSE](LICENSE).

The turbine housing design is the subject of a pending design patent application. The housing design, the name Tesla Turbine LLC and its logo are not covered by the MIT licence, and all rights in them are reserved.
