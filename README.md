# Tesla turbine ECU

A speed governor for a small Tesla (bladeless disc) turbine driving a generator. As electrical loads switch on and off, the controller meters the air flow so that the turbine makes exactly the torque the generator is taking, and the shaft stays in the narrow speed band where the turbine is efficient and the bus voltage is right.

The controller is written in portable C99 with no heap, no globals and no hardware access, so the object code that would run on a microcontroller is the same code that is tested here. It is exercised against a physics model of the air path, turbine, rotor, generator and loads, and every requirement is checked automatically on each commit.

**Status: validated in simulation (software-in-the-loop). It has not been run on hardware.** The reference turbine is a paper design, and the numbers below describe how the control logic behaves against a model of it. [What the model leaves out](docs/design.md#9-limits) is written down.

![The same 90 seconds of load switching with and without the controller](docs/img/benchmark.png)

With the valve fixed at its full-load opening, every load that switches off sends the turbine above its overspeed threshold and takes the 48 V bus to 64 V. With the ECU in the loop, speed stays between 19,935 and 20,059 rpm through the same sequence.

## The problem

A Tesla turbine has no blades. Air leaves a nozzle tangentially, spirals inward between closely spaced discs and drags them round by friction. At a fixed air flow its torque falls roughly in a straight line with speed, from a maximum at standstill to zero when the disc rim is moving as fast as the jet. Power, and with it efficiency, peaks about halfway along that line and falls away on both sides.

That shape has two consequences for a generator set. The efficient speed is a band, not a point, and it is set by the jet velocity and the disc diameter. And an unloaded turbine does not sit in that band: it accelerates towards the jet speed, which for the reference design is about 37,000 rpm against a target of 20,000. Holding the band while the electrical load changes means changing the air flow every time the load changes, quickly, and having an answer for the cases where that is not enough.

## How it works

```mermaid
flowchart LR
    subgraph ECU["ECU, 1 kHz"]
        direction LR
        SPD["Speed loop<br/>PI on speed error"] --> SUM(("+"))
        FF["Feed-forward<br/>generator torque from load current,<br/>plus modelled drag"] --> SUM
        SUM -->|torque demand| MAP["Turbine map<br/>torque to plenum pressure"]
        MAP -->|pressure setpoint| PRS["Pressure loop<br/>inverse valve map + PI trim"]
    end
    PRS -->|valve command| VALVE["Proportional valve"]
    VALVE --> PLENUM["Plenum and nozzle"]
    PLENUM --> TURB["Disc turbine and rotor"]
    TURB --> GEN["Generator and DC bus"]
    GEN --> LOADS["Switched loads"]
    TURB -. tachometer .-> SPD
    PLENUM -. plenum pressure .-> PRS
    LOADS -. load current .-> FF
```

The governor is a cascade. The outer loop turns speed error into a torque demand. Most of that demand does not come from the error at all: the generator's torque is known from the load current the moment a load switches, so it is fed forward and the air is already on its way before the speed has moved. The PI term only removes what the model gets wrong.

The torque demand is converted to a plenum pressure using the one property that makes this turbine easy to meter. Above about 1.9 bar absolute the nozzle is choked, so mass flow is proportional to plenum pressure and the jet leaves at a fixed velocity. At a given shaft speed, torque is therefore proportional to plenum pressure:

```
torque = eps * r_o * k_nozzle * (v_jet - w * r_o) * p_plenum
```

The inner loop then holds that pressure with the valve, using an inverse compressible-flow map of the valve so that the loop behaves the same at 2 bar as at 7 bar and a sagging supply is corrected before it shows up as a speed error.

Around the governor sit the parts that deal with the cases where more air is not the answer:

- **Load management.** When demand exceeds what the supply can deliver, the lowest-priority branches are shed and reconnected only when there is measured spare capacity, with a back-off so that a load which cannot be carried is not retried every few seconds.
- **Dump resistor.** Acts within one control period, which the air path cannot, and takes the top off a load rejection while the plenum empties.
- **Protection.** Overspeed, loss of the tachometer, a noisy tachometer, a tachometer that reads consistently wrong (caught by comparing it with generator voltage), a stuck valve, failed pressure sensors, failure to start and e-stop all end in a latched trip with both valves closed.
- **Sequencing.** A state machine for start, run, stop and fault, in which every state begins from safe outputs.

[docs/design.md](docs/design.md) derives the model, explains each design decision and lists what is not covered.

## What is verified

Each requirement below is a closed-loop simulation with pass limits, run by `make test` and in CI. [docs/validation.md](docs/validation.md) has the measured values and a plot for each.

| | Requirement | Measured |
|---|---|---|
| REQ-01 | Start from standstill to full load within 20 s, at most 2 % overshoot | 14.0 s, 1.3 % |
| REQ-02 | Steady-state error within 20 rpm from 0 to 100 % load | under 1 rpm |
| REQ-03 | Load steps of 50 % of rating: within 200 rpm, settled in 1.5 s | 65 rpm, 0.16 s |
| REQ-04 | Full load removed or applied in one step: stay inside the band | 144 rpm from target |
| REQ-05 | Demand at 150 % of rating: shed by priority, stay inside the band | 434 rpm from target, one branch shed |
| REQ-06 | Supply pressure falls from 8 to 4.5 bar: stay inside the band | 513 rpm from target |
| REQ-07 | Valve seizes open, then load is removed: trip before overspeed | tripped in 0.43 s at 20,726 rpm |
| REQ-08 | Overspeed trip acts within 15 ms of 23,000 rpm | 8 ms, 11 rpm above threshold |
| REQ-09 | Tachometer signal lost: trip within 60 ms | 48 ms |
| REQ-10 | Tolerates 5 false edges per second and 1 % missing edges | no fault, 9 rpm deviation |
| REQ-11 | Tachometer reads half speed: caught before speed leaves the band | tripped in 0.22 s at 20,143 rpm |
| REQ-12 | Stop and e-stop make outputs safe in the same control period | yes |
| REQ-13 | Holds across 50 random plants and with loop gains halved or doubled | worst case 113 rpm on 50 % steps |
| REQ-14 | Unaffected by the 32-bit microsecond timer wrapping | yes |
| REQ-15 | Target speed is within 3 % of peak efficiency from half load upward | within 2 % |

The robustness study earned its place. The first tuning passed every nominal test and then oscillated at about 2 Hz on more than a third of the randomly drawn plants. The cause was the integrator in the pressure loop interacting with the speed loop when the valve was slower or the plenum larger than modelled. [The design note](docs/design.md#44-tuning-and-what-the-robustness-study-found) describes the fix.

## Running it

You need a C compiler, `make` and Python 3.10 or newer.

```sh
pip install -r requirements.txt
make test        # builds the controller and runs every check (about two and a half minutes)
make report      # re-runs the scenarios, regenerates docs/validation.md and the figures
make sanitize    # the same tests against an undefined-behaviour sanitizer build (Linux; CI runs it)
```

To try your own scenario:

```python
from sim.runner import Scenario, run
from sim.validation import level, profile

demand = profile([(0.0, level(0.3)), (2.0, level(0.9))])      # 30 % load, then 90 % at t = 2 s
result = run(Scenario("my_step", 6.0, demand=demand))
print(result["rpm"].min(), result["rpm"].max())
```

## Layout

```
firmware/include/ecu.h      public interface: inputs, outputs, configuration, step function
firmware/src/ecu.c          state machine and reference configuration
firmware/src/ecu_governor.c speed loop, turbine map, pressure loop, valve map
firmware/src/ecu_tach.c     speed from tachometer edges, outlier rejection
firmware/src/ecu_loads.c    load shedding, reconnection, dump resistor
firmware/src/ecu_protect.c  fault monitors
sim/plant.py                air path, turbine, rotor, generator, loads, sensors
sim/runner.py               closed-loop simulation of the compiled controller
sim/validation.py           requirements and the cases that verify them
sim/report.py               figures and docs/validation.md
tests/                      unit tests and the requirement tests
docs/design.md              design note
docs/validation.md          generated validation report
```

## Putting it on hardware

The core needs four things from a board support layer: a free-running microsecond timer, an input-capture interrupt that counts tachometer edges and stamps the latest one, four analog readings and one position feedback, and a 1 kHz tick that fills `ecu_inputs_t`, calls `ecu_step()` and writes `ecu_outputs_t` to a valve driver, a PWM channel, a solenoid and four contactors. [The design note](docs/design.md#10-hardware-port) lists the details and the identification tests that replace the model constants with measured ones.

## References

Background on the turbine. The lumped torque model used here is a deliberate simplification and is not taken from any of them.

- N. Tesla, "Turbine", US Patent 1,061,206, 1913.
- W. Rice, "An analytical and experimental investigation of multiple-disk turbines", *Journal of Engineering for Power* 87(1), 1965.
- G. P. Hoya and A. Guha, "The design of a test rig and study of the performance and efficiency of a Tesla disc turbine", *Proc. IMechE Part A: Journal of Power and Energy* 223(4), 2009.
- S. Sengupta and A. Guha, "A theory of Tesla disc turbines", *Proc. IMechE Part A: Journal of Power and Energy* 226(5), 2012.

## License

MIT. See [LICENSE](LICENSE).
