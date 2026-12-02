"""Plant model: steam supply, four valved nozzles, disc turbine, rotor,
generator, constant-power loads and ballast.

This is the thing the controller is tested against, so it deliberately
contains effects the controller's own model leaves out: valves that take time
to stroke, a steam chest whose pressure droops as nozzles open, a slow
temperature sensor, sensor noise, loads that drop out on undervoltage, and a
speed signal made of discrete generator zero-crossings with microsecond
timestamps.

docs/design.md walks through the equations.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

RPM = 2.0 * math.pi / 60.0   # rad/s per rpm
NUM_VALVES = 4


@dataclass
class PlantParams:
    # Steam (superheated, treated as an ideal gas)
    gamma: float = 1.30
    r_gas: float = 461.5               # J/(kg K)
    p_exhaust: float = 101325.0        # Pa, atmospheric exhaust
    line_drop_k: float = 1.84e7        # Pa per (kg/s)^2 between boiler and chest
    chest_tau: float = 0.03            # s
    # Turbine
    disc_radius: float = 0.100         # m
    momentum_eff: float = 0.75         # share of jet momentum transferred to the discs
    cda_nozzle: float = 9.712e-6       # m^2 effective throat area per nozzle
    velocity_coeff: float = 0.85       # jet velocity over spouting velocity
    # Rotor: 24 discs 200 mm x 1.0 mm in 17-4PH, shaft and generator rotor
    inertia: float = 0.0320            # kg m^2
    loss_c0: float = 0.010             # N m
    loss_c1: float = 4.0e-6            # N m s/rad
    loss_c2: float = 9.5e-9            # N m s^2/rad^2
    # Generator (4-pole PM machine and rectifier as a DC equivalent)
    k_e: float = 0.17853               # V s/rad, equal to N m/A
    r_source: float = 4.0              # ohm
    pole_pairs: int = 2                # speed signal edges per revolution
    # Loads: constant power (inverter or converter), branch 0 has the highest priority
    load_nominal_w: tuple = (750.0, 750.0, 750.0, 750.0)
    load_dropout_v: float = 280.0      # the load converter cuts out below this bus voltage
    load_restore_v: float = 340.0
    r_ballast: float = 40.0            # ohm
    # Valves
    valve_delay: float = 0.030         # s, pilot dead time
    valve_stroke: float = 0.100        # s, full travel
    valve_open_switch: float = 0.90    # open-limit switch makes at this travel
    stop_valve_stroke: float = 0.100   # s, main stop valve closing time
    # Sensors
    pressure_noise_pa: float = 2000.0
    temp_sensor_tau: float = 3.0       # s, thermowell
    temp_noise_k: float = 0.3
    current_noise_a: float = 0.02
    voltage_noise_v: float = 0.3

    # -- derived quantities ---------------------------------------------
    @property
    def cp(self) -> float:
        return self.gamma * self.r_gas / (self.gamma - 1.0)

    @property
    def psi_star(self) -> float:
        g = self.gamma
        return math.sqrt(g) * (2.0 / (g + 1.0)) ** ((g + 1.0) / (2.0 * (g - 1.0)))

    @property
    def nozzle_k(self) -> float:
        """One choked nozzle: mdot = nozzle_k * p / sqrt(T)."""
        return self.cda_nozzle * self.psi_star / math.sqrt(self.r_gas)

    def spouting_velocity(self, p: float, t: float) -> float:
        if p <= self.p_exhaust:
            return 0.0
        g = self.gamma
        return math.sqrt(2.0 * self.cp * t * (1.0 - (self.p_exhaust / p) ** ((g - 1.0) / g)))

    def jet_velocity(self, p: float, t: float) -> float:
        return self.velocity_coeff * self.spouting_velocity(p, t)

    def nozzle_flow(self, p: float, t: float) -> float:
        """Mass flow of one fully open nozzle (choked above about 1.9 bar abs)."""
        crit = (2.0 / (self.gamma + 1.0)) ** (self.gamma / (self.gamma - 1.0))
        if p <= self.p_exhaust:
            return 0.0
        r = self.p_exhaust / p
        if r <= crit:
            return self.nozzle_k * p / math.sqrt(t)
        g = self.gamma
        psi = math.sqrt(2.0 * g / (g - 1.0) * (r ** (2.0 / g) - r ** ((g + 1.0) / g)))
        return self.cda_nozzle * p / math.sqrt(self.r_gas * t) * psi

    def nozzle_torque(self, p: float, t: float, w: float) -> float:
        """Torque of one fully open nozzle at shaft speed w."""
        return (self.momentum_eff * self.disc_radius * self.nozzle_flow(p, t)
                * (self.jet_velocity(p, t) - w * self.disc_radius))

    def loss_torque(self, w: float) -> float:
        return self.loss_c0 + self.loss_c1 * w + self.loss_c2 * w * w

    def chest_pressure(self, p_boiler: float, t: float, open_area_units: float) -> float:
        """Steady chest pressure with a given number of nozzles open (line droop)."""
        a = open_area_units * self.nozzle_k / math.sqrt(t)
        if a <= 0.0 or self.line_drop_k <= 0.0:
            return p_boiler
        ka2 = self.line_drop_k * a * a
        return (-1.0 + math.sqrt(1.0 + 4.0 * ka2 * p_boiler)) / (2.0 * ka2)


@dataclass
class Actuation:
    valve_mask: int = 0
    stop_valve_open: bool = False
    load_mask: int = 0
    ballast_duty: float = 0.0


@dataclass
class PlantFaults:
    valve_fail_closed: dict = field(default_factory=dict)   # valve index -> time it stops opening
    valve_stuck_open: dict = field(default_factory=dict)    # valve index -> time it stops closing
    tach_dead_at_s: float | None = None      # no more edges reach the ECU
    tach_glitch_hz: float = 0.0              # false edges, mean rate
    tach_miss_prob: float = 0.0              # share of real edges that are lost
    tach_half_at_s: float | None = None      # from then on every other edge is lost


class Plant:
    def __init__(self, params: PlantParams | None = None, faults: PlantFaults | None = None,
                 seed: int = 0, timer_offset_us: int = 0):
        self.p = params if params is not None else PlantParams()
        self.faults = faults if faults is not None else PlantFaults()
        self.rng = random.Random(seed)
        self.timer_offset_us = timer_offset_us
        self.t = 0.0
        self.w = 0.0                         # rad/s
        self.theta = 0.0                     # rad
        self.p_chest = self.p.p_exhaust       # downstream of the stop valve
        self.p_inlet = self.p.p_exhaust       # upstream of it, where the transducer is
        self.temp_sensed = None
        self.valve_pos = [0.0] * NUM_VALVES
        self.valve_cmd_since = [0.0] * NUM_VALVES
        self.valve_cmd_last = [0] * NUM_VALVES
        self.stop_valve = 0.0
        self.load_dropped = False
        self.edge_count = 0
        self.last_edge_us = timer_offset_us & 0xFFFFFFFF
        self._edge_angle = 2.0 * math.pi / self.p.pole_pairs
        self._next_edge = self._edge_angle
        self._edge_index = 0
        # Outputs of the latest step, for logging
        self.mdot = 0.0
        self.v_jet = 0.0
        self.torque_turbine = 0.0
        self.torque_gen = 0.0
        self.bus_v = 0.0
        self.load_a = 0.0
        self.load_w = 0.0
        self.ballast_w = 0.0
        self.open_units = 0.0

    # -- time base shared with the ECU ---------------------------------
    def now_us(self) -> int:
        return (self.timer_offset_us + int(round(self.t * 1e6))) & 0xFFFFFFFF

    def _stamp(self, t: float) -> int:
        return (self.timer_offset_us + int(t * 1e6)) & 0xFFFFFFFF

    def valve_open_mask(self) -> int:
        mask = 0
        for i in range(NUM_VALVES):
            if self.valve_pos[i] >= self.p.valve_open_switch:
                mask |= 1 << i
        return mask

    # -- one integration step -------------------------------------------
    def step(self, dt: float, act: Actuation, p_boiler: float, t_steam: float, demand: tuple) -> None:
        p = self.p
        f = self.faults

        # Nozzle valves: dead time, then constant-rate travel
        open_units = 0.0
        for i in range(NUM_VALVES):
            cmd = (act.valve_mask >> i) & 1
            if cmd != self.valve_cmd_last[i]:
                self.valve_cmd_last[i] = cmd
                self.valve_cmd_since[i] = self.t
            if cmd and i in f.valve_fail_closed and self.t >= f.valve_fail_closed[i]:
                cmd = 0
            if not cmd and i in f.valve_stuck_open and self.t >= f.valve_stuck_open[i]:
                cmd = 1 if self.valve_pos[i] > 0.0 else 0
            if self.t - self.valve_cmd_since[i] >= p.valve_delay:
                step = dt / p.valve_stroke
                pos = self.valve_pos[i] + (step if cmd else -step)
                self.valve_pos[i] = 0.0 if pos < 0.0 else (1.0 if pos > 1.0 else pos)
            open_units += self.valve_pos[i]

        # Main stop valve upstream of the chest, fail closed
        step = dt / p.stop_valve_stroke
        sv = self.stop_valve + (step if act.stop_valve_open else -step)
        self.stop_valve = 0.0 if sv < 0.0 else (1.0 if sv > 1.0 else sv)

        # Steam supply. Inlet pressure (where the transducer sits, upstream of
        # the stop valve) is boiler pressure less line droop; the chest behind
        # the stop valve follows it when the valve is open and bleeds down
        # through whatever nozzles are open when it is shut.
        flowing_units = open_units * self.stop_valve
        self.p_inlet = p.chest_pressure(p_boiler, t_steam, flowing_units)
        p_target = p.p_exhaust + (self.p_inlet - p.p_exhaust) * self.stop_valve
        self.p_chest += (p_target - self.p_chest) * dt / (p.chest_tau + dt)

        # Nozzles and turbine
        mdot = open_units * p.nozzle_flow(self.p_chest, t_steam)
        v_jet = p.jet_velocity(self.p_chest, t_steam)
        torque_t = p.momentum_eff * p.disc_radius * mdot * (v_jet - self.w * p.disc_radius)

        # Electrical side: EMF behind r_source feeding constant-power loads and the ballast
        emf = p.k_e * self.w
        p_load = sum(p.load_nominal_w[i] * demand[i] for i in range(len(demand)) if act.load_mask >> i & 1)
        duty = 0.0 if act.ballast_duty < 0.0 else (1.0 if act.ballast_duty > 1.0 else act.ballast_duty)
        a = 1.0 + p.r_source * duty / p.r_ballast
        if self.load_dropped:
            p_load_eff = 0.0
        else:
            p_load_eff = p_load
        disc = emf * emf - 4.0 * a * p.r_source * p_load_eff
        if disc < 0.0:
            # The source cannot deliver this power at this speed: the converter cuts out
            self.load_dropped = True
            p_load_eff = 0.0
            disc = emf * emf
        bus_v = (emf + math.sqrt(disc)) / (2.0 * a)
        if not self.load_dropped and p_load_eff > 0.0 and bus_v < p.load_dropout_v:
            self.load_dropped = True
            p_load_eff = 0.0
            bus_v = emf / a
        elif self.load_dropped and bus_v > p.load_restore_v:
            self.load_dropped = False
        load_a = p_load_eff / bus_v if bus_v > 1.0 else 0.0
        ballast_a = duty * bus_v / p.r_ballast
        torque_g = p.k_e * (load_a + ballast_a)

        # Rotor
        drag = p.loss_torque(self.w) if self.w > 0.0 else 0.0
        w_new = self.w + (torque_t - torque_g - drag) / p.inertia * dt
        if w_new < 0.0 or (self.w <= 0.0 and torque_t < p.loss_c0):
            w_new = 0.0                      # static friction holds the rotor
        theta_new = self.theta + 0.5 * (self.w + w_new) * dt

        # Generator zero-crossings, time-stamped where the rotor actually crossed
        while theta_new >= self._next_edge:
            frac = (self._next_edge - self.theta) / (theta_new - self.theta)
            self._next_edge += self._edge_angle
            self._edge_index += 1
            dead = f.tach_dead_at_s is not None and self.t >= f.tach_dead_at_s
            halved = f.tach_half_at_s is not None and self.t >= f.tach_half_at_s and self._edge_index % 2
            if not dead and not halved and not (f.tach_miss_prob > 0.0 and self.rng.random() < f.tach_miss_prob):
                self.edge_count = (self.edge_count + 1) & 0xFFFFFFFF
                self.last_edge_us = self._stamp(self.t + frac * dt)
        if f.tach_glitch_hz > 0.0 and self.rng.random() < f.tach_glitch_hz * dt:
            self.edge_count = (self.edge_count + 1) & 0xFFFFFFFF
            self.last_edge_us = self._stamp(self.t + self.rng.random() * dt)

        # Temperature sensor in its thermowell
        if self.temp_sensed is None:
            self.temp_sensed = t_steam
        self.temp_sensed += (t_steam - self.temp_sensed) * dt / (p.temp_sensor_tau + dt)

        self.w, self.theta = w_new, theta_new
        self.t += dt
        self.mdot, self.v_jet = mdot, v_jet
        self.torque_turbine, self.torque_gen = torque_t, torque_g
        self.bus_v, self.load_a = bus_v, load_a
        self.load_w = p_load_eff
        self.ballast_w = ballast_a * bus_v
        self.open_units = open_units

    # -- what the ECU's sensors report ------------------------------------
    def sensors(self, t_steam: float) -> dict:
        p = self.p
        g = self.rng.gauss
        temp = self.temp_sensed if self.temp_sensed is not None else t_steam
        return dict(
            now_us=self.now_us(),
            tach_edge_count=self.edge_count,
            tach_last_edge_us=self.last_edge_us,
            steam_pa=self.p_inlet + g(0.0, p.pressure_noise_pa),
            steam_temp_k=temp + g(0.0, p.temp_noise_k),
            bus_v=self.bus_v + g(0.0, p.voltage_noise_v),
            load_a=max(self.load_a + g(0.0, p.current_noise_a), 0.0),
            valve_open_mask=self.valve_open_mask(),
        )

    @property
    def rpm(self) -> float:
        return self.w / RPM
