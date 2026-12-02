"""Plant model: air path, disc turbine, rotor, generator and loads.

This is the thing the controller is tested against, so it deliberately
contains effects the controller's own model leaves out: the nozzle and valve
leaving the choked regime, the plenum filling and emptying, valve lag and
slew limit, shutoff valve closing time, sensor noise and a tachometer that
produces discrete edges with microsecond timestamps.

docs/design.md walks through the equations.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

GAMMA = 1.4
R_AIR = 287.05          # J/(kg K)
CP_AIR = GAMMA * R_AIR / (GAMMA - 1.0)
R_CRIT = (2.0 / (GAMMA + 1.0)) ** (GAMMA / (GAMMA - 1.0))
PSI_STAR = math.sqrt(GAMMA) * (2.0 / (GAMMA + 1.0)) ** ((GAMMA + 1.0) / (2.0 * (GAMMA - 1.0)))
RPM = 2.0 * math.pi / 60.0   # rad/s per rpm


def flow_fn(r: float) -> float:
    """Compressible orifice flow function for pressure ratio r = p_down / p_up."""
    if r >= 1.0:
        return 0.0
    if r <= R_CRIT:
        return PSI_STAR
    return math.sqrt(2.0 * GAMMA / (GAMMA - 1.0) * (r ** (2.0 / GAMMA) - r ** ((GAMMA + 1.0) / GAMMA)))


def jet_velocity(p_plenum: float, p_exit: float, t0: float) -> float:
    """Exit velocity of a converging nozzle (sonic once the nozzle is choked)."""
    r = max(min(p_exit / p_plenum, 1.0), R_CRIT)
    return math.sqrt(2.0 * CP_AIR * t0 * (1.0 - r ** ((GAMMA - 1.0) / GAMMA)))


@dataclass
class PlantParams:
    # Air
    t0: float = 293.15                 # stagnation temperature, K
    p_atm: float = 101325.0
    # Turbine
    disc_radius: float = 0.075         # m
    momentum_eff: float = 0.55         # share of jet momentum transferred to the discs
    cda_nozzle: float = 0.95 * 26e-6   # m^2, 2 mm x 13 mm slot
    cda_valve: float = 40e-6           # m^2, fully open
    plenum_volume: float = 3.0e-4      # m^3
    # Rotor: 8 aluminium discs 150 mm x 0.8 mm, shaft and generator rotor
    inertia: float = 1.1e-3            # kg m^2
    loss_c0: float = 0.002             # N m
    loss_c1: float = 3.0e-6            # N m s/rad
    loss_c2: float = 1.4e-9            # N m s^2/rad^2
    # Generator (PM machine and rectifier as a DC equivalent)
    k_e: float = 0.0239                # V s/rad, equal to N m/A
    r_source: float = 0.25             # ohm
    # Loads: nominal watts at 48 V, branch 0 has the highest priority
    load_nominal_w: tuple = (100.0, 100.0, 120.0, 80.0)
    bus_nominal_v: float = 48.0
    r_dump: float = 4.0                # ohm
    # Actuators
    valve_tau: float = 0.040           # s
    valve_slew: float = 10.0           # full strokes per second
    trip_tau: float = 0.010            # s
    # Sensors
    tach_ppr: int = 1
    plenum_noise_pa: float = 400.0
    supply_noise_pa: float = 400.0
    current_noise_a: float = 0.02
    voltage_noise_v: float = 0.05

    def nozzle_k(self) -> float:
        """Choked nozzle flow per pascal of plenum pressure, kg/s/Pa."""
        return self.cda_nozzle * PSI_STAR / math.sqrt(R_AIR * self.t0)

    def valve_k(self) -> float:
        return self.cda_valve * PSI_STAR / math.sqrt(R_AIR * self.t0)

    def choked_jet_velocity(self) -> float:
        return math.sqrt(2.0 * GAMMA / (GAMMA + 1.0) * R_AIR * self.t0)

    def load_conductance(self, i: int) -> float:
        return self.load_nominal_w[i] / self.bus_nominal_v ** 2

    def loss_torque(self, w: float) -> float:
        return self.loss_c0 + self.loss_c1 * w + self.loss_c2 * w * w

    def turbine_torque(self, p_plenum: float, w: float) -> tuple[float, float, float]:
        """Steady torque, mass flow and jet velocity at a plenum pressure and speed."""
        if p_plenum <= self.p_atm:
            return 0.0, 0.0, 0.0
        mdot = self.cda_nozzle * p_plenum / math.sqrt(R_AIR * self.t0) * flow_fn(self.p_atm / p_plenum)
        vj = jet_velocity(p_plenum, self.p_atm, self.t0)
        return self.momentum_eff * mdot * self.disc_radius * (vj - w * self.disc_radius), mdot, vj


@dataclass
class Actuation:
    valve_cmd: float = 0.0
    trip_open: bool = False
    load_mask: int = 0
    dump_duty: float = 0.0


@dataclass
class PlantFaults:
    valve_stuck_at_s: float | None = None    # valve freezes where it is
    tach_dead_at_s: float | None = None      # no more edges reach the ECU
    tach_glitch_hz: float = 0.0              # false edges, mean rate
    tach_miss_prob: float = 0.0              # share of real edges that are lost
    tach_half_at_s: float | None = None      # from then on every other edge is lost


@dataclass
class Plant:
    p: PlantParams = field(default_factory=PlantParams)
    faults: PlantFaults = field(default_factory=PlantFaults)
    seed: int = 0
    timer_offset_us: int = 0                 # start value of the ECU's microsecond timer

    def __post_init__(self):
        self.rng = random.Random(self.seed)
        self.t = 0.0
        self.w = 0.0                         # rad/s
        self.theta = 0.0                     # rad
        self.p_plenum = self.p.p_atm
        self.valve = 0.0
        self.trip = 0.0
        self.edge_count = 0
        self.last_edge_us = self.timer_offset_us & 0xFFFFFFFF
        self._edge_angle = 2.0 * math.pi / self.p.tach_ppr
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
        self.dump_w = 0.0

    # -- time base shared with the ECU ---------------------------------
    def now_us(self) -> int:
        return (self.timer_offset_us + int(round(self.t * 1e6))) & 0xFFFFFFFF

    def _stamp(self, t: float) -> int:
        return (self.timer_offset_us + int(t * 1e6)) & 0xFFFFFFFF

    # -- one integration step -------------------------------------------
    def step(self, dt: float, act: Actuation, supply_pa: float, demand: tuple) -> None:
        p = self.p
        f = self.faults

        # Control valve: first-order servo with a slew limit
        if f.valve_stuck_at_s is None or self.t < f.valve_stuck_at_s:
            rate = (min(max(act.valve_cmd, 0.0), 1.0) - self.valve) / p.valve_tau
            rate = min(max(rate, -p.valve_slew), p.valve_slew)
            self.valve = min(max(self.valve + rate * dt, 0.0), 1.0)
        # Shutoff valve upstream of it, fail closed
        self.trip += ((1.0 if act.trip_open else 0.0) - self.trip) * dt / (p.trip_tau + dt)

        # Air path
        sqrt_rt = math.sqrt(R_AIR * p.t0)
        area = p.cda_valve * self.valve * self.trip
        mdot_in = area * supply_pa / sqrt_rt * flow_fn(self.p_plenum / supply_pa) if supply_pa > self.p_plenum else 0.0
        torque_t, mdot_out, v_jet = p.turbine_torque(self.p_plenum, self.w)
        self.p_plenum += R_AIR * p.t0 / p.plenum_volume * (mdot_in - mdot_out) * dt
        self.p_plenum = max(self.p_plenum, p.p_atm)

        # Electrical side: source EMF behind r_source feeding parallel branches
        g_load = sum(p.load_conductance(i) * demand[i] for i in range(len(demand)) if act.load_mask >> i & 1)
        g_dump = min(max(act.dump_duty, 0.0), 1.0) / p.r_dump
        emf = p.k_e * self.w
        bus_v = emf / (1.0 + p.r_source * (g_load + g_dump))
        torque_g = p.k_e * bus_v * (g_load + g_dump)

        # Rotor
        drag = p.loss_torque(self.w) if self.w > 0.0 else 0.0
        accel = (torque_t - torque_g - drag) / p.inertia
        w_new = self.w + accel * dt
        if w_new < 0.0:
            w_new = 0.0
        if self.w <= 0.0 and torque_t < p.loss_c0:
            w_new = 0.0                      # static friction holds the rotor
        theta_new = self.theta + 0.5 * (self.w + w_new) * dt

        # Tachometer edges, time-stamped where the rotor actually crossed
        while theta_new >= self._next_edge:
            frac = (self._next_edge - self.theta) / (theta_new - self.theta)
            self._next_edge += self._edge_angle
            dead = f.tach_dead_at_s is not None and self.t >= f.tach_dead_at_s
            self._edge_index += 1
            halved = f.tach_half_at_s is not None and self.t >= f.tach_half_at_s and self._edge_index % 2
            if not dead and not halved and not (f.tach_miss_prob > 0.0 and self.rng.random() < f.tach_miss_prob):
                self.edge_count = (self.edge_count + 1) & 0xFFFFFFFF
                self.last_edge_us = self._stamp(self.t + frac * dt)
        if f.tach_glitch_hz > 0.0 and self.rng.random() < f.tach_glitch_hz * dt:
            self.edge_count = (self.edge_count + 1) & 0xFFFFFFFF
            self.last_edge_us = self._stamp(self.t + self.rng.random() * dt)

        self.w, self.theta = w_new, theta_new
        self.t += dt
        self.mdot, self.v_jet = mdot_out, v_jet
        self.torque_turbine, self.torque_gen = torque_t, torque_g
        self.bus_v = bus_v
        self.load_a = bus_v * g_load
        self.load_w = bus_v * bus_v * g_load
        self.dump_w = bus_v * bus_v * g_dump

    # -- what the ECU's sensors report ------------------------------------
    def sensors(self, supply_pa: float) -> dict:
        p = self.p
        g = self.rng.gauss
        return dict(
            now_us=self.now_us(),
            tach_edge_count=self.edge_count,
            tach_last_edge_us=self.last_edge_us,
            plenum_pa=self.p_plenum + g(0.0, p.plenum_noise_pa),
            supply_pa=supply_pa + g(0.0, p.supply_noise_pa),
            bus_v=self.bus_v + g(0.0, p.voltage_noise_v),
            load_a=max(self.load_a + g(0.0, p.current_noise_a), 0.0),
            valve_fb=self.valve,
        )

    @property
    def rpm(self) -> float:
        return self.w / RPM
