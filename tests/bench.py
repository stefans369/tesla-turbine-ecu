"""A minimal signal generator for driving the controller without the plant model."""
import math

from sim import ecu_binding as eb

K_E = 0.17853                      # generator volts per rad/s, as in the reference design


def emf_volts(rpm: float) -> float:
    return K_E * rpm * 2.0 * math.pi / 60.0


class Bench:
    """Feeds the ECU a synthetic speed signal and fixed analog values."""

    def __init__(self, cfg=None, start_us=0):
        self.ecu = eb.Ecu(cfg)
        self.now_us = start_us & 0xFFFFFFFF
        self.count = 0
        self.last_edge_us = self.now_us
        self._to_next_edge_us = None
        self.analog = dict(steam_pa=10.0e5, steam_temp_k=473.15, bus_v=0.0, load_a=0.0)
        self.commands = dict(run_request=0, estop=0, fault_reset=0)
        self.rpm = 0.0
        self.valve_follows = eb.BOTTOM | eb.TOP | eb.LEFT | eb.RIGHT   # valves that obey
        self.valve_forced_open = 0                                      # valves that report open regardless
        self.valve_fb = 0
        self.track_voltage = True          # bus voltage consistent with the speed fed in

    def step(self, n=1, rpm=None, drop_edges=False):
        """Advance n control periods (1 ms each) with the rotor turning at rpm."""
        if rpm is not None:
            self.rpm = rpm
        out = None
        for _ in range(n):
            remaining = 1000.0
            if self.rpm > 0.0:
                period = 60.0e6 / (self.rpm * self.ecu.cfg.tach_ppr)
                if self._to_next_edge_us is None:
                    self._to_next_edge_us = period
                while self._to_next_edge_us <= remaining:
                    remaining -= self._to_next_edge_us
                    if not drop_edges:
                        self.count = (self.count + 1) & 0xFFFFFFFF
                        self.last_edge_us = (self.now_us + int(1000.0 - remaining)) & 0xFFFFFFFF
                    self._to_next_edge_us = period
                self._to_next_edge_us -= remaining
            else:
                self._to_next_edge_us = None
            self.now_us = (self.now_us + 1000) & 0xFFFFFFFF
            if self.track_voltage:
                self.analog["bus_v"] = emf_volts(self.rpm)
            out = self.ecu.step(now_us=self.now_us, tach_edge_count=self.count,
                                tach_last_edge_us=self.last_edge_us, valve_open_mask=self.valve_fb,
                                **self.analog, **self.commands)
            self.valve_fb = (out.valve_mask & self.valve_follows) | self.valve_forced_open
        return out

    def false_edge(self, offset_us=0):
        """Inject one spurious edge just before the current time."""
        self.count = (self.count + 1) & 0xFFFFFFFF
        self.last_edge_us = (self.now_us - offset_us) & 0xFFFFFFFF

    def to_standby(self):
        return self.step(150)

    def to_spinup(self):
        """Through INIT and the steam-ready delay into SPINUP."""
        self.step(150)
        self.commands["run_request"] = 1
        return self.step(1100)
