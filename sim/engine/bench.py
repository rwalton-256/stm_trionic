"""Closed-loop test bench: the Python B204 model driving the real firmware (all tasks) through ecusim.

Engine -> firmware: crank tooth edges (60-2, tooth 1 at `trigger_angle` BTDC cyl 1), MAP,
                    wideband AFR, temperatures, battery.
Firmware -> engine: injector pulses (fuel per cylinder) and spark timing (from the trigger edge
                    angle), exactly as the timer model produced them.
Engine -> firmware: DI cassette combustion pulses. After each spark, if the cylinder of the pair
                    that is on compression has a burnable charge, a pulse goes out on pin 17
                    (cylinders 1/2) or pin 18 (cylinders 3/4) `comb_delay_us` later. The wasted
                    spark in the partner (exhaust stroke) never pulses. That's how the ECU finds
                    the cam phase without a cam sensor (cylsync.hpp).
"""
from dataclasses import dataclass, field
import math
import ecusim
from b204 import Engine
from ecurig import EcuRig

TDC = (0.0, 540.0, 180.0, 360.0)        # cylinder 1..4 TDC (compression) in the 720 cycle, order 1-3-4-2


@dataclass
class Bench:
    engine: Engine = field(default_factory=Engine)
    dt: float = 50e-6                    # engine step, s
    trigger_angle: float = 117.0
    iat_c: float = 25.0
    log: list = field(default_factory=list)
    comb_delay_us: float = 400.0         # cassette pulse this long after the spark

    def __post_init__(self):
        if not ecusim.started():
            ecusim.start()
        ecusim.set_tune(trigger_angle=int(self.trigger_angle), advance=10, spark_pulse_us=600,
                        rev_limit=6500, fuel_mode=1, outputs_enable=3)
        self.rig = EcuRig(self.engine, self.trigger_angle, self.comb_delay_us)
        self._next_fuel_us = self.t_us

    @property
    def t_us(self): return self.rig.t_us
    @t_us.setter
    def t_us(self, v): self.rig.t_us = v
    @property
    def comb_dead(self): return self.rig.comb_dead
    @comb_dead.setter
    def comb_dead(self, v): self.rig.comb_dead = set(v)
    @property
    def comb_log(self): return self.rig.comb_log
    @property
    def spark_log(self): return self.rig.spark_log

    def step(self):
        e = self.engine
        self.rig.step(self.dt)
        # sensors, every millisecond (the ECU's fuel task reads them every 10 ms)
        if self.t_us >= self._next_fuel_us:
            ecusim.set_sensors(map_kpa=e.map_kpa, iat_c=self.iat_c, clt_c=e.clt_c,
                               battery_v=e.battery_v, afr=e.afr)
            self._next_fuel_us = self.t_us + 1000.0

    def run(self, seconds, every=0.1, on_step=None):
        n_log = max(1, int(every / self.dt))
        for i in range(int(seconds / self.dt)):
            if on_step: on_step(self)
            self.step()
            if i % n_log == 0:
                c, f = ecusim.crank_status(), ecusim.fuel_status()
                self.log.append(dict(t=self.t_us * 1e-6, rpm=self.engine.rpm, ecu_rpm=c["rpm"], synced=c["synced"],
                                     map=self.engine.map_kpa, afr=self.engine.afr, pw=f["pw_us"], trim=f["trim"],
                                     ve=f["ve"], cl=f["closed_loop"], throttle=self.engine.throttle,
                                     misfires=self.engine.misfires, cyl_sync=ecusim.cylsync_status()["state"]))
        return self
