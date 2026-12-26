"""The wiring between the B204 model and the real firmware (ecusim), shared by the test bench and the
driveable world so the two can't drift apart.

Engine -> firmware: 60-2 crank tooth edges (tooth 1 at `trigger_angle` BTDC cyl 1) and DI cassette
                    combustion pulses: after a spark that lands on a cylinder's compression stroke
                    with fuel present, a pulse on pin 17 (cyl 1/2) or pin 18 (cyl 3/4)
                    `comb_delay_us` later. A spark on the exhaust stroke never pulses.
Firmware -> engine: injector pulses (fuel per cylinder) and coil edges. The engine decides from
                    the crank angle over the full 720 deg cycle whether a spark lit anything
                    (Engine.spark_at), so a sequential spark with the wrong phase fails here the
                    way it would on the car.
Sensors are the caller's job (they differ between bench and world).
"""
import ecusim
from b204 import Engine


class EcuRig:
    def __init__(self, engine: Engine, trigger_angle=117.0, comb_delay_us=400.0, comb_width_us=30.0):
        self.e = engine
        self.trigger_angle = trigger_angle
        self.comb_delay_us = comb_delay_us
        self.comb_width_us = comb_width_us   # cassette pulse width (scope it on the car)
        self.comb_dead = set()          # cylinders (0-based) whose combustion signal is lost
        self.t_us = float(ecusim.now_us())
        self._teeth = [((k * 6.0 - trigger_angle) % 360.0, k) for k in range(58)]
        self._inj_on = {}
        self._comb_pending = []         # (t_us, line, level)
        self.spark_log = []             # (t_us, cyl, advance_deg or None if on exhaust stroke)
        self.comb_log = []              # (t_us, cyl, ECU revolution parity)
        self.on_inj = None              # callback(cyl, t_on_us, t_off_us)
        self.on_spark = None            # callback(cyl, t_us, angle720, advance or None)

    def sync_clock(self):
        self.t_us = float(ecusim.now_us())

    def step(self, dt):
        e = self.e
        a0 = e.angle % 360.0
        e.step(dt)
        self.t_us += dt * 1e6
        sweep = (e.angle % 360.0 - a0) % 360.0

        events = []
        if sweep > 0:
            for ang, _ in self._teeth:
                d = (ang - a0) % 360.0
                if 0 < d <= sweep:
                    events.append((self.t_us - dt * 1e6 * (1 - d / sweep), -1, 0))
        if self._comb_pending:
            due = [c for c in self._comb_pending if c[0] <= self.t_us]
            if due:
                self._comb_pending = [c for c in self._comb_pending if c[0] > self.t_us]
                events += due
        for t, line, level in sorted(events):
            ecusim.advance_to(int(t))
            if line < 0:
                ecusim.crank_edge()
            else:
                ecusim.comb_edge(line, level)
        ecusim.advance_to(int(self.t_us))

        for (t, kind, cyl, on) in ecusim.take_edges():
            if kind == "inj":
                if on:
                    self._inj_on[cyl] = t
                elif cyl in self._inj_on:
                    ton = self._inj_on.pop(cyl)
                    e.inject(cyl, (t - ton) * 1e-6)
                    if self.on_inj:
                        self.on_inj(cyl, ton, t)
            elif on:  # coil fires
                ang = (e.angle - e.rpm * 6.0 * (self.t_us - t) * 1e-6) % 720.0
                adv = e.spark_at(cyl, ang)
                self.spark_log.append((t, cyl, adv))
                if self.on_spark:
                    self.on_spark(cyl, t, ang, adv)
                if adv is not None and cyl not in self.comb_dead and e.rpm >= 50 and e.fuel_kg[cyl] > 1e-9:
                    ln, t1 = (0 if cyl in (0, 1) else 1), t + self.comb_delay_us
                    self._comb_pending += [(t1, ln, 1), (t1 + self.comb_width_us, ln, 0)]
                    self.comb_log.append((t, cyl, ecusim.crank_status()["revs"] & 1))
