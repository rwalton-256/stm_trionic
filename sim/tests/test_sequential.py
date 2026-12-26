"""Sequential spark and injection: wasted/batch until cylsync locks the phase, then one coil and one
injector per cylinder per cycle. A wrong phase (forced) sparks the exhaust stroke; nothing burns,
cylsync's silence rule drops sync, it falls back to wasted spark, re-syncs on the right phase."""
import ecusim
from world import World

world = World()
ecusim.set_tune(outputs_enable=15)            # fuel + spark + sequential spark + sequential fuel
world.controls.gear = 1
world.controls.throttle = 0.25


def run(s):
    for _ in range(int(s / 0.02)):
        world.advance(0.02)


run(1.5)
o = ecusim.output_status()
rig = world.rig
n_spk0, misf0 = len(rig.spark_log), world.e.misfires
nosp0 = list(world.e.no_spark)
inj0 = {}
world.rig.on_inj_counts = inj0
_orig = world.rig.on_inj
def count_inj(cyl, ton, toff):
    inj0[cyl] = inj0.get(cyl, 0) + 1
    _orig(cyl, ton, toff)
world.rig.on_inj = count_inj
rpm0 = world.e.rpm
run(1.0)
sparks = rig.spark_log[n_spk0:]
rpm_avg = (rpm0 + world.e.rpm) / 2
lam = world.e.afr / 14.7


def test_switched_to_sequential():
    assert o["sequential_spark"] and o["sequential_fuel"]
    assert ecusim.cylsync_status()["state"] == "synced"


def test_no_wasted_sparks():
    wasted = [s for s in sparks if s[2] is None]
    assert len(sparks) > 50 and not wasted, f"{len(wasted)} of {len(sparks)} on exhaust stroke"


def test_every_charge_lit_no_misfires():
    assert world.e.misfires == misf0
    assert world.e.no_spark == nosp0


def test_one_squirt_per_cylinder_per_cycle():
    cycles = rpm_avg / 120.0 * 1.0
    for cyl in range(4):
        assert abs(inj0.get(cyl, 0) - cycles) < 0.15 * cycles + 2, (cyl, inj0, cycles)


def test_mixture_still_right():
    assert 0.9 < lam < 1.1, lam


def test_wrong_phase_detected_and_recovered():
    good = ecusim.cylsync_status()["phase"]
    sl0 = ecusim.cylsync_status()["silent_losses"]
    ecusim.cylsync_force_phase(1 - good)
    run(1.5)
    st = ecusim.cylsync_status()
    assert st["silent_losses"] > sl0, "silence rule never fired"
    assert st["state"] == "synced" and st["phase"] == good
    assert ecusim.output_status()["sequential_spark"]
    assert world.e.rpm > 1000, "engine should survive the glitch"
