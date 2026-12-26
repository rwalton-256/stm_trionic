"""ILA-style trigger program end to end: the client writes page 6 over the TunerStudio link,
the firmware sequencer fires on the third cylinder-3 misfire, and the capture shows why."""
import threading, time
import ecusim
from world import World
from ecutrace import EcuLink, Trace

world = World()
ecusim.set_tune(outputs_enable=15)
world.controls.gear = 1
world.controls.throttle = 0.25
for _ in range(75):
    world.advance(0.02)


def capture(program, **kw):
    out = {}
    def client():
        try:
            link = EcuLink("127.0.0.1", ecusim.ts_port()); tr = Trace(link)
            tr.arm_program(program, **kw)
            out["armed"] = True
            t = time.time()
            while tr.status()["state"] != 3 and time.time() - t < 30:
                time.sleep(0.01)
            out["prog"] = tr.program_status()
            out["r"] = tr.read(); link.close()
        except BaseException as e:
            out["e"] = e
    th = threading.Thread(target=client); th.start()
    while th.is_alive():
        world.advance(0.002)
        if "armed" in out and kw.get("on_armed"): kw.pop("on_armed")()
    if "e" in out: raise out["e"]
    return out["r"], out["prog"]


def test_third_misfire_on_cylinder_3():
    world.rig.comb_dead = {2}                         # lose cylinder 3's combustion signal
    (recs, st), prog = capture("verdict misfire c3 x3 within 1s",
                               channels=["comb12", "comb34", "ign3", "verdict"], pre=200)
    world.rig.comb_dead = set()
    assert st["state"] == 3 and st["trig_ch"] == 0xFE
    trig = next(i for i, r in enumerate(recs) if r[0] == st["trig_t_us"] and r[1] == "verdict")
    assert recs[trig][2] == 1 and recs[trig][3] == 3            # misfire, cylinder 3
    before = [r for r in recs[:trig] if r[1] == "verdict" and r[2] == 1 and r[3] == 3]
    assert len(before) >= 2
    assert not any(r[1] == "verdict" and r[2] == 1 and r[3] != 3 for r in recs)   # only cyl 3
    assert ecusim.cylsync_status()["state"] == "synced"          # one dead line doesn't drop sync


def test_trigger_on_unrecorded_teeth():
    (recs, st), prog = capture("crank x200", channels=["ign1", "ign2", "ign3", "ign4"], pre=50)
    assert st["state"] == 3 and recs and all(r[1].startswith("ign") for r in recs)
