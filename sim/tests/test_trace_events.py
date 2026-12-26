"""Software events in the trace: force a wrong cylinder phase under sequential and capture the
recovery, triggered on the wasted/sequential mode change."""
import threading, time
import ecusim
from world import World
from ecutrace import EcuLink, Trace, write_vcd

world = World()
ecusim.set_tune(outputs_enable=15)
world.controls.gear = 1
world.controls.throttle = 0.25
for _ in range(75):
    world.advance(0.02)
assert ecusim.output_status()["sequential_spark"]

out = {}
def client():
    try:
        link = EcuLink("127.0.0.1", ecusim.ts_port()); tr = Trace(link)
        tr.arm(trig="mode", edge="any", channels=["comb12", "comb34", "ign1", "ign2", "ign3", "ign4",
               "inj1", "inj2", "inj3", "inj4", "cyl_sync", "mode", "verdict", "skip", "fuel_pw"], pre=3000)   # fires at once; whatever history exists
        out["armed"] = True
        t = time.time()
        while tr.status()["state"] != 3 and time.time() - t < 60:
            time.sleep(0.01)
        out["st_before_read"] = tr.status()
        out["r"] = tr.read(); link.close()
    except BaseException as e:
        out["e"] = e
th = threading.Thread(target=client); th.start()
while "armed" not in out and "e" not in out:
    world.advance(0.002)
for _ in range(25):                       # a bit of clean sequential history
    world.advance(0.002)
good = ecusim.cylsync_status()["phase"]
ecusim.cylsync_force_phase(1 - good)
while th.is_alive():
    world.advance(0.002)
if "e" in out: raise out["e"]
recs, st = out["r"]
trig = next(i for i, r in enumerate(recs) if r[0] == st["trig_t_us"] and r[1] == "mode")


def test_trigger_is_the_drop_to_wasted():
    assert recs[trig][2] == 0                      # sequential off


def test_silence_verdicts_explain_it():
    before = [r for r in recs[:trig] if r[1] == "verdict"]
    names = [r[2] for r in before[-6:]]
    assert 4 in names, names                       # silent_loss
    assert names.count(1) >= 3, names              # misfire, misfire, misfire...


def test_wasted_pairs_after_then_back_to_sequential():
    after = recs[trig:]
    rises = [r for r in after if r[1].startswith("ign") and r[2] == 1]
    pairs = sum(1 for a, b in zip(rises, rises[1:]) if b[0] == a[0])     # two coils at the same instant
    assert pairs >= 2, "no wasted pairs after the drop"
    modes = [r[2] for r in after if r[1] == "mode"]
    assert 3 in modes, modes                       # back to sequential spark + fuel


def test_fuel_pw_events_present():
    assert any(r[1] == "fuel_pw" and r[3] > 500 for r in recs)


def test_vcd(tmp_path):
    p = tmp_path / "events.vcd"
    write_vcd(str(p), recs, st)
    txt = p.read_text()
    assert "cylsync_verdict" in txt and "ssilent_loss" in txt and "seq_spark" in txt
