"""Event trace end to end: the driving sim runs the real firmware; a client thread uses the
TunerStudio protocol (pages 4/5) to arm a trigger, wait, pull the ring and write a VCD."""
import threading, time
import ecusim
from world import World
from ecutrace import EcuLink, Trace, write_vcd

world = World()
world.controls.gear = 1
world.controls.throttle = 0.3


def with_client(fn, max_sim_s=3.0):
    out = {}
    def client():
        try:
            link = EcuLink("127.0.0.1", ecusim.ts_port())
            out["r"] = fn(Trace(link))
            link.close()
        except BaseException as e:
            out["e"] = e
    th = threading.Thread(target=client); th.start()
    t_end = world.sim_time + max_sim_s
    while th.is_alive() and world.sim_time < t_end:
        world.advance(0.002)
    th.join(5)
    if "e" in out: raise out["e"]
    return out["r"]


def capture(tr, **kw):
    tr.arm(**kw)
    t = time.time()
    while tr.status()["state"] != 3:
        assert time.time() - t < 20, "trigger never fired"
        time.sleep(0.01)
    return tr.read()


for _ in range(100):                     # 2 s: synced and pulling
    world.advance(0.02)
recs, st = with_client(lambda tr: capture(tr, trig="comb12", pre=1000, wait_pre=True))
by = {}
for r in recs:
    by.setdefault(r[1], []).append(r)


def test_ring_full_and_trigger_in_place():
    assert st["count"] == st["capacity"] == 4096 and st["dropped"] == 0
    trig = (st["trig_index"] - st["first"]) % st["capacity"]
    assert trig == 1000 and recs[trig][1] == "comb12"


def test_time_ordered():
    ts = [r[0] for r in recs]
    assert all(b >= a for a, b in zip(ts, ts[1:]))


def test_all_channels_seen():
    for ch in ("crank", "comb12", "comb34", "inj1", "inj4", "ign1", "ign2", "ign3", "ign4"):
        assert ch in by, ch


def test_coil_pulse_width_matches_tune():
    rises = {}
    widths = []
    for t, ch, val, _ in recs:
        if ch == "ign1":
            if val: rises[ch] = t
            elif ch in rises: widths.append(t - rises.pop(ch))
    assert widths and all(abs(w - 600) <= 2 for w in widths), widths[:5]


def test_combustion_follows_the_pair_spark():
    # each comb12 pulse ~400 us after an ign1 (pair A, wasted: coil 1 = cyl 1+4 line... cyl 1/2 sense)
    sparks = [t for t, ch, v, _ in recs if ch in ("ign1", "ign2") and v]
    for t, ch, v, _ in recs:
        if ch == "comb12" and v == 1 and sparks and t > sparks[0] + 1000:
            d = min(t - s for s in sparks if s <= t)
            assert 380 <= d <= 420, d


def test_vcd(tmp_path):
    p = tmp_path / "cap.vcd"
    n = write_vcd(str(p), recs, st)
    txt = p.read_text()
    assert "$enddefinitions" in txt and n > 4096 and "ign3" in txt


def test_combustion_pulse_width_both_edges():
    rise, widths = {}, []
    for t, ch, v, _ in recs:
        if ch in ("comb12", "comb34"):
            if v == 1: rise[ch] = t
            elif v == 0 and ch in rise: widths.append(t - rise.pop(ch))
    assert len(widths) > 20 and all(abs(w - 30) <= 1 for w in widths), widths[:5]
    assert ecusim.output_status()["comb_lost_edges"] == 0
