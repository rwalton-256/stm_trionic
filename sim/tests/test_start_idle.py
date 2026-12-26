"""Crank, start, idle with closed loop + VE learning, throttle blip: the B204 model driving the
full firmware. Also cylinder phase sync from the DI cassette combustion lines (no cam sensor):
found while cranking on wasted spark, kept at idle, and a dead combustion signal on one cylinder
counted as misfires on that cylinder without losing sync."""
import ecusim
from bench import Bench

b = Bench()
ecusim.advance_to(ecusim.now_us() + 100_000)       # +15 debounce before cranking
b.t_us = float(ecusim.now_us())
ecusim.set_closed_loop(True, True)
t0 = b.t_us * 1e-6


def driver(b):
    t, e = b.t_us * 1e-6 - t0, b.engine
    e.starter_nm = 45.0 if (t < 2.0 and e.rpm < 450) else 0.0      # starter until it catches
    e.throttle = 0.12 if 6.0 <= t < 7.0 else 0.0                   # blip at 6 s


b.run(10.0, every=0.5, on_step=driver)
idle_log = list(b.log)
sync_at_idle = ecusim.cylsync_status()

# Then lose cylinder 3's combustion signal (index 2) for 2 s: the ECU should blame cylinder 3 only.
b.comb_dead = {2}
b.run(2.0, every=0.5, on_step=driver)
sync_dead_cyl3 = ecusim.cylsync_status()


def test_print_log():
    print(f"\n{'t':>4} {'rpm':>6} {'ecu':>5} {'sync':>4} {'phase':>9} {'MAP':>5} {'AFR':>5} {'pw us':>6} {'trim':>5} {'VE':>5} CL")
    for r in b.log:
        print(f"{r['t'] - t0:4.1f} {r['rpm']:6.0f} {r['ecu_rpm']:5d} {int(r['synced']):4d} {r['cyl_sync']:>9} {r['map']:5.1f} "
              f"{r['afr']:5.1f} {r['pw']:6d} {r['trim']:5.2f} {r['ve']:5.1f} {int(r['cl'])}")
    print("cylsync at idle:", sync_at_idle)
    print("cylsync, cyl 3 signal dead:", sync_dead_cyl3)


def test_starts_and_idles():
    last = idle_log[-1]
    assert last["synced"] and 500 < last["rpm"] < 1500


def test_idle_afr_on_target():
    assert abs(idle_log[-1]["afr"] - 14.7) < 0.7


def test_firmware_running_tasks():
    assert ecusim.power_status()["state"] == "ign_on" and ecusim.fuel_status()["closed_loop"]


# ---- cylinder phase sync (DI cassette combustion lines) -----------------------------------

def test_phase_found_while_cranking():
    first = next(r for r in idle_log if r["cyl_sync"] == "synced")
    assert first["t"] - t0 < 2.0, "phase should be found during cranking / run-up"


def test_phase_kept_at_idle():
    s = sync_at_idle
    assert s["state"] == "synced" and s["syncs"] == 1 and s["losses"] == 0


def test_phase_matches_engine():
    # The ECU attributes every burn to the cylinder it believes is on compression. With the
    # wrong phase it would see only partner-line pulses and drop sync; with the right one,
    # every cylinder logs burns and almost no misfires.
    s = sync_at_idle
    assert min(s["burns"]) > 50, s
    assert sum(s["misfires"]) <= 4, s


def test_ecu_firing_cylinder_matches_model():
    # For every burn the model sent during the idle run (after sync, phase never changed), the ECU's
    # cylinder for that pair slot and revolution parity must be the cylinder that really burned.
    sync_t = next(r["t"] for r in idle_log if r["cyl_sync"] == "synced") * 1e6
    end_t = idle_log[-1]["t"] * 1e6
    checked = wrong = 0
    for t, cyl, parity in b.comb_log:
        if not (sync_t + 50_000 < t < end_t):
            continue
        pair = 0 if cyl in (0, 3) else 1
        checked += 1
        wrong += ecusim.cylsync_firing_cylinder(pair, parity) != cyl + 1
    assert checked > 200 and wrong == 0, (checked, wrong)


def test_dead_combustion_signal_blames_one_cylinder():
    before, after = sync_at_idle, sync_dead_cyl3
    added = [a - b for a, b in zip(after["misfires"], before["misfires"])]
    assert after["state"] == "synced" and after["losses"] == 0
    assert added[2] >= 10, added                   # ~12 cycles of cylinder 3 in 2 s at ~740 rpm
    assert added[0] <= 1 and added[1] <= 1 and added[3] <= 1, added
