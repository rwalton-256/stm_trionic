#!/usr/bin/env python3
"""Headless TunerStudio stand-in with the trace extension.

Talks the same framed protocol as TunerStudio on the same TCP port (length, payload, CRC-32).
The trace needs no new commands: page 4 is trace control, page 5 the capture ring (trace.hpp).

    python3 ecutrace.py HOST[:PORT] --trig ign1 --edge rise --pre 2000 -o capture.vcd
"""
import argparse, socket, struct, sys, threading, time, zlib

TS_PORT = 29001
BLOCK = 256                                   # firmware TABLE_BLOCKING

CHANNELS = ["crank", "comb12", "comb34", "inj1", "inj2", "inj3", "inj4",
            "ign1", "ign2", "ign3", "ign4", "crank_sync", "cyl_sync", "mark",
            "mode", "verdict", "skip", "fuel_pw"]
VERDICTS = ["burn", "misfire", "wrong_line", "ambiguous", "silent_loss", "vote"]
SKIPS = ["recharge", "busy", "rev_limit"]
CH = {n: i for i, n in enumerate(CHANNELS)}
EDGES = {"rise": 0, "fall": 1, "any": 2}
STATES = ["idle", "armed", "triggered", "done"]

# trace::Control, little-endian, packed
CTRL = struct.Struct("<BBBBIH" "BBHHHIIHH")
CTRL_FIELDS = ("cmd trig_ch trig_edge flags channel_mask pre_records "
               "state _r1 first count trig_index trig_t_us dropped capacity record_size").split()
HOST_BYTES = 10                                # writable block, up to `state`
REC = struct.Struct("<IBBH")


class EcuLink:
    """The TunerStudio framing and page commands. Reused by anything that wants to read pages."""
    def __init__(self, host="127.0.0.1", port=TS_PORT, timeout=5.0):
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.lock = threading.Lock()      # dashboard polling and trace reads share one socket

    def close(self):
        self.s.close()

    def _rx(self, n):
        d = b""
        while len(d) < n:
            c = self.s.recv(n - len(d))
            if not c:
                raise ConnectionError("ECU closed the connection")
            d += c
        return d

    def cmd(self, payload: bytes) -> bytes:
        with self.lock:
            return self._cmd(payload)

    def _cmd(self, payload: bytes) -> bytes:
        self.s.sendall(struct.pack(">H", len(payload)) + payload + struct.pack(">I", zlib.crc32(payload)))
        n = struct.unpack(">H", self._rx(2))[0]
        d = self._rx(n + 4)
        if struct.unpack(">I", d[n:])[0] != zlib.crc32(d[:n]):
            raise IOError("bad CRC from ECU")
        return d[:n]

    def signature(self) -> str:
        return self.cmd(b"Q")[1:].decode(errors="replace")

    def read_page(self, page, off, n) -> bytes:
        out = b""
        while n > 0:
            k = min(n, BLOCK)
            r = self.cmd(struct.pack("<BBBHH", ord("p"), 0, page, off, k))
            if r[0] != 0:
                raise IOError(f"read page {page} @{off}: rc {r[0]:#x}")
            out += r[1:]
            off += k; n -= k
        return out

    def write_page(self, page, off, data: bytes):
        r = self.cmd(struct.pack("<BBBHH", ord("M"), 0, page, off, len(data)) + data)
        if r[0] != 0:
            raise IOError(f"write page {page} @{off}: rc {r[0]:#x}")


# ---------------------------------------------------------------- trigger program (page 6)
# One line per stage. A stage waits for any of its alternatives (split by "|"), optionally
# `xN` times, optionally `within T` (us/ms/s) of the stage starting, or the sequence restarts.
#   comb12 rise
#   verdict misfire c3 x3 within 1s          third misfire on cylinder 3 inside one second
#   mode 0                                    dropped to wasted/batch...
#   comb34 rise | comb12 rise within 2ms      ...then any burn within 2 ms
# Per alternative: channel, then rise|fall|any, a value (verdict/skip name or =N), and an aux
# compare: cN / cylN (aux == N, the cylinder for verdicts), aux=N, aux!=N, aux>=N, aux<N.
EDGE_CHANNELS = {"crank", "comb12", "comb34", "inj1", "inj2", "inj3", "inj4",
                 "ign1", "ign2", "ign3", "ign4", "crank_sync"}
AUX_OPS = {"=": 1, "==": 1, "!=": 2, ">=": 3, "<": 4}
COND = struct.Struct("<BBBBHH")
STAGE = struct.Struct("<BxHI")
PROG_HOST = 4 + 4 * COND.size + 4 * STAGE.size      # 68 writable bytes
PROG_STATUS = struct.Struct("<BxHI")


def _time_us(tok):
    import re
    m = re.fullmatch(r"([\d.]+)(us|ms|s)?", tok)
    if not m: raise ValueError(f"bad time {tok!r}")
    return int(float(m.group(1)) * {"us": 1, "ms": 1000, "s": 1_000_000, None: 1000}[m.group(2)])


def parse_cond(text):
    import re
    toks = text.split()
    if not toks or toks[0] not in CH: raise ValueError(f"unknown channel in {text!r}")
    ch = toks[0]
    mask, eq = (1, 1) if ch in EDGE_CHANNELS else (0, 0)
    aux_op, aux = 0, 0
    for t in toks[1:]:
        if t in ("rise", "fall", "any"):
            mask, eq = {"rise": (1, 1), "fall": (1, 0), "any": (0, 0)}[t]
        elif ch == "verdict" and t in VERDICTS: mask, eq = 0xFF, VERDICTS.index(t)
        elif ch == "skip" and t in SKIPS: mask, eq = 0xFF, SKIPS.index(t)
        elif re.fullmatch(r"=?\d+", t): mask, eq = 0xFF, int(t.lstrip("="))
        elif re.fullmatch(r"(c|cyl)\d", t): aux_op, aux = 1, int(t.lstrip("cyl"))
        elif (m := re.fullmatch(r"aux(==|=|!=|>=|<)(\d+)", t)): aux_op, aux = AUX_OPS[m.group(1)], int(m.group(2))
        else: raise ValueError(f"don't understand {t!r} in {text!r}")
    return (CH[ch], mask, eq, aux_op, aux)


def parse_program(text):
    """-> (conds, stages) ready for Trace.arm_program. Raises ValueError with a readable message."""
    conds, stages = [], []
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line: continue
        toks, count, within, rest = line.split(), 1, 0, []
        i = 0
        while i < len(toks):
            t = toks[i]
            if t.startswith("x") and t[1:].isdigit(): count = int(t[1:])
            elif t == "within":
                i += 1
                if i >= len(toks): raise ValueError("'within' needs a time")
                within = _time_us(toks[i])
            else: rest.append(t)
            i += 1
        cmask = 0
        for alt in " ".join(rest).split("|"):
            c = parse_cond(alt.strip())
            if c not in conds:
                if len(conds) == 4: raise ValueError("at most 4 different conditions")
                conds.append(c)
            cmask |= 1 << conds.index(c)
        stages.append((cmask, count, within))
    if not stages: raise ValueError("empty trigger program")
    if len(stages) > 4: raise ValueError("at most 4 stages")
    return conds, stages


class Trace:
    def __init__(self, link: EcuLink):
        self.link = link

    def status(self) -> dict:
        return dict(zip(CTRL_FIELDS, CTRL.unpack(self.link.read_page(4, 0, CTRL.size))))

    def _write(self, cmd, trig_ch=0xFF, edge=0, mask=0xFFFFFFFF, pre=0, flags=0):
        self.link.write_page(4, 0, CTRL.pack(cmd, trig_ch, edge, flags, mask, pre, *([0] * 9))[:HOST_BYTES])

    def arm(self, trig=None, edge="rise", channels=None, pre=None, wait_pre=False):
        """wait_pre: ignore the trigger until `pre` records of history exist (else it fires
        at once and you get whatever history there is)."""
        st = self.status()
        mask = 0xFFFFFFFF if channels is None else sum(1 << CH[c] for c in channels)
        if trig is not None:
            mask |= 1 << CH[trig]
        pre = st["capacity"] // 2 if pre is None else pre
        self._write(1, 0xFF if trig is None else CH[trig], EDGES[edge], mask, pre, 1 if wait_pre else 0)

    def arm_program(self, program, channels=None, pre=None, wait_pre=False):
        """Arm with an ILA-style trigger program: text (see parse_program) or (conds, stages)."""
        conds, stages = parse_program(program) if isinstance(program, str) else program
        st = self.status()
        if st["state"] in (1, 2): self.stop()
        blob = struct.pack("<B3x", len(stages))
        for k in range(4):
            blob += COND.pack(*(conds[k] if k < len(conds) else (0xFF, 0, 0, 0, 0)), 0)
        for k in range(4):
            blob += STAGE.pack(*(stages[k] if k < len(stages) else (0, 0, 0)))
        assert len(blob) == PROG_HOST
        self.link.write_page(6, 0, blob)
        mask = 0xFFFFFFFF if channels is None else sum(1 << CH[c] for c in channels)
        pre = st["capacity"] // 2 if pre is None else pre
        self._write(1, 0xFE, 0, mask, pre, 1 if wait_pre else 0)

    def program_status(self):
        stage, hits, restarts = PROG_STATUS.unpack(self.link.read_page(6, PROG_HOST, PROG_STATUS.size))
        return dict(stage=stage, hits=hits, restarts=restarts)

    def stop(self):
        self._write(2)

    def force(self):
        self._write(3)

    def read(self):
        """Records oldest first, as (t_us, channel name, val, aux), plus the status."""
        st = self.status()
        n, cap, first = st["count"], st["capacity"], st["first"]
        raw = self.link.read_page(5, 0, cap * REC.size) if n else b""
        recs = []
        for k in range(n):
            t, ch, val, aux = REC.unpack_from(raw, ((first + k) % cap) * REC.size)
            recs.append((t, CHANNELS[ch] if ch < len(CHANNELS) else f"ch{ch}", val, aux))
        recs.sort(key=lambda r: r[0])     # output edges are back-dated, so a few land out of order
        return recs, st


def write_vcd(path, recs, st, tooth_width_us=None):
    """VCD for GTKWave, 1 us timescale. Coils and injectors are real levels. Crank and
    combustion lines are captured on both edges (a lost edge shows as a 1 us blip). Crank teeth
    are single edges, drawn as short pulses, plus a `tooth` bus with the tooth number."""
    ids = {}
    def vid(name):
        if name not in ids:
            ids[name] = chr(33 + len(ids))
        return ids[name]
    wires = ["crank", "comb12", "comb34", "inj1", "inj2", "inj3", "inj4",
             "ign1", "ign2", "ign3", "ign4", "crank_sync", "trigger", "mark"]
    for w in wires: vid(w)
    vid("tooth"); vid("cyl_sync")
    for n in ("seq_spark", "seq_fuel", "fuel_pw", "verdict", "skip"): vid(n)

    ev = []                                     # (t, order, line)
    t0 = recs[0][0] if recs else 0
    trig_t = st.get("trig_t_us") if st.get("state") == 3 and st.get("trig_ch", 0xFF) != 0xFF and st.get("trig_t_us") else None
    for t, ch, val, aux in recs:
        rt = (t - t0) & 0xFFFFFFFF
        if ch == "crank":
            w = tooth_width_us or 20
            ev.append((rt, 1, f"1{ids['crank']}")); ev.append((rt + w, 0, f"0{ids['crank']}"))
            ev.append((rt, 1, f"b{aux:08b} {ids['tooth']}"))
        elif ch in ("comb12", "comb34"):
            if val == 2:              # overcapture: edge lost, draw a 1 us blip at the later edge
                ev.append((rt, 1, f"1{ids[ch]}")); ev.append((rt + 1, 0, f"0{ids[ch]}"))
            else:
                ev.append((rt, 1, f"{val}{ids[ch]}"))
        elif ch == "cyl_sync":
            ev.append((rt, 1, f"b{val:02b} {ids['cyl_sync']}"))
        elif ch == "mode":
            ev.append((rt, 1, f"b{val & 1} {ids['seq_spark']}")); ev.append((rt, 1, f"b{(val >> 1) & 1} {ids['seq_fuel']}"))
        elif ch == "fuel_pw":
            ev.append((rt, 1, f"b{aux:016b} {ids['fuel_pw']}"))
        elif ch == "verdict":
            name = VERDICTS[val] if val < len(VERDICTS) else f"v{val}"
            ev.append((rt, 1, f"s{name}_c{aux} {ids['verdict']}"))
        elif ch == "skip":
            name = SKIPS[val] if val < len(SKIPS) else f"s{val}"
            tag = (CHANNELS[aux] if val != 2 and aux < len(CHANNELS) else ("on" if aux else "off"))
            ev.append((rt, 1, f"s{name}_{tag} {ids['skip']}"))
        elif ch in ids:
            ev.append((rt, 1, f"{1 if val else 0}{ids[ch]}"))
    if trig_t is not None:
        rt = (trig_t - t0) & 0xFFFFFFFF
        ev.append((rt, 1, f"1{ids['trigger']}")); ev.append((rt + 1, 0, f"0{ids['trigger']}"))
    ev.sort(key=lambda e: (e[0], e[1]))

    with open(path, "w") as f:
        f.write(f"$date {time.ctime()} $end\n$version stm_trionic ecutrace $end\n$timescale 1us $end\n")
        f.write("$scope module ecu $var wire 1 {} crank $end\n".format(ids["crank"]))
        for w in wires[1:]:
            f.write(f"$var wire 1 {ids[w]} {w} $end\n")
        f.write(f"$var wire 8 {ids['tooth']} tooth $end\n$var wire 2 {ids['cyl_sync']} cyl_sync $end\n")
        f.write(f"$var wire 1 {ids['seq_spark']} seq_spark $end\n$var wire 1 {ids['seq_fuel']} seq_fuel $end\n")
        f.write(f"$var wire 16 {ids['fuel_pw']} fuel_pw_us $end\n")
        f.write(f"$var string 1 {ids['verdict']} cylsync_verdict $end\n$var string 1 {ids['skip']} skipped $end\n")
        f.write("$upscope $end\n$enddefinitions $end\n$dumpvars\n")
        for w in wires: f.write(f"0{ids[w]}\n")
        f.write(f"b0 {ids['tooth']}\nb0 {ids['cyl_sync']}\nb0 {ids['seq_spark']}\nb0 {ids['seq_fuel']}\nb0 {ids['fuel_pw']}\n$end\n")
        cur = None
        for t, _, line in ev:
            if t != cur:
                f.write(f"#{t}\n"); cur = t
            f.write(line + "\n")
    return len(ev)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", help="host or host:port")
    ap.add_argument("--trig", choices=CHANNELS, help="trigger channel (none = capture until --secs, then stop)")
    ap.add_argument("--program", help="ILA trigger program: stages separated by ';' (see parse_program)")
    ap.add_argument("--edge", choices=EDGES, default="rise")
    ap.add_argument("--pre", type=int, help="records kept before the trigger (default half the buffer)")
    ap.add_argument("--channels", help="comma list to record (default all)")
    ap.add_argument("--secs", type=float, default=5.0, help="give up waiting / stop after this long")
    ap.add_argument("-o", "--out", default="capture.vcd")
    a = ap.parse_args(argv)
    host, _, port = a.target.partition(":")
    link = EcuLink(host, int(port or TS_PORT))
    tr = Trace(link)
    print("ECU:", link.signature())
    chans = a.channels.split(",") if a.channels else None
    if a.program:
        tr.arm_program(a.program.replace(";", "\n"), chans, a.pre)
    else:
        tr.arm(a.trig, a.edge, chans, a.pre)
    t_end = time.time() + a.secs
    while time.time() < t_end and tr.status()["state"] != 3:
        time.sleep(0.05)
    if tr.status()["state"] != 3:
        print("no trigger; stopping and saving what's there" if (a.trig or a.program) else "stopping")
        tr.stop()
    recs, st = tr.read()
    n = write_vcd(a.out, recs, st)
    print(f"{len(recs)} records, {st['dropped']} dropped -> {a.out} ({n} changes)")


if __name__ == "__main__":
    sys.exit(main())
