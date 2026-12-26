"""Just enough of a TunerStudio INI to show live data: [OutputChannels] (scalars and bits, not
expressions) and [GaugeConfigurations]. Same file TunerStudio reads, so the two never disagree."""
import re, struct
from dataclasses import dataclass

TYPES = {"U08": "B", "S08": "b", "U16": "H", "S16": "h", "U32": "I", "S32": "i"}


@dataclass
class Channel:
    name: str
    fmt: str
    offset: int
    units: str = ""
    scale: float = 1.0
    translate: float = 0.0
    bits: tuple = None            # (lo, hi) for bit fields

    def decode(self, blob: bytes):
        raw = struct.unpack_from("<" + self.fmt, blob, self.offset)[0]
        if self.bits:
            lo, hi = self.bits
            return (raw >> lo) & ((1 << (hi - lo + 1)) - 1)
        return raw * self.scale + self.translate


@dataclass
class Gauge:
    key: str
    var: str
    title: str
    units: str
    lo: float
    hi: float
    lo_danger: float
    lo_warn: float
    hi_warn: float
    hi_danger: float
    digits: int = 0
    category: str = ""


def _split(line):
    out, cur, q = [], "", False
    for ch in line:
        if ch == '"': q = not q; continue
        if ch == "," and not q: out.append(cur.strip()); cur = ""; continue
        cur += ch
    out.append(cur.strip())
    return out


class Ini:
    def __init__(self, path):
        self.channels, self.gauges = {}, {}
        self.och_block = 64
        self.och_cmd = b"r\x00\x30"
        sec, cat = None, ""
        for raw in open(path, encoding="latin-1"):
            line = raw.split(";", 1)[0].rstrip()
            if not line.strip(): continue
            m = re.match(r"\s*\[(\w+)\]", line)
            if m: sec = m.group(1); continue
            if "=" not in line: continue
            key, val = (s.strip() for s in line.split("=", 1))
            if sec == "OutputChannels":
                if key == "ochBlockSize": self.och_block = int(val); continue
                f = _split(val)
                if f[0] == "scalar" and f[1] in TYPES:
                    self.channels[key] = Channel(key, TYPES[f[1]], int(f[2]), f[3] if len(f) > 3 else "",
                                                 float(f[4]) if len(f) > 4 else 1.0, float(f[5]) if len(f) > 5 else 0.0)
                elif f[0] == "bits" and f[1] in TYPES:
                    b = re.match(r"\[(\d+):(\d+)\]", f[3])
                    self.channels[key] = Channel(key, TYPES[f[1]], int(f[2]), bits=(int(b.group(1)), int(b.group(2))))
            elif sec == "GaugeConfigurations":
                if key == "gaugeCategory": cat = val.strip('"'); continue
                f = _split(val)
                if len(f) >= 10 and f[0] in self.channels:
                    n = [float(x) for x in f[3:9]]
                    self.gauges[key] = Gauge(key, f[0], f[1], f[2], *n,
                                             digits=int(float(f[9])) if len(f) > 9 else 0, category=cat)

    def decode(self, blob: bytes) -> dict:
        return {k: c.decode(blob) for k, c in self.channels.items() if c.offset + struct.calcsize(c.fmt) <= len(blob)}

    def gauge_for(self, var):
        """INI gauge for a channel, or a plain one made up from the channel."""
        for g in self.gauges.values():
            if g.var == var: return g
        c = self.channels[var]
        if c.bits: return Gauge(var, var, var, "", 0, 1, -1, -1, 2, 2, 0)
        return Gauge(var, var, var, c.units, 0, 100, -1e9, -1e9, 1e9, 1e9, 1)


def read_live(link, ini: Ini) -> dict:
    """One realtime read ('r' command, same as TunerStudio's ochGetCommand)."""
    r = link.cmd(ini.och_cmd + struct.pack("<HH", 0, ini.och_block))
    if r[0] != 0: raise IOError(f"live data rc {r[0]:#x}")
    return ini.decode(r[1:])
