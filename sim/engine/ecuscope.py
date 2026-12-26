#!/usr/bin/env python3
"""ecuscope: live dashboard + event trace viewer for stm_trionic, over the TunerStudio link.

    pip install PySide6 pyqtgraph
    python3 ecuscope.py [HOST[:PORT]] [--ini PATH]

Dashboard: gauges defined by the INI ([GaugeConfigurations]), placed freely. Right-click empty
space to add one; drag to move; drag the bottom-right corner to resize; right-click a gauge to
change channel, style, or remove it. The layout is saved automatically.
Trace: pick channels and a trigger, Arm, and the capture is drawn when the trigger fires.
Save VCD writes it for GTKWave; Open in GTKWave does that and launches it.
"""
import json, math, os, shutil, subprocess, sys, tempfile, threading, time
from pathlib import Path

from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt
import pyqtgraph as pg

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ecutrace import EcuLink, Trace, write_vcd, parse_program, CHANNELS, EDGES, TS_PORT, VERDICTS, SKIPS
from ecuini import Ini, read_live

DEFAULT_INI = Path(__file__).resolve().parents[2] / "tuning" / "stm_trionic.ini"
CONFIG = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "ecuscope"
LAYOUT = CONFIG / "layout.json"
STYLES = ["dial", "digital", "bar", "light"]

BG, PANEL, INK, DIM = QtGui.QColor(18, 20, 24), QtGui.QColor(30, 33, 40), QtGui.QColor(230, 232, 236), QtGui.QColor(140, 146, 156)
GREEN, AMBER, RED, BLUE = QtGui.QColor(70, 200, 110), QtGui.QColor(240, 170, 40), QtGui.QColor(230, 70, 60), QtGui.QColor(90, 160, 240)


# ---------------------------------------------------------------- connection / polling
class Ecu(QtCore.QObject):
    status = QtCore.Signal(str)

    def __init__(self, ini: Ini):
        super().__init__()
        self.ini, self.link, self.live, self.rate = ini, None, {}, 0.0
        self._stop = threading.Event()
        self._th = None

    def connect(self, target):
        self.disconnect()
        host, _, port = target.partition(":")
        try:
            self.link = EcuLink(host or "127.0.0.1", int(port or TS_PORT), timeout=2.0)
            sig = self.link.signature()
        except OSError as e:
            self.link = None
            self.status.emit(f"not connected: {e}")
            return False
        self._stop.clear()
        self._th = threading.Thread(target=self._poll, daemon=True)
        self._th.start()
        self.status.emit(f"connected: {sig}")
        return True

    def disconnect(self):
        self._stop.set()
        if self._th: self._th.join(1.0)
        if self.link:
            try: self.link.close()
            except OSError: pass
        self.link, self._th, self.live = None, None, {}

    def _poll(self):
        n, t0 = 0, time.time()
        while not self._stop.is_set():
            try:
                self.live = read_live(self.link, self.ini)
            except Exception as e:
                self.live = {}
                self.status.emit(f"link lost: {e}")
                return
            n += 1
            if time.time() - t0 >= 1.0:
                self.rate, n, t0 = n / (time.time() - t0), 0, time.time()
            time.sleep(0.04)                       # ~20 Hz, like TunerStudio's default


# ---------------------------------------------------------------- dashboard gauges
class GaugeWidget(QtWidgets.QWidget):
    changed = QtCore.Signal()
    GRIP = 14

    def __init__(self, parent, ecu: Ecu, var, style="dial"):
        super().__init__(parent)
        self.ecu, self.style = ecu, style
        self.set_var(var)
        self.setMinimumSize(90, 60)
        self.setMouseTracking(True)
        self._drag = None

    def set_var(self, var):
        self.var = var
        self.g = self.ecu.ini.gauge_for(var)
        if self.ecu.ini.channels[var].bits and self.style == "dial":
            self.style = "light"
        self.update()

    def to_json(self):
        r = self.geometry()
        return dict(var=self.var, style=self.style, x=r.x(), y=r.y(), w=r.width(), h=r.height())

    # --- interaction
    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            corner = e.position().x() > self.width() - self.GRIP and e.position().y() > self.height() - self.GRIP
            self._drag = ("size" if corner else "move", e.globalPosition().toPoint(), self.geometry())
            self.raise_()

    def mouseMoveEvent(self, e):
        p = e.position()
        self.setCursor(Qt.SizeFDiagCursor if p.x() > self.width() - self.GRIP and p.y() > self.height() - self.GRIP
                       else Qt.OpenHandCursor)
        if not self._drag: return
        kind, start, geo = self._drag
        d = e.globalPosition().toPoint() - start
        snap = lambda v: int(round(v / 10.0) * 10)
        if kind == "move":
            self.move(snap(geo.x() + d.x()), snap(geo.y() + d.y()))
        else:
            self.resize(max(90, snap(geo.width() + d.x())), max(60, snap(geo.height() + d.y())))

    def mouseReleaseEvent(self, e):
        if self._drag: self._drag = None; self.changed.emit()

    def contextMenuEvent(self, e):
        m = QtWidgets.QMenu(self)
        chm = m.addMenu("Channel")
        cats = {}
        for g in self.ecu.ini.gauges.values():
            cats.setdefault(g.category or "Other", []).append(g.var)
        listed = {v for vs in cats.values() for v in vs}
        cats["All channels"] = [v for v in self.ecu.ini.channels if v not in listed]
        for cat, vs in cats.items():
            sub = chm.addMenu(cat)
            for v in vs:
                a = sub.addAction(self.ecu.ini.gauge_for(v).title + f"  ({v})")
                a.triggered.connect(lambda _=False, v=v: (self.set_var(v), self.changed.emit()))
        stm = m.addMenu("Style")
        for s in STYLES:
            a = stm.addAction(s); a.setCheckable(True); a.setChecked(s == self.style)
            a.triggered.connect(lambda _=False, s=s: (setattr(self, "style", s), self.update(), self.changed.emit()))
        m.addSeparator()
        m.addAction("Remove").triggered.connect(lambda: (self.deleteLater(), QtCore.QTimer.singleShot(0, self.changed.emit)))
        m.exec(e.globalPos())

    # --- drawing
    def _zone(self, v):
        g = self.g
        if v <= g.lo_danger or v >= g.hi_danger: return RED
        if v <= g.lo_warn or v >= g.hi_warn: return AMBER
        return GREEN

    def _fmt(self, v):
        return f"{v:.{max(0, self.g.digits)}f}" if v is not None else "--"

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        r = self.rect().adjusted(2, 2, -2, -2)
        p.setPen(QtGui.QPen(QtGui.QColor(60, 64, 74), 1)); p.setBrush(PANEL)
        p.drawRoundedRect(r, 8, 8)
        v = self.ecu.live.get(self.var)
        getattr(self, "_paint_" + self.style)(p, r, v)
        p.setPen(QtGui.QPen(QtGui.QColor(80, 84, 94), 1))     # resize grip
        for k in (4, 8, 12):
            p.drawLine(r.right() - k, r.bottom() - 2, r.right() - 2, r.bottom() - k)

    def _title(self, p, rect, size=0.11):
        f = p.font(); f.setPixelSize(max(9, int(min(rect.width(), rect.height()) * size))); p.setFont(f)
        p.setPen(DIM)
        return f

    def _paint_dial(self, p, r, v):
        g = self.g
        side = min(r.width(), r.height() * 1.15)
        c = QtCore.QPointF(r.center().x(), r.top() + side * 0.55)
        rad = side * 0.42
        arc = QtCore.QRectF(c.x() - rad, c.y() - rad, 2 * rad, 2 * rad)
        span = 240.0
        def ang(x):     # value -> degrees (Qt: 0 = 3 o'clock, CCW positive)
            f = 0.0 if g.hi == g.lo else min(max((x - g.lo) / (g.hi - g.lo), 0.0), 1.0)
            return 210.0 - f * span
        w = max(3.0, rad * 0.12)
        def band(a, b, col):
            a, b = max(a, g.lo), min(b, g.hi)
            if b <= a: return
            p.setPen(QtGui.QPen(col, w, Qt.SolidLine, Qt.FlatCap))
            p.drawArc(arc, int(ang(a) * 16), int((ang(b) - ang(a)) * 16))
        band(g.lo, g.hi, QtGui.QColor(55, 60, 70))
        band(g.lo, g.lo_danger, RED); band(g.lo_danger, g.lo_warn, AMBER)
        band(g.hi_warn, g.hi_danger, AMBER); band(g.hi_danger, g.hi, RED)
        p.setPen(QtGui.QPen(DIM, 1))
        for k in range(11):
            a = math.radians(210.0 - k * span / 10)
            p1 = c + QtCore.QPointF(math.cos(a), -math.sin(a)) * (rad - w)
            p2 = c + QtCore.QPointF(math.cos(a), -math.sin(a)) * (rad - w - rad * (0.12 if k % 5 == 0 else 0.06))
            p.drawLine(p1, p2)
        if v is not None:
            a = math.radians(ang(v))
            tip = c + QtCore.QPointF(math.cos(a), -math.sin(a)) * (rad * 0.9)
            p.setPen(QtGui.QPen(self._zone(v), max(2.0, rad * 0.05), Qt.SolidLine, Qt.RoundCap))
            p.drawLine(c, tip)
        p.setBrush(INK); p.setPen(Qt.NoPen); p.drawEllipse(c, rad * 0.05, rad * 0.05)
        f = self._title(p, r, 0.09)
        p.drawText(QtCore.QRectF(r.left(), c.y() + rad * 0.55, r.width(), f.pixelSize() * 1.4), Qt.AlignCenter, g.title)
        f.setPixelSize(max(10, int(rad * 0.32))); f.setBold(True); p.setFont(f)
        p.setPen(INK if v is None else self._zone(v))
        p.drawText(QtCore.QRectF(r.left(), c.y() + rad * 0.12, r.width(), rad * 0.42), Qt.AlignCenter,
                   self._fmt(v) + (f" {g.units}" if g.units else ""))

    def _paint_digital(self, p, r, v):
        g = self.g
        f = self._title(p, r, 0.16)
        p.drawText(r.adjusted(8, 4, -8, 0), Qt.AlignLeft | Qt.AlignTop, g.title)
        p.drawText(r.adjusted(8, 4, -8, 0), Qt.AlignRight | Qt.AlignTop, g.units)
        f.setPixelSize(max(12, int(r.height() * 0.5))); f.setBold(True); f.setFamily("Monospace"); p.setFont(f)
        p.setPen(INK if v is None else self._zone(v))
        p.drawText(r.adjusted(8, int(r.height() * 0.25), -8, -4), Qt.AlignRight | Qt.AlignVCenter, self._fmt(v))

    def _paint_bar(self, p, r, v):
        g = self.g
        f = self._title(p, r, 0.18)
        p.drawText(r.adjusted(8, 4, -8, 0), Qt.AlignLeft | Qt.AlignTop, g.title)
        p.setPen(INK if v is None else self._zone(v))
        p.drawText(r.adjusted(8, 4, -8, 0), Qt.AlignRight | Qt.AlignTop, self._fmt(v) + (f" {g.units}" if g.units else ""))
        bar = QtCore.QRectF(r.left() + 8, r.top() + r.height() * 0.5, r.width() - 16, r.height() * 0.32)
        p.setPen(Qt.NoPen); p.setBrush(QtGui.QColor(55, 60, 70)); p.drawRoundedRect(bar, 4, 4)
        if v is not None and g.hi > g.lo:
            fr = min(max((v - g.lo) / (g.hi - g.lo), 0.0), 1.0)
            p.setBrush(self._zone(v)); p.drawRoundedRect(QtCore.QRectF(bar.left(), bar.top(), bar.width() * fr, bar.height()), 4, 4)

    def _paint_light(self, p, r, v):
        on = bool(v)
        d = min(r.height() * 0.55, r.width() * 0.35)
        c = QtCore.QPointF(r.left() + 10 + d / 2, r.center().y())
        p.setPen(Qt.NoPen); p.setBrush(GREEN if on else QtGui.QColor(60, 64, 74))
        p.drawEllipse(c, d / 2, d / 2)
        f = self._title(p, r, 0.2)
        p.setPen(INK if on else DIM)
        p.drawText(QtCore.QRectF(c.x() + d / 2 + 8, r.top(), r.right() - c.x() - d / 2 - 12, r.height()),
                   Qt.AlignLeft | Qt.AlignVCenter, self.g.title)


class Dashboard(QtWidgets.QWidget):
    DEFAULT = [("rpm", "dial"), ("map", "dial"), ("afr", "dial"), ("coolant", "bar"), ("iat", "bar"),
               ("batteryVoltage", "digital"), ("advance", "digital"), ("pulseWidth", "digital"),
               ("synced", "light"), ("cylSynced", "light"), ("seqSparkActive", "light"), ("seqFuelActive", "light"),
               ("dfcoActive", "light"), ("revLimited", "light")]

    def __init__(self, ecu: Ecu):
        super().__init__()
        self.ecu = ecu
        self.setAutoFillBackground(True)
        pal = self.palette(); pal.setColor(QtGui.QPalette.Window, BG); self.setPalette(pal)
        self._save_timer = QtCore.QTimer(self, singleShot=True, interval=500, timeout=self.save)
        if not self.load(LAYOUT):
            self.default_layout()
        QtCore.QTimer(self, interval=50, timeout=self._tick).start()

    def gauges(self):
        return [w for w in self.findChildren(GaugeWidget) if not w.isHidden()]

    def add(self, var, style="dial", geo=None):
        if var not in self.ecu.ini.channels: return None
        w = GaugeWidget(self, self.ecu, var, style)
        w.setGeometry(*(geo or (20, 20, 200, 180 if style == "dial" else 70)))
        w.changed.connect(self._save_timer.start)
        w.show()
        return w

    def default_layout(self):
        x = y = 10
        for var, style in self.DEFAULT:
            w, h = (210, 190) if style == "dial" else (210, 70) if style in ("digital", "bar") else (210, 44)
            if x + w > 1100: x, y = 10, y + 200
            self.add(var, style, (x, y, w, h))
            x += w + 10

    def contextMenuEvent(self, e):
        m = QtWidgets.QMenu(self)
        add = m.addMenu("Add gauge")
        for g in self.ecu.ini.gauges.values():
            add.addAction(f"{g.title}  ({g.var})").triggered.connect(
                lambda _=False, v=g.var, pos=e.pos(): (self.add(v, "dial", (pos.x(), pos.y(), 200, 180)), self._save_timer.start()))
        bits = add.addMenu("Indicator lights")
        for k, c in self.ecu.ini.channels.items():
            if c.bits:
                bits.addAction(k).triggered.connect(
                    lambda _=False, v=k, pos=e.pos(): (self.add(v, "light", (pos.x(), pos.y(), 200, 44)), self._save_timer.start()))
        m.addSeparator()
        m.addAction("Reset to default layout").triggered.connect(self.reset)
        m.addAction("Save layout as...").triggered.connect(self.save_as)
        m.addAction("Load layout...").triggered.connect(self.load_from)
        m.exec(e.globalPos())

    def reset(self):
        for w in self.gauges(): w.deleteLater()
        QtCore.QTimer.singleShot(0, lambda: (self.default_layout(), self.save()))

    def save(self, path=LAYOUT):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps([w.to_json() for w in self.gauges()], indent=1))

    def load(self, path):
        try: items = json.loads(Path(path).read_text())
        except (OSError, ValueError): return False
        for w in self.gauges(): w.deleteLater()
        for it in items:
            self.add(it["var"], it.get("style", "dial"), (it["x"], it["y"], it["w"], it["h"]))
        return True

    def save_as(self):
        fn, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save layout", str(CONFIG), "Layout (*.json)")
        if fn: self.save(Path(fn))

    def load_from(self):
        fn, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load layout", str(CONFIG), "Layout (*.json)")
        if fn and self.load(fn): self.save()

    def _tick(self):
        for w in self.gauges(): w.update()


# ---------------------------------------------------------------- trace view
LANES = ["crank", "comb12", "comb34", "ign1", "ign2", "ign3", "ign4", "inj1", "inj2", "inj3", "inj4",
         "crank_sync", "cyl_sync", "mode", "verdict", "skip", "fuel_pw"]
LANE_COL = {"crank": (150, 150, 160), "comb12": (90, 200, 120), "comb34": (90, 200, 120), "mode": (90, 160, 240),
            "verdict": (240, 170, 40), "skip": (230, 70, 60), "fuel_pw": (180, 120, 240)}


class TraceView(QtWidgets.QWidget):
    done = QtCore.Signal(object)

    def __init__(self, ecu: Ecu):
        super().__init__()
        self.ecu, self.recs, self.st = ecu, [], {}
        self._abort = threading.Event()
        self.done.connect(self._show)

        left = QtWidgets.QVBoxLayout()
        box = QtWidgets.QGroupBox("Record"); g = QtWidgets.QGridLayout(box)
        self.checks = {}
        for i, ch in enumerate(CHANNELS):
            cb = QtWidgets.QCheckBox(ch); cb.setChecked(True); self.checks[ch] = cb
            g.addWidget(cb, i // 2, i % 2)
        left.addWidget(box)
        tb = QtWidgets.QGroupBox("Trigger"); f = QtWidgets.QFormLayout(tb)
        self.trig = QtWidgets.QComboBox(); self.trig.addItems(["(none, manual stop)"] + CHANNELS)
        self.edge = QtWidgets.QComboBox(); self.edge.addItems(list(EDGES))
        self.pre = QtWidgets.QSpinBox(); self.pre.setRange(0, 4095); self.pre.setValue(2048)
        self.wait_pre = QtWidgets.QCheckBox("wait for full history")
        self.use_prog = QtWidgets.QCheckBox("use trigger program (below)")
        f.addRow("channel", self.trig); f.addRow("edge", self.edge); f.addRow("records before", self.pre); f.addRow(self.wait_pre)
        f.addRow(self.use_prog)
        left.addWidget(tb)
        pb = QtWidgets.QGroupBox("Trigger program: one stage per line"); pv = QtWidgets.QVBoxLayout(pb)
        self.prog = QtWidgets.QPlainTextEdit()
        self.prog.setPlaceholderText("verdict misfire c3 x3 within 1s\n\nmode 0\ncomb34 rise | comb12 rise within 2ms")
        self.prog.setFixedHeight(90)
        self.prog_msg = QtWidgets.QLabel(""); self.prog_msg.setWordWrap(True)
        self.prog.textChanged.connect(self._check_prog)
        pv.addWidget(self.prog); pv.addWidget(self.prog_msg)
        left.addWidget(pb)
        row = QtWidgets.QHBoxLayout()
        self.b_arm, self.b_force, self.b_stop = (QtWidgets.QPushButton(t) for t in ("Arm", "Force", "Stop"))
        for b in (self.b_arm, self.b_force, self.b_stop): row.addWidget(b)
        left.addLayout(row)
        self.state = QtWidgets.QLabel("idle"); left.addWidget(self.state)
        row2 = QtWidgets.QHBoxLayout()
        self.b_vcd, self.b_gtk = QtWidgets.QPushButton("Save VCD..."), QtWidgets.QPushButton("Open in GTKWave")
        row2.addWidget(self.b_vcd); row2.addWidget(self.b_gtk); left.addLayout(row2)
        left.addStretch(1)
        self.b_arm.clicked.connect(self.arm); self.b_force.clicked.connect(lambda: self._cmd("force"))
        self.b_stop.clicked.connect(lambda: self._cmd("stop"))
        self.b_vcd.clicked.connect(self.save_vcd); self.b_gtk.clicked.connect(self.gtkwave)

        pg.setConfigOptions(antialias=True, background=(18, 20, 24), foreground=(200, 204, 210))
        self.plot = pg.PlotWidget()
        self.plot.setLabel("bottom", "time from trigger", units="s")
        self.plot.showGrid(x=True, y=False, alpha=0.2)
        self.plot.getAxis("left").setTicks([[(-i, n) for i, n in enumerate(LANES)]])
        self.plot.setMouseEnabled(x=True, y=False)
        self.plot.setYRange(-len(LANES) + 0.2, 1.0)

        lay = QtWidgets.QHBoxLayout(self)
        w = QtWidgets.QWidget(); w.setLayout(left); w.setFixedWidth(270)
        lay.addWidget(w); lay.addWidget(self.plot, 1)

    def _check_prog(self):
        txt = self.prog.toPlainText()
        if not txt.strip(): self.prog_msg.setText(""); return
        try:
            conds, stages = parse_program(txt)
            self.prog_msg.setText(f"ok: {len(stages)} stage(s), {len(conds)} condition(s)")
            self.prog_msg.setStyleSheet("color: rgb(70,200,110)")
        except ValueError as e:
            self.prog_msg.setText(str(e)); self.prog_msg.setStyleSheet("color: rgb(230,70,60)")

    def _trace(self):
        if not self.ecu.link: raise IOError("not connected")
        return Trace(self.ecu.link)

    def _cmd(self, what):
        try:
            tr = self._trace()
            if what == "stop": self._abort.set(); tr.stop()
            else: tr.force()
        except Exception as e:
            self.state.setText(str(e))

    def arm(self):
        try: tr = self._trace()
        except Exception as e: self.state.setText(str(e)); return
        chans = [c for c, cb in self.checks.items() if cb.isChecked()]
        trig = None if self.trig.currentIndex() == 0 else self.trig.currentText()
        try:
            if self.use_prog.isChecked():
                tr.arm_program(self.prog.toPlainText(), chans, self.pre.value(), self.wait_pre.isChecked())
            else:
                tr.arm(trig, self.edge.currentText(), chans, self.pre.value(), self.wait_pre.isChecked())
        except Exception as e:
            self.state.setText(str(e)); return
        self._abort.clear()
        self.state.setText("armed")
        threading.Thread(target=self._wait, args=(tr,), daemon=True).start()

    def _wait(self, tr):
        try:
            while True:
                st = tr.status()
                msg = f"{['idle','armed','triggered','done'][st['state']]}  {st['count']}/{st['capacity']}"
                if st["trig_ch"] == 0xFE and st["state"] == 1:
                    ps = tr.program_status()
                    msg += f"   stage {ps['stage'] + 1}, hits {ps['hits']}, restarts {ps['restarts']}"
                QtCore.QMetaObject.invokeMethod(self.state, "setText", Qt.QueuedConnection, QtCore.Q_ARG(str, msg))
                if st["state"] == 3 or st["state"] == 0: break
                if self._abort.is_set(): tr.stop()
                time.sleep(0.1)
            self.done.emit(tr.read())
        except Exception as e:
            self.done.emit(e)

    def _show(self, res):
        if isinstance(res, Exception):
            self.state.setText(f"error: {res}"); return
        self.recs, self.st = res
        self.state.setText(f"done: {len(self.recs)} records, {self.st['dropped']} dropped")
        self.draw()

    def draw(self):
        self.plot.clear()
        if not self.recs: return
        trig = self.st.get("trig_t_us") if self.st.get("trig_ch", 0xFF) != 0xFF and self.st.get("trig_t_us") else None
        t0 = trig if trig else self.recs[0][0]
        rel = lambda t: ((t - t0 + 2**31) % 2**32 - 2**31) * 1e-6
        t_end = rel(self.recs[-1][0])
        levels = {}
        for t, ch, v, aux in self.recs:
            levels.setdefault(ch, []).append((rel(t), v, aux))
        for i, ch in enumerate(LANES):
            y0, ev = -i, levels.get(ch, [])
            if not ev: continue
            col = LANE_COL.get(ch, (90, 160, 240) if ch.startswith("ign") else (230, 230, 120))
            pen = pg.mkPen(col, width=1.4)
            if ch == "crank":
                xs = [x for x, _, _ in ev]
                self.plot.addItem(pg.ScatterPlotItem(xs, [y0 + 0.3] * len(xs), symbol="|", size=10, pen=pen))
            elif ch in ("verdict", "skip"):
                names = VERDICTS if ch == "verdict" else SKIPS
                for x, v, aux in ev:
                    txt = names[v] if v < len(names) else str(v)
                    if ch == "verdict" and aux: txt += f" c{aux}"
                    item = pg.TextItem(txt, color=col if txt != "burn" else (90, 140, 90), anchor=(0, 0.5))
                    item.setPos(x, y0 + 0.3); self.plot.addItem(item)
            elif ch == "fuel_pw":
                xs = [x for x, _, _ in ev] + [t_end]; vals = [a for _, _, a in ev]
                hi = max(vals) or 1
                ys = [y0 + 0.7 * a / hi for a in vals]
                self.plot.addItem(pg.PlotDataItem(xs, ys, stepMode="right", pen=pen))
            else:
                xs, ys = [rel(self.recs[0][0])], [y0]
                for x, v, _ in ev:
                    lvl = 0.7 if v else 0.0
                    if ch == "cyl_sync": lvl = 0.35 * v
                    if ch == "mode": lvl = 0.35 * v
                    if v == 2 and ch.startswith("comb"): xs += [x, x]; ys += [y0 + 0.7, y0]; continue
                    xs.append(x); ys.append(y0 + lvl)
                xs.append(t_end); ys.append(ys[-1])
                self.plot.addItem(self._step(xs, ys, pen))
        if trig:
            self.plot.addItem(pg.InfiniteLine(0.0, pen=pg.mkPen((230, 70, 60), width=1, style=Qt.DashLine)))
        self.plot.setXRange(rel(self.recs[0][0]), t_end)

    @staticmethod
    def _step(xs, ys, pen):
        sx, sy = [], []
        for k in range(len(xs)):
            if k: sx.append(xs[k]); sy.append(ys[k - 1])
            sx.append(xs[k]); sy.append(ys[k])
        return pg.PlotDataItem(sx, sy, pen=pen)

    def save_vcd(self, path=None):
        if not self.recs: self.state.setText("nothing captured yet"); return None
        if not path:
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save VCD", "capture.vcd", "VCD (*.vcd)")
            if not path: return None
        write_vcd(path, self.recs, self.st)
        self.state.setText(f"saved {path}")
        return path

    def gtkwave(self):
        exe = shutil.which("gtkwave")
        if not exe: self.state.setText("gtkwave not found on PATH"); return
        path = self.save_vcd(os.path.join(tempfile.gettempdir(), f"ecuscope_{int(time.time())}.vcd"))
        if path: subprocess.Popen([exe, path])


# ---------------------------------------------------------------- main window
class Main(QtWidgets.QMainWindow):
    def __init__(self, target, ini_path):
        super().__init__()
        self.setWindowTitle("ecuscope")
        self.ecu = Ecu(Ini(ini_path))
        bar = self.addToolBar("link"); bar.setMovable(False)
        self.target = QtWidgets.QLineEdit(target); self.target.setFixedWidth(220)
        self.b_conn = QtWidgets.QPushButton("Connect")
        self.info = QtWidgets.QLabel("not connected")
        bar.addWidget(QtWidgets.QLabel(" ECU ")); bar.addWidget(self.target); bar.addWidget(self.b_conn)
        bar.addSeparator(); bar.addWidget(self.info)
        self.b_conn.clicked.connect(self.toggle)
        self.target.returnPressed.connect(self.toggle)
        self.ecu.status.connect(self.info.setText, Qt.QueuedConnection)
        tabs = QtWidgets.QTabWidget()
        self.dash = Dashboard(self.ecu)
        tabs.addTab(self.dash, "Dashboard"); tabs.addTab(TraceView(self.ecu), "Trace")
        self.setCentralWidget(tabs)
        self.resize(1280, 800)
        self.rate = QtWidgets.QLabel(""); self.statusBar().addPermanentWidget(self.rate)
        QtCore.QTimer(self, interval=1000, timeout=lambda: self.rate.setText(
            f"{self.ecu.rate:.0f} reads/s" if self.ecu.link else "")).start()
        self.toggle()

    def toggle(self):
        if self.ecu.link:
            self.ecu.disconnect(); self.b_conn.setText("Connect"); self.info.setText("not connected")
        elif self.ecu.connect(self.target.text().strip()):
            self.b_conn.setText("Disconnect")

    def closeEvent(self, e):
        self.dash.save(); self.ecu.disconnect(); super().closeEvent(e)


def main():
    import argparse
    ap = argparse.ArgumentParser(description="stm_trionic dashboard + trace viewer")
    ap.add_argument("target", nargs="?", default=f"127.0.0.1:{TS_PORT}")
    ap.add_argument("--ini", default=str(DEFAULT_INI))
    a = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    pal = app.palette()
    for role, col in ((QtGui.QPalette.Window, PANEL), (QtGui.QPalette.Base, BG), (QtGui.QPalette.Text, INK),
                      (QtGui.QPalette.WindowText, INK), (QtGui.QPalette.Button, PANEL), (QtGui.QPalette.ButtonText, INK)):
        pal.setColor(role, col)
    app.setPalette(pal)
    w = Main(a.target, a.ini); w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
