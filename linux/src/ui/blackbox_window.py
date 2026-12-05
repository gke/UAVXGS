# ui/blackbox_window.py
"""
Post-flight Blackbox viewer.

Reads the raw SD image written by the FC through core.blackbox_decoder and
shows it in one window: a scrollable frame table, synchronised QPainter trace
lanes and a marker list of events. This is not ReplayWindow: ReplayWindow
re-drives the live GCS from a bench .rawlog, whereas this window decodes an
onboard 500 Hz control trace from a file. The optional Download button fetches
one flight extent over the ground link, block by block, into a local file;
playback itself still never touches the link.

Transport (PLAY / REW / FF / scrub) follows ReplayWindow's shape. Sequence
gaps from the decoder are shown as DROP events, never interpolated.
"""

import math
import mmap
import os

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (
    QAbstractItemView, QApplication, QFileDialog, QHBoxLayout, QInputDialog,
    QLabel, QListWidget, QListWidgetItem, QMainWindow, QMessageBox,
    QProgressDialog, QPushButton, QSlider, QTableWidget, QTableWidgetItem,
    QVBoxLayout, QWidget,
)

from core import blackbox_decoder as bb

WINDOW = 1000
TABLE_ROWS = 300
TICK_MS = 20
COLOURS = [
    QColor("#e74c3c"), QColor("#2ecc71"), QColor("#3498db"),
    QColor("#f1c40f"), QColor("#9b59b6"), QColor("#00ced1"),
]
BB_DL_REFUSAL = {
    1: "armed, logging or stopping",
    2: "SD card not ready or failed",
    3: "block outside downloadable range",
}


def line(value, colour, style=Qt.SolidLine):
    return value, colour, style


def frame_summary(frame):
    p = frame.payload
    if frame.kind == bb.TYPE_P:
        return (f"ang={p['angle'][0]:+.2f}/{p['angle'][1]:+.2f} "
                f"I={p['int_e'][0]:+.3f}/{p['int_e'][1]:+.3f} "
                f"D={p['d_term'][0]:+.4f} out={p['out'][0]:+.3f} "
                f"thr={p['throttle']:.3f}")
    if frame.kind == bb.TYPE_S:
        return (f"bat={p['battery'][0]:.2f}V sat={p['sats']} fix={p['fix']} "
                f"nav={p['nav_state']} brg={p['wp_bearing']:+.2f} "
                f"xtk={p['cross_track']:+.2f} kfalt={p['kf'][0]:.1f} "
                f"drop={p['drops']}")
    return f"{p['event_name']} {p['prev']}->{p['new']} ({p['value']})"


class TraceCanvas(QWidget):
    """Six stacked lanes drawn from the visible slice of the log."""

    LANES = (
        ("Rates rad/s (solid actual, dashed demand)", bb.TYPE_P,
         lambda p: [line(p["rate"][a], COLOURS[a]) for a in range(3)] +
                   [line(p["rate_des"][a], COLOURS[a], Qt.DashLine)
                    for a in range(3)]),
        ("Angle rad (solid actual, dashed demand, dotted IntE)", bb.TYPE_P,
         lambda p: [line(p["angle"][a], COLOURS[a]) for a in range(3)] +
                   [line(p["att_des"][a], COLOURS[a], Qt.DashLine)
                    for a in range(3)] +
                   [line(p["int_e"][a], COLOURS[a], Qt.DotLine)
                    for a in range(3)]),
        ("IntE solid / DTerm dashed", bb.TYPE_P,
         lambda p: [line(p["int_e"][a], COLOURS[a]) for a in range(3)] +
                   [line(p["d_term"][a], COLOURS[a], Qt.DashLine)
                    for a in range(3)]),
        ("Rate Out solid / throttle dashed", bb.TYPE_P,
         lambda p: [line(p["out"][a], COLOURS[a]) for a in range(3)] +
                   [line(p["throttle"], COLOURS[3], Qt.DashLine)]),
        ("Alt m solid / ROC / DesiredAlt dashed / FF", bb.TYPE_P,
         lambda p: [line(p["alt"], COLOURS[0]), line(p["roc"], COLOURS[1]),
                    line(p["desired_alt"], COLOURS[2], Qt.DashLine),
                    line(p["alt_hold"], COLOURS[3]),
                    line(p["tilt_ff"], COLOURS[4])]),
        ("Nav bearing/corrections rad + cross-track m", bb.TYPE_S,
         lambda p: [line(p["wp_bearing"], COLOURS[0]),
                    line(p["cross_track"], COLOURS[1]),
                    line(p["nav_corr"][0], COLOURS[2]),
                    line(p["nav_corr"][1], COLOURS[3]),
                    line(p["yaw_error"], COLOURS[4])]),
    )

    def __init__(self, parent=None):
        super().__init__(parent)
        self.log = None
        self.index = 0
        self.setMinimumSize(420, 420)
        self.setAutoFillBackground(True)
        self.setBackgroundRole(self.palette().Base)

    def set_log(self, log, index=0):
        self.log = log
        self.index = index
        self.update()

    def set_index(self, index):
        self.index = index
        self.update()

    def paintEvent(self, _event):
        qp = QPainter(self)
        qp.fillRect(self.rect(), self.palette().color(self.palette().Base))
        if not self.log or not self.log.count:
            qp.drawText(self.rect(), Qt.AlignCenter, "No Blackbox image loaded")
            return
        lo = max(0, min(self.index - WINDOW // 2, self.log.count - WINDOW))
        hi = min(self.log.count, lo + WINDOW)
        visible = [self.log.frame(i) for i in range(lo, hi)]
        w, h = self.width(), self.height()
        lane_h = h // len(self.LANES)
        for lane, (title, kind, get) in enumerate(self.LANES):
            top = lane * lane_h
            qp.drawRect(0, top + 1, w - 1, lane_h - 2)
            qp.drawText(5, top + 14, title)
            frames = [f for f in visible if f.kind == kind]
            if not frames:
                continue
            series = [[v for v, *_ in get(f.payload)] for f in frames]
            vals = [v for row in series for v in row if math.isfinite(v)]
            if not vals:
                continue
            vmin, vmax = min(vals), max(vals)
            if vmax - vmin < 1e-9:
                vmax = vmin + 1e-9
            plot_top, plot_h = top + 18, lane_h - 24
            zero = plot_top + plot_h * vmax / (vmax - vmin)
            qp.setPen(QPen(QColor("#bbbbbb"), 1, Qt.DotLine))
            qp.drawLine(0, int(zero), w, int(zero))
            for sid in range(len(series[0])):
                _, colour, style = get(frames[0].payload)[sid]
                qp.setPen(QPen(colour, 1, style))
                x0, y0 = 0, None
                for i in range(len(series)):
                    v = series[i][sid]
                    if not math.isfinite(v):
                        y0 = None
                        continue
                    x1 = int(i * (w - 1) / max(1, len(series) - 1))
                    y1 = int(plot_top + plot_h * (vmax - v) / (vmax - vmin))
                    if y0 is not None:
                        qp.drawLine(x0, y0, x1, y1)
                    x0, y0 = x1, y1
        cursor = int((self.index - lo) * (w - 1) / max(1, hi - lo - 1))
        qp.setPen(QPen(QColor("#ffffff"), 1))
        qp.drawLine(cursor, 0, cursor, h)


class BlackboxWindow(QMainWindow):
    def __init__(self, main_window=None, path=None):
        super().__init__()
        self.main = main_window
        self.log = None
        self._image = None
        self._image_fh = None
        self.index = 0
        self._playing = False
        self.setWindowTitle("Blackbox Viewer")
        self.setMinimumSize(1000, 620)
        self._build_ui()
        if path:
            self.load_file(path)

    def _build_ui(self):
        self._label = QLabel("No Blackbox image loaded")
        self._label.setStyleSheet("font-weight: bold;")
        self._open_btn = QPushButton("Open Image…")
        self._open_btn.clicked.connect(self.pick_file)
        self._download_btn = QPushButton("Download from FC…")
        self._download_btn.clicked.connect(self.download_from_fc)

        self._table = QTableWidget(0, 5)
        self._table.setHorizontalHeaderLabels(["ms", "T", "seq", "flags", "values"])
        self._table.horizontalHeader().setStretchLastSection(True)
        self._table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self._table.setAlternatingRowColors(True)

        self._flights = QListWidget()
        self._flights.itemClicked.connect(self._on_flight_clicked)
        self._events = QListWidget()
        self._events.itemClicked.connect(self._on_event_clicked)
        self._canvas = TraceCanvas(self)

        left = QVBoxLayout()
        left.addWidget(QLabel("Flight Index"))
        left.addWidget(self._flights, 1)
        left.addWidget(self._table, 3)
        left_w = QWidget()
        left_w.setLayout(left)

        right = QVBoxLayout()
        right.addWidget(self._canvas, 3)
        right.addWidget(QLabel("Events"))
        right.addWidget(self._events, 1)
        right_w = QWidget()
        right_w.setLayout(right)

        split = QHBoxLayout()
        split.addWidget(left_w, 1)
        split.addWidget(right_w, 2)

        self._play = QPushButton("PLAY")
        self._play.setCheckable(True)
        self._play.toggled.connect(self._on_play)
        self._rew = QPushButton("REW")
        self._rew.setAutoRepeat(True)
        self._rew.setAutoRepeatInterval(40)
        self._rew.clicked.connect(lambda: self._seek(-100))
        self._ff = QPushButton("FF")
        self._ff.setAutoRepeat(True)
        self._ff.setAutoRepeatInterval(40)
        self._ff.clicked.connect(lambda: self._seek(100))
        self._speed = QSlider(Qt.Horizontal)
        self._speed.setRange(25, 800)
        self._speed.setValue(100)
        self._speed_label = QLabel("1.0x")
        self._speed.valueChanged.connect(
            lambda v: self._speed_label.setText(f"{v / 100:.2f}x"))
        self._slider = QSlider(Qt.Horizontal)
        self._slider.setEnabled(False)
        self._slider.valueChanged.connect(self._on_scrub)
        self._time = QLabel("00:00.0 / 00:00.0")

        transport = QHBoxLayout()
        transport.addWidget(self._open_btn)
        transport.addWidget(self._download_btn)
        transport.addWidget(self._rew)
        transport.addWidget(self._play)
        transport.addWidget(self._ff)
        transport.addWidget(QLabel("Speed"))
        transport.addWidget(self._speed, 1)
        transport.addWidget(self._speed_label)
        transport.addWidget(self._slider, 3)
        transport.addWidget(self._time)

        v = QVBoxLayout()
        v.addWidget(self._label)
        v.addLayout(transport)
        v.addLayout(split, 1)
        self.setCentralWidget(QWidget())
        self.centralWidget().setLayout(v)

        self._timer = QTimer(self)
        self._timer.setInterval(TICK_MS)
        self._timer.timeout.connect(self._on_tick)

        self._dl = None
        self._dl_timer = QTimer(self)
        self._dl_timer.setSingleShot(True)
        self._dl_timer.setInterval(2000)
        self._dl_timer.timeout.connect(self._dl_fail_timeout)

    def pick_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Open Blackbox Image", "", "Blackbox image (*.bin *.raw *);;All files (*)")
        if path:
            self.load_file(path)

    def download_from_fc(self):
        if self._dl is not None:
            QMessageBox.information(self, "Blackbox", "A download is already running.")
            return
        main = self.main
        if main is None or not getattr(main, "connected", False):
            QMessageBox.information(self, "Blackbox", "Connect to the FC first.")
            return
        directory = QFileDialog.getExistingDirectory(self, "Save Blackbox Flight", "")
        if not directory:
            return
        self._dl_start("manifest", list(range(2 * bb.MANIFEST_COPY_BLOCKS)),
                       directory, "Reading SD flight index…")

    def _dl_start(self, phase, blocks, directory, label):
        progress = QProgressDialog(label, "Cancel", 0, len(blocks), self)
        progress.setWindowModality(Qt.WindowModal)
        progress.setMinimumDuration(0)
        progress.setValue(0)
        progress.canceled.connect(self._dl_cancel)
        self._dl = {"phase": phase, "blocks": blocks, "idx": 0,
                    "dir": directory, "progress": progress,
                    "fh": None, "path": "", "buf": bytearray(),
                    "bytes": 0, "label": label}
        self._download_btn.setEnabled(False)
        self._dl_request()

    def _dl_progress_label(self):
        d = self._dl
        total = len(d["blocks"]) * bb.SECTOR
        done = d["bytes"]
        return f"{d['label']} {done:,}/{total:,} B ({d['idx']}/{len(d['blocks'])} blocks)"

    def _dl_request(self):
        d = self._dl
        if d is None:
            return
        if d["idx"] >= len(d["blocks"]):
            self._dl_finish()
            return
        d["progress"].setLabelText(self._dl_progress_label())
        self.main.request_bb_block(d["blocks"][d["idx"]])
        self._dl_timer.start()

    def on_bb_block(self, block, crc, data):
        d = self._dl
        if d is None:
            return
        self._dl_timer.stop()
        expected = d["blocks"][d["idx"]]
        if block != expected or len(data) != bb.SECTOR or bb.crc32(data) != crc:
            self._dl_abort(f"Bad SD block {expected} "
                           f"(echo={block}, len={len(data)}).")
            return
        if d["phase"] == "manifest":
            d["buf"].extend(data)
        else:
            d["fh"].write(data)
        d["idx"] += 1
        d["bytes"] += len(data)
        d["progress"].setValue(d["idx"])
        d["progress"].setLabelText(self._dl_progress_label())
        if d["progress"].wasCanceled():
            self._dl_cancel()
            return
        self._dl_request()

    def on_bb_ack(self, ok, reason=0):
        if self._dl is not None and not ok:
            block = self._dl["blocks"][self._dl["idx"]]
            self._dl_abort(f"FC refused SD block {block} "
                           f"({BB_DL_REFUSAL.get(reason, 'must be disarmed and not logging')}).")

    def _dl_fail_timeout(self):
        if self._dl is not None:
            block = self._dl["blocks"][self._dl["idx"]]
            self._dl_abort(f"FC did not return SD block {block} (2 s timeout).")

    def _dl_cancel(self):
        self._dl_abort("Download cancelled; no flight image was saved.")

    def _dl_abort(self, message):
        d = self._dl
        self._dl_timer.stop()
        self._dl = None
        self._download_btn.setEnabled(True)
        if d is not None:
            d["progress"].canceled.disconnect()
            d["progress"].close()
            if d["fh"] is not None:
                d["fh"].close()
                if os.path.exists(d["path"]):
                    os.unlink(d["path"])
        QMessageBox.warning(self, "Blackbox", message)

    def _dl_finish(self):
        d = self._dl
        if d is None:
            return
        if d["phase"] == "manifest":
            try:
                manifest = bb.decode_manifest(bytes(d["buf"]))
            except ValueError as exc:
                self._dl_abort(f"Cannot decode SD flight index: {exc}")
                return
            entries = [e for e in manifest.flights() if e.status == 2]
            if not entries:
                self._dl_abort("SD flight index has no closed flights.")
                return
            labels = [f"#{e.id} {e.status_name} blocks={e.length_blocks}"
                      for e in entries]
            choice, ok = QInputDialog.getItem(
                self, "Download Flight", "Flight:", labels, 0, False)
            if not ok:
                self._dl_cancel()
                return
            entry = entries[labels.index(choice)]
            path, _ = QFileDialog.getSaveFileName(
                self, "Save Flight Image",
                os.path.join(d["dir"], f"flight_{entry.id}.bbimg"),
                "Blackbox image (*.bbimg *.bin *.raw);;All files (*)")
            if not path:
                self._dl_cancel()
                return
            blocks = list(range(entry.start_block,
                                entry.start_block + entry.length_blocks))
            if not blocks:
                self._dl_abort(f"Flight #{entry.id} has no logged blocks.")
                return
            try:
                d["fh"] = open(path, "wb")
            except OSError as exc:
                self._dl_abort(f"Cannot create {path}: {exc}")
                return
            d["path"] = path
            d["phase"] = "flight"
            d["blocks"] = blocks
            d["idx"] = 0
            d["bytes"] = 0
            d["label"] = f"Downloading flight #{entry.id}…"
            d["progress"].setMaximum(len(blocks))
            d["progress"].setValue(0)
            d["progress"].setLabelText(self._dl_progress_label())
            self._dl_request()
            return

        d["fh"].close()
        d["fh"] = None
        d["progress"].canceled.disconnect()
        d["progress"].close()
        path = d["path"]
        self._dl = None
        self._download_btn.setEnabled(True)
        self.load_file(path)
        self.main.log_debug(f"✅ Downloaded flight image {path}", "Info")

    def _close_image(self):
        if self._image is not None:
            self._image.close()
            self._image = None
        if self._image_fh is not None:
            self._image_fh.close()
            self._image_fh = None

    def load_file(self, path):
        self._close_image()
        try:
            self._image_fh = open(path, "rb")
            self._image = mmap.mmap(
                self._image_fh.fileno(), 0, access=mmap.ACCESS_READ)
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, "Blackbox", f"Cannot read {path}:\n{exc}")
            self._close_image()
            return

        self._flights.clear()
        try:
            manifest = bb.decode_manifest(self._image)
            entries = manifest.flights()
        except ValueError:
            manifest, entries = None, ()
        if entries:
            for entry in entries:
                text = (f"#{entry.id} {entry.status_name} "
                        f"block={entry.start_block} len={entry.length_blocks}")
                item = QListWidgetItem(text)
                item.setData(Qt.UserRole, entry)
                self._flights.addItem(item)
        else:
            item = QListWidgetItem("Single image")
            item.setData(Qt.UserRole, None)
            self._flights.addItem(item)
        self._flights.setCurrentRow(0)
        self._select_flight(self._flights.currentItem(), path)

    def _on_flight_clicked(self, item):
        self._select_flight(item, getattr(self, "_path", ""))

    def _select_flight(self, item, path):
        if item is None or self._image is None:
            return
        self._path = path
        entry = item.data(Qt.UserRole)
        try:
            if entry is not None:
                start = entry.start_block * bb.SECTOR
                end = min(len(self._image),
                          start + entry.length_blocks * bb.SECTOR)
                log = bb.scan(self._image, start, end)
            else:
                log = bb.scan(self._image)
        except ValueError as exc:
            QMessageBox.warning(self, "Blackbox", f"Cannot decode flight:\n{exc}")
            return
        self.log = log
        self.index = 0
        self._slider.setEnabled(bool(log.count))
        self._slider.setMaximum(max(0, log.count - 1))
        self._slider.setValue(0)
        self._canvas.set_log(log, 0)
        status = "complete" if log.complete else f"truncated: {log.error}"
        origin = (f"flight #{entry.id}" if entry is not None else "image")
        self._label.setText(
            f"{os.path.basename(path)}  {origin}  AF={log.header.airframe_name}  "
            f"frames={log.count}  drops={len(log.drops)}  {status}")
        self._fill_events()
        self._refresh()

    def _fill_events(self):
        self._events.clear()
        for i, f in self.log.events:
            item = QListWidgetItem(f"{f.time_us / 1000:.1f} ms  {frame_summary(f)}")
            item.setData(Qt.UserRole, i)
            self._events.addItem(item)
        for d in self.log.drops:
            item = QListWidgetItem(f"DROP  seq {d.last_seq} -> {d.next_seq} "
                                   f"at {d.time_us / 1000:.1f} ms")
            self._events.addItem(item)

    def _on_event_clicked(self, item):
        idx = item.data(Qt.UserRole)
        if idx is not None:
            self._slider.setValue(idx)

    def _seek(self, amount):
        self._slider.setValue(max(0, min(self._slider.maximum(),
                                         self._slider.value() + amount)))

    def _on_play(self, on):
        self._playing = on
        self._play.setText("STOP" if on else "PLAY")
        if on:
            self._timer.start()
        else:
            self._timer.stop()

    def _on_tick(self):
        if not self.log or not self.log.count:
            return
        step = max(1, int(bb.RATE_HZ * TICK_MS / 1000 * self._speed.value() / 100))
        nxt = self._slider.value() + step
        if nxt >= self._slider.maximum():
            self._play.setChecked(False)
            return
        self._slider.setValue(nxt)

    def _on_scrub(self, value):
        self.index = value
        self._canvas.set_index(value)
        self._refresh()

    def _refresh(self):
        if not self.log or not self.log.count:
            return
        total_us = self.log.duration_us
        cur_us = self.log.frame(self.index).time_us - self.log.frame(0).time_us

        def hms(us):
            return f"{us // 60000000:02d}:{(us // 1000000) % 60:02d}.{(us // 100000) % 10}"

        self._time.setText(f"{hms(cur_us)} / {hms(total_us)}")
        lo = max(0, self.index - TABLE_ROWS // 2)
        hi = min(self.log.count, lo + TABLE_ROWS)
        self._table.setRowCount(hi - lo)
        for row, i in enumerate(range(lo, hi)):
            f = self.log.frame(i)
            cells = (f"{f.time_us / 1000:.1f}", f.type_name, str(f.seq),
                     "0x%02x" % f.flags, frame_summary(f))
            for col, text in enumerate(cells):
                self._table.setItem(row, col, QTableWidgetItem(text))
        if lo <= self.index < hi:
            self._table.selectRow(self.index - lo)


if __name__ == "__main__":
    import sys
    app = QApplication(sys.argv)
    win = BlackboxWindow()
    win.show()
    sys.exit(app.exec_())
