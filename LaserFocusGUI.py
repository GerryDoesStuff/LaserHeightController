# z_controller_gui.py
#
# Minimal PC controller for the Arduino Mega firmware (SET/GO/STOP/STATUS + MOTOR_ON/OFF).
#
# Features
# - COM port selector + connect/disconnect + baud selector (default 115200)
# - Target position input with range validation [-200, +200] mm
# - Maintain checkbox: SET (checked) vs GO (unchecked)
# - Step size control: 0.1 .. 10.0 mm
# - Step Up/Down buttons (relative moves based on live measured position)
# - STOP button
# - MOTOR ON / MOTOR OFF buttons
# - Live position + mode display from STATUS polling
# - Persistent table of named positions: Name / Value / Comment (JSON in AppData)
# - Export/Import table as CSV
# - Log panel hidden by default; shown via "Open log" toggle button
# - Remembers window geometry (size/position) and log-open state across restarts
#
# Dependencies:
#   pip install pyqt5 pyserial
#
# Run:
#   python z_controller_gui.py

import csv
import json
import re
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, List

import serial
import serial.tools.list_ports

from PyQt5.QtCore import (
    QObject,
    QThread,
    QTimer,
    Qt,
    QStandardPaths,
    QSettings,
    pyqtSignal,
    pyqtSlot,
)
from PyQt5.QtGui import QDoubleValidator, QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
    QInputDialog,
    QFileDialog,
)

# -------- Protocol parsing --------
STATUS_RE = re.compile(
    r"meas_mm=(?P<meas>[-+]?\d+(?:\.\d+)?)\s+set_mm=(?P<set>[-+]?\d+(?:\.\d+)?)\s+mode=(?P<mode>\w+)"
)

OK_LINE = "ok"
ERR_PREFIX = "err "

TARGET_MIN_MM = -200.0
TARGET_MAX_MM = 200.0

STEP_MIN_MM = 0.1
STEP_MAX_MM = 10.0

DEFAULT_BAUD = 115200
STATUS_POLL_MS = 250  # 4 Hz

ORG_NAME = "LFF"
APP_NAME = "LaserFocusGUI"


@dataclass
class SavedPosition:
    name: str
    mm: float
    comment: str = ""


def positions_file_path() -> Path:
    base = QStandardPaths.writableLocation(QStandardPaths.AppDataLocation)
    p = Path(base)
    p.mkdir(parents=True, exist_ok=True)
    return p / "saved_positions.json"


def normalize_float_text(s: str) -> str:
    return s.strip().replace(",", ".")


# -------- Serial worker (runs in QThread) --------
class SerialWorker(QObject):
    line_received = pyqtSignal(str)
    connected = pyqtSignal(str)
    disconnected = pyqtSignal()
    error = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self._ser: Optional[serial.Serial] = None
        self._want_run = False

    @pyqtSlot(str, int)
    def open(self, port: str, baud: int):
        try:
            self._ser = serial.Serial(
                port=port,
                baudrate=baud,
                timeout=0.1,
                write_timeout=0.5,
            )
            self._want_run = True
            self.connected.emit(port)
        except Exception as e:
            self._ser = None
            self._want_run = False
            self.error.emit(f"open failed: {e}")

    @pyqtSlot()
    def close(self):
        self._want_run = False
        try:
            if self._ser and self._ser.is_open:
                self._ser.close()
        except Exception:
            pass
        self._ser = None
        self.disconnected.emit()

    @pyqtSlot(str)
    def write_line(self, line: str):
        if not self._ser or not self._ser.is_open:
            return
        try:
            self._ser.write((line.strip() + "\n").encode("utf-8"))
        except Exception as e:
            self.error.emit(f"write failed: {e}")

    @pyqtSlot()
    def loop(self):
        while True:
            if not self._want_run or not self._ser or not self._ser.is_open:
                time.sleep(0.05)
                continue
            try:
                b = self._ser.readline()
                if not b:
                    continue
                s = b.decode("utf-8", errors="replace").strip()
                if s:
                    self.line_received.emit(s)
            except Exception as e:
                self.error.emit(f"read failed: {e}")
                try:
                    if self._ser and self._ser.is_open:
                        self._ser.close()
                except Exception:
                    pass
                self._ser = None
                self._want_run = False
                self.disconnected.emit()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Z Controller")
        self.settings = QSettings(ORG_NAME, APP_NAME)

        # state
        self._connected = False
        self._awaiting_terminal = False
        self._pending_status = False
        self._last_meas_mm: Optional[float] = None
        self._last_mode: str = "IDLE"

        # persistence
        self._saved: List[SavedPosition] = []
        self._load_saved()

        # serial thread
        self.worker = SerialWorker()
        self.thread = QThread(self)
        self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.loop)
        self.worker.line_received.connect(self._on_line)
        self.worker.connected.connect(self._on_connected)
        self.worker.disconnected.connect(self._on_disconnected)
        self.worker.error.connect(self._on_error)
        self.thread.start()

        # polling timer
        self.poll = QTimer(self)
        self.poll.setInterval(STATUS_POLL_MS)
        self.poll.timeout.connect(self._poll_status)

        self._build_ui()
        self._restore_ui_state()
        self._refresh_ports()
        self._set_controls_enabled(False)

    # ----- UI layout -----
    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        main = QVBoxLayout(root)

        top_row = QHBoxLayout()

        # --- Connection ---
        conn_box = QGroupBox("Connection")
        conn_layout = QGridLayout(conn_box)

        self.port_combo = QComboBox()
        self.refresh_btn = QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self._refresh_ports)

        self.baud_combo = QComboBox()
        for b in ["9600", "19200", "38400", "57600", "115200"]:
            self.baud_combo.addItem(b)
        self.baud_combo.setCurrentText(str(DEFAULT_BAUD))

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self._toggle_connect)

        self.conn_label = QLabel("Disconnected")
        self.conn_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)

        self.log_toggle_btn = QPushButton("Open log")
        self.log_toggle_btn.setCheckable(True)
        self.log_toggle_btn.toggled.connect(self._toggle_log)

        conn_layout.addWidget(QLabel("Port:"), 0, 0)
        conn_layout.addWidget(self.port_combo, 0, 1)
        conn_layout.addWidget(self.refresh_btn, 0, 2)
        conn_layout.addWidget(QLabel("Baud:"), 1, 0)
        conn_layout.addWidget(self.baud_combo, 1, 1)
        conn_layout.addWidget(self.connect_btn, 1, 2)
        conn_layout.addWidget(self.conn_label, 2, 0, 1, 2)
        conn_layout.addWidget(self.log_toggle_btn, 2, 2)

        # --- Move ---
        move_box = QGroupBox("Move")
        move_layout = QGridLayout(move_box)

        self.target_edit = QLineEdit()
        self.target_edit.setPlaceholderText("Target (mm), range -200..200")
        self.target_edit.setValidator(QDoubleValidator(TARGET_MIN_MM, TARGET_MAX_MM, 3))
        self.target_edit.returnPressed.connect(self._move_to)

        self.maintain_cb = QCheckBox("Maintain position (SET)")
        self.maintain_cb.setChecked(True)

        self.move_btn = QPushButton("Move To")
        self.move_btn.clicked.connect(self._move_to)

        self.stop_btn = QPushButton("STOP")
        self.stop_btn.setStyleSheet("font-weight: bold;")
        self.stop_btn.clicked.connect(self._stop)

        self.motor_on_btn = QPushButton("MOTOR ON")
        self.motor_on_btn.clicked.connect(lambda: self._send_user("MOTOR_ON"))
        self.motor_off_btn = QPushButton("MOTOR OFF")
        self.motor_off_btn.clicked.connect(lambda: self._send_user("MOTOR_OFF"))

        self.step_spin = QDoubleSpinBox()
        self.step_spin.setDecimals(1)
        self.step_spin.setRange(STEP_MIN_MM, STEP_MAX_MM)
        self.step_spin.setSingleStep(0.1)
        self.step_spin.setValue(1.0)

        f = QFont()
        f.setPointSize(14)

        self.down_btn = QPushButton("▼")
        self.down_btn.setFont(f)
        self.down_btn.clicked.connect(lambda: self._step(-1))

        self.up_btn = QPushButton("▲")
        self.up_btn.setFont(f)
        self.up_btn.clicked.connect(lambda: self._step(+1))

        self.current_label = QLabel("Current: — mm")
        self.mode_label = QLabel("Mode: IDLE")
        self.motion_label = QLabel("Motion: —")

        move_layout.addWidget(QLabel("Target (mm):"), 0, 0)
        move_layout.addWidget(self.target_edit, 0, 1, 1, 3)
        move_layout.addWidget(self.stop_btn, 1, 0)
        move_layout.addWidget(self.maintain_cb, 1, 1, 1, 2)
        move_layout.addWidget(self.move_btn, 1, 3)

        move_layout.addWidget(QLabel("Step (mm):"), 2, 0)
        move_layout.addWidget(self.step_spin, 2, 1)
        move_layout.addWidget(self.down_btn, 2, 2)
        move_layout.addWidget(self.up_btn, 2, 3)

        move_layout.addWidget(self.motor_on_btn, 3, 0, 1, 2)
        move_layout.addWidget(self.motor_off_btn, 3, 2, 1, 2)

        move_layout.addWidget(self.current_label, 4, 0, 1, 2)
        move_layout.addWidget(self.mode_label, 4, 2)
        move_layout.addWidget(self.motion_label, 4, 3)

        top_row.addWidget(conn_box, 2)
        top_row.addWidget(move_box, 3)
        main.addLayout(top_row)

        # --- Saved positions ---
        saved_box = QGroupBox("Saved positions")
        saved_layout = QVBoxLayout(saved_box)

        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["Name", "Value (mm)", "Comment"])
        self.table.setSelectionBehavior(self.table.SelectRows)
        self.table.setEditTriggers(self.table.NoEditTriggers)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.cellDoubleClicked.connect(self._table_double_click)

        btn_row = QHBoxLayout()
        self.save_btn = QPushButton("Save target")
        self.save_btn.clicked.connect(self._save_target)
        self.delete_btn = QPushButton("Delete selected")
        self.delete_btn.clicked.connect(self._delete_selected)
        self.edit_comment_btn = QPushButton("Edit comment")
        self.edit_comment_btn.clicked.connect(self._edit_comment)

        self.export_btn = QPushButton("Export CSV")
        self.export_btn.clicked.connect(self._export_csv)
        self.import_btn = QPushButton("Import CSV")
        self.import_btn.clicked.connect(self._import_csv)

        btn_row.addWidget(self.save_btn)
        btn_row.addWidget(self.edit_comment_btn)
        btn_row.addWidget(self.delete_btn)
        btn_row.addSpacing(12)
        btn_row.addWidget(self.export_btn)
        btn_row.addWidget(self.import_btn)
        btn_row.addStretch(1)

        saved_layout.addWidget(self.table)
        saved_layout.addLayout(btn_row)
        main.addWidget(saved_box)

        # --- Log (hidden by default) ---
        self.log_box = QGroupBox("Log")
        log_layout = QVBoxLayout(self.log_box)
        self.log_label = QLabel("")
        self.log_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.log_label.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        self.log_label.setStyleSheet("background:#111;color:#ddd;padding:8px;")
        self.log_label.setMinimumHeight(140)
        log_layout.addWidget(self.log_label)

        self.log_box.setVisible(False)
        main.addWidget(self.log_box)

        self._update_table()

    # ----- UI state persistence (window geometry + log-open) -----
    def _restore_ui_state(self):
        geom = self.settings.value("window/geometry", None)
        if geom is not None:
            try:
                self.restoreGeometry(geom)
            except Exception:
                pass
        else:
            self.resize(980, 520)

        log_open = self.settings.value("ui/log_open", False, type=bool)
        self.log_toggle_btn.blockSignals(True)
        self.log_toggle_btn.setChecked(bool(log_open))
        self.log_toggle_btn.blockSignals(False)
        self._toggle_log(bool(log_open))

    def _save_ui_state(self):
        try:
            self.settings.setValue("window/geometry", self.saveGeometry())
            self.settings.setValue("ui/log_open", self.log_toggle_btn.isChecked())
            self.settings.sync()
        except Exception:
            pass

    def _toggle_log(self, checked: bool):
        self.log_box.setVisible(checked)
        self.log_toggle_btn.setText("Close log" if checked else "Open log")

    # ----- Persistence: saved positions -----
    def _load_saved(self):
        self._saved = []
        p = positions_file_path()
        if not p.exists():
            return
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
            if isinstance(data, list):
                for it in data:
                    if not isinstance(it, dict):
                        continue
                    if "name" not in it or "mm" not in it:
                        continue
                    self._saved.append(
                        SavedPosition(
                            name=str(it["name"]),
                            mm=float(it["mm"]),
                            comment=str(it.get("comment", "")),
                        )
                    )
        except Exception:
            self._saved = []

    def _save_saved(self):
        p = positions_file_path()
        data = [{"name": s.name, "mm": s.mm, "comment": s.comment} for s in self._saved]
        p.write_text(json.dumps(data, indent=2), encoding="utf-8")

    def _update_table(self):
        self.table.setRowCount(len(self._saved))
        for r, s in enumerate(self._saved):
            self.table.setItem(r, 0, QTableWidgetItem(s.name))
            self.table.setItem(r, 1, QTableWidgetItem(f"{s.mm:.3f}"))
            self.table.setItem(r, 2, QTableWidgetItem(s.comment))
        self.table.resizeColumnsToContents()

    # ----- CSV import/export -----
    def _export_csv(self):
        if not self._saved:
            QMessageBox.information(self, "Nothing to export", "No saved positions.")
            return
        fn, _ = QFileDialog.getSaveFileName(
            self, "Export CSV", "positions.csv", "CSV files (*.csv)"
        )
        if not fn:
            return
        try:
            with open(fn, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["name", "mm", "comment"])
                for s in self._saved:
                    w.writerow([s.name, f"{s.mm:.6f}", s.comment])
            QMessageBox.information(self, "Exported", f"Exported {len(self._saved)} entries.")
        except Exception as e:
            QMessageBox.critical(self, "Export failed", str(e))

    def _import_csv(self):
        fn, _ = QFileDialog.getOpenFileName(
            self, "Import CSV", "", "CSV files (*.csv)"
        )
        if not fn:
            return

        merge = QMessageBox.question(
            self,
            "Import mode",
            "Merge into existing entries?\n\nYes: merge/overwrite by name\nNo: replace entire table",
            QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel,
        )
        if merge == QMessageBox.Cancel:
            return
        do_merge = (merge == QMessageBox.Yes)

        imported: List[SavedPosition] = []
        try:
            with open(fn, "r", newline="", encoding="utf-8-sig") as f:
                r = csv.DictReader(f)
                # Accept either headered or plain 3 columns; if headers missing, DictReader gives None keys.
                if r.fieldnames is None:
                    raise ValueError("CSV has no header row. Expected: name,mm,comment.")
                # Normalize headers
                fields = [h.strip().lower() if h else "" for h in r.fieldnames]
                if "name" not in fields or "mm" not in fields:
                    raise ValueError("CSV header must contain at least 'name' and 'mm' columns.")
                for row in r:
                    name = (row.get("name") or row.get("Name") or "").strip()
                    mm_txt = (row.get("mm") or row.get("MM") or "").strip()
                    comment = (row.get("comment") or row.get("Comment") or "").strip()
                    if not name or not mm_txt:
                        continue
                    try:
                        mm = float(normalize_float_text(mm_txt))
                    except Exception:
                        continue
                    if mm < TARGET_MIN_MM or mm > TARGET_MAX_MM:
                        continue
                    imported.append(SavedPosition(name=name, mm=mm, comment=comment))
        except Exception as e:
            QMessageBox.critical(self, "Import failed", str(e))
            return

        if not imported:
            QMessageBox.information(self, "No entries", "No valid rows found in CSV.")
            return

        if not do_merge:
            self._saved = imported
        else:
            by_name = {s.name: s for s in self._saved}
            for s in imported:
                by_name[s.name] = s
            self._saved = list(by_name.values())

        self._saved.sort(key=lambda x: x.name.lower())
        self._save_saved()
        self._update_table()
        QMessageBox.information(self, "Imported", f"Imported {len(imported)} rows.")

    # ----- Logging -----
    def _log(self, s: str, max_lines: int = 18):
        lines = self.log_label.text().splitlines() if self.log_label.text() else []
        lines.append(s)
        if len(lines) > max_lines:
            lines = lines[-max_lines:]
        self.log_label.setText("\n".join(lines))

    # ----- Connection -----
    def _refresh_ports(self):
        self.port_combo.clear()
        for p in serial.tools.list_ports.comports():
            self.port_combo.addItem(f"{p.device} — {p.description}", p.device)

    def _toggle_connect(self):
        if self._connected:
            self.worker.close()
            return
        port = self.port_combo.currentData()
        if not port:
            QMessageBox.warning(self, "No port", "Select a COM port.")
            return
        try:
            baud = int(self.baud_combo.currentText())
        except Exception:
            baud = DEFAULT_BAUD
        self.worker.open(port, baud)

    @pyqtSlot(str)
    def _on_connected(self, port: str):
        self._connected = True
        self.conn_label.setText(f"Connected: {port}")
        self.connect_btn.setText("Disconnect")
        self._set_controls_enabled(True)
        self._awaiting_terminal = False
        self._pending_status = False
        self.poll.start()
        self._log("connected")

    @pyqtSlot()
    def _on_disconnected(self):
        self._connected = False
        self.conn_label.setText("Disconnected")
        self.connect_btn.setText("Connect")
        self._set_controls_enabled(False)
        self._awaiting_terminal = False
        self._pending_status = False
        self.poll.stop()
        self._log("disconnected")

    @pyqtSlot(str)
    def _on_error(self, msg: str):
        self._log(f"serial error: {msg}")
        if self._connected:
            self.worker.close()

    def _set_controls_enabled(self, en: bool):
        for w in (
            self.target_edit,
            self.maintain_cb,
            self.move_btn,
            self.stop_btn,
            self.step_spin,
            self.up_btn,
            self.down_btn,
            self.motor_on_btn,
            self.motor_off_btn,
            self.save_btn,
            self.delete_btn,
            self.edit_comment_btn,
            self.export_btn,
            self.import_btn,
        ):
            w.setEnabled(en)

    # ----- Command sending / completion -----
    def _send(self, cmd: str, user_command: bool):
        if not self._connected:
            return
        self.worker.write_line(cmd)
        self._log(f"> {cmd}")
        if user_command:
            self._awaiting_terminal = True
        else:
            self._pending_status = True

    def _send_user(self, cmd: str):
        self._send(cmd, user_command=True)

    def _poll_status(self):
        if not self._connected:
            return
        if self._awaiting_terminal or self._pending_status:
            return
        self._send("STATUS", user_command=False)

    # ----- UI actions -----
    def _read_target_mm(self) -> Optional[float]:
        s = normalize_float_text(self.target_edit.text())
        if not s:
            QMessageBox.warning(self, "Missing target", "Enter a target position (mm).")
            return None
        try:
            v = float(s)
        except Exception:
            QMessageBox.warning(self, "Bad target", "Target must be a number (mm).")
            return None
        if v < TARGET_MIN_MM or v > TARGET_MAX_MM:
            QMessageBox.warning(self, "Out of range", "Target must be within -200 .. +200 mm.")
            return None
        return v

    def _move_to(self):
        if not self._connected:
            return
        v = self._read_target_mm()
        if v is None:
            return
        cmd = "SET" if self.maintain_cb.isChecked() else "GO"
        self._send(f"{cmd} {v:.3f}", user_command=True)

    def _stop(self):
        if not self._connected:
            return
        self._send("STOP", user_command=True)

    def _step(self, direction: int):
        if self._last_meas_mm is None:
            QMessageBox.information(self, "No position yet", "Wait until the controller reports a position (STATUS).")
            return
        step = float(self.step_spin.value())
        new_target = self._last_meas_mm + direction * step
        if new_target < TARGET_MIN_MM or new_target > TARGET_MAX_MM:
            QMessageBox.warning(self, "Out of range", "Step move would exceed -200 .. +200 mm.")
            return
        self.target_edit.setText(f"{new_target:.3f}")
        self._move_to()

    # ----- Saved positions -----
    def _table_double_click(self, row: int, col: int):
        if row < 0 or row >= len(self._saved):
            return
        self.target_edit.setText(f"{self._saved[row].mm:.3f}")

    def _selected_row_indices(self):
        return sorted({i.row() for i in self.table.selectedIndexes()})

    def _save_target(self):
        v = self._read_target_mm()
        if v is None:
            return

        name, ok = QInputDialog.getText(self, "Save position", "Name:")
        if not ok:
            return
        name = name.strip()
        if not name:
            QMessageBox.warning(self, "Missing name", "Name cannot be empty.")
            return

        comment, ok2 = QInputDialog.getText(self, "Save position", "Comment (optional):")
        if not ok2:
            return
        comment = comment.strip()

        idx = next((i for i, s in enumerate(self._saved) if s.name == name), None)
        if idx is not None:
            if QMessageBox.question(self, "Overwrite?", f"'{name}' exists. Overwrite?") != QMessageBox.Yes:
                return
            self._saved[idx] = SavedPosition(name, v, comment)
        else:
            self._saved.append(SavedPosition(name, v, comment))

        self._saved.sort(key=lambda x: x.name.lower())
        self._save_saved()
        self._update_table()

    def _edit_comment(self):
        rows = self._selected_row_indices()
        if len(rows) != 1:
            QMessageBox.information(self, "Select one", "Select exactly one entry to edit its comment.")
            return
        r = rows[0]
        item = self._saved[r]
        new_comment, ok = QInputDialog.getText(
            self, "Edit comment", f"Comment for '{item.name}':", text=item.comment
        )
        if not ok:
            return
        self._saved[r].comment = new_comment.strip()
        self._save_saved()
        self._update_table()

    def _delete_selected(self):
        rows = self._selected_row_indices()
        if not rows:
            return
        if QMessageBox.question(self, "Delete", "Delete selected entries?") != QMessageBox.Yes:
            return
        for r in reversed(rows):
            if 0 <= r < len(self._saved):
                self._saved.pop(r)
        self._save_saved()
        self._update_table()

    # ----- Incoming lines -----
    @pyqtSlot(str)
    def _on_line(self, line: str):
        self._log(line)

        if line == OK_LINE:
            if self._pending_status:
                self._pending_status = False
            elif self._awaiting_terminal:
                self._awaiting_terminal = False
            return

        if line.startswith(ERR_PREFIX):
            if self._pending_status:
                self._pending_status = False
            elif self._awaiting_terminal:
                self._awaiting_terminal = False
            return

        m = STATUS_RE.search(line)
        if m:
            try:
                meas = float(m.group("meas"))
            except Exception:
                return
            mode = m.group("mode")
            self._last_meas_mm = meas
            self._last_mode = mode

            self.current_label.setText(f"Current: {meas:.3f} mm")
            self.mode_label.setText(f"Mode: {mode}")
            if mode == "GO":
                self.motion_label.setText("Motion: moving (GO)")
            elif mode == "SET":
                self.motion_label.setText("Motion: holding (SET)")
            else:
                self.motion_label.setText("Motion: idle")
            return

    def closeEvent(self, event):
        self._save_ui_state()
        try:
            self.worker.close()
        except Exception:
            pass
        try:
            self.thread.quit()
            self.thread.wait(500)
        except Exception:
            pass
        super().closeEvent(event)


def main():
    QSettings.setDefaultFormat(QSettings.IniFormat)
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()