import sys
from collections import deque

import serial
import serial.tools.list_ports
import pyqtgraph as pg
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QComboBox, QPushButton, QLabel, QDoubleSpinBox, QSpinBox
)

BAUD = 115200
WINDOW = 500            # 500 sampel x 20 ms = 10 detik terakhir


class Dashboard(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PID Motor DC - Dashboard")
        self.ser = None
        self.buf = b""
        self.t = deque(maxlen=WINDOW)
        self.sp = deque(maxlen=WINDOW)
        self.rpm = deque(maxlen=WINDOW)
        self.t0 = None

        root = QVBoxLayout(self)

        # --- baris koneksi ---
        row = QHBoxLayout()
        self.cbPort = QComboBox()
        btnRefresh = QPushButton("Refresh")
        self.btnConn = QPushButton("Connect")
        self.lblStatus = QLabel("Belum terhubung")
        row.addWidget(QLabel("Port:"))
        row.addWidget(self.cbPort)
        row.addWidget(btnRefresh)
        row.addWidget(self.btnConn)
        row.addWidget(self.lblStatus, 1)
        root.addLayout(row)

        # --- parameter PID ---
        grid = QGridLayout()
        self.kp = QDoubleSpinBox(); self.kp.setDecimals(3); self.kp.setRange(0, 100); self.kp.setSingleStep(0.1); self.kp.setValue(0.5)
        self.ki = QDoubleSpinBox(); self.ki.setDecimals(3); self.ki.setRange(0, 100); self.ki.setSingleStep(0.1); self.ki.setValue(1.0)
        self.kd = QDoubleSpinBox(); self.kd.setDecimals(3); self.kd.setRange(0, 100); self.kd.setSingleStep(0.01); self.kd.setValue(0.0)
        self.spBox = QSpinBox(); self.spBox.setRange(-3000, 3000); self.spBox.setSingleStep(10); self.spBox.setValue(0)
        for i, (name, w) in enumerate([("Kp", self.kp), ("Ki", self.ki), ("Kd", self.kd), ("Setpoint (RPM)", self.spBox)]):
            grid.addWidget(QLabel(name), 0, i)
            grid.addWidget(w, 1, i)
        root.addLayout(grid)

        # --- tombol aksi ---
        row2 = QHBoxLayout()
        btnApply = QPushButton("Apply PID + SP")
        # btnStart = QPushButton("START (mode PID)")
        btnStop = QPushButton("STOP")
        btnStop.setStyleSheet("background:#c0392b;color:white;font-weight:bold;")
        row2.addWidget(btnApply)
        # row2.addWidget(btnStart)
        row2.addWidget(btnStop)
        root.addLayout(row2)

        # --- tampilan RPM ---
        self.lblRpm = QLabel("RPM: -")
        self.lblRpm.setStyleSheet("font-size:28px;font-weight:bold;")
        root.addWidget(self.lblRpm)

        # --- grafik ---
        self.plot = pg.PlotWidget()
        self.plot.setLabel("left", "RPM")
        self.plot.setLabel("bottom", "Waktu (s)")
        self.plot.showGrid(x=True, y=True)
        self.plot.addLegend()
        self.cSp = self.plot.plot(pen=pg.mkPen("y", width=2, style=pg.QtCore.Qt.DashLine), name="Setpoint")
        self.cRpm = self.plot.plot(pen=pg.mkPen("c", width=2), name="RPM")
        root.addWidget(self.plot, 1)

        # --- sinyal ---
        btnRefresh.clicked.connect(self.refreshPorts)
        self.btnConn.clicked.connect(self.toggleConnect)
        btnApply.clicked.connect(self.applyAll)
        # btnStart.clicked.connect(self.start)
        btnStop.clicked.connect(self.stop)
         # live tuning: setiap perubahan nilai langsung dikirim ke board
        for w in (self.kp, self.ki, self.kd, self.spBox):
            w.setKeyboardTracking(False)   # kirim saat Enter / panah / klik di luar
            w.valueChanged.connect(self.applyAll)

        # polling serial tiap 20 ms (cukup untuk telemetri 50 Hz)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(20)

        self.refreshPorts()

    # ---------- koneksi ----------
    def refreshPorts(self):
        self.cbPort.clear()
        for p in serial.tools.list_ports.comports():
            self.cbPort.addItem(p.device)

    def toggleConnect(self):
        if self.ser:
            self.ser.close()
            self.ser = None
            self.btnConn.setText("Connect")
            self.lblStatus.setText("Terputus")
            return
        try:
            self.ser = serial.Serial(self.cbPort.currentText(), BAUD, timeout=0)
            self.btnConn.setText("Disconnect")
            self.lblStatus.setText("Terhubung (tunggu ~2 s, board reset)")
            self.t.clear(); self.sp.clear(); self.rpm.clear()
            self.t0 = None
            self.buf = b""
        except Exception as e:
            self.lblStatus.setText(f"Gagal: {e}")

    def send(self, cmd):
        if self.ser:
            self.ser.write((cmd + "\n").encode())

    # ---------- aksi ----------
    # def applyAll(self):
    #     self.send(f"KP {self.kp.value():.4f}")
    #     self.send(f"KI {self.ki.value():.4f}")
    #     self.send(f"KD {self.kd.value():.4f}")
    #     self.send(f"SP {self.spBox.value()}")

    def applyAll(self, *_):
        self.send(f"KP {self.kp.value():.4f}")
        self.send(f"KI {self.ki.value():.4f}")
        self.send(f"KD {self.kd.value():.4f}")
        self.send(f"SP {self.spBox.value()}")   # SP otomatis mengaktifkan PID
        
    def start(self):
        self.applyAll()
        self.send("MODE 1")

    def stop(self):
        self.send("STOP")
        self.spBox.blockSignals(True)           # jangan memicu applyAll lagi
        self.spBox.setValue(0)
        self.spBox.blockSignals(False)


    # def stop(self):
    #     self.send("STOP")

    # ---------- baca telemetri ----------
    def poll(self):
        if not self.ser:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except Exception as e:
            self.lblStatus.setText(f"Error serial: {e}")
            return

        updated = False
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            parts = line.decode(errors="ignore").strip().split(",")
            if len(parts) == 5 and parts[0] == "T":
                try:
                    ms = float(parts[1]) / 1000.0
                    sp = float(parts[2])
                    rpm = float(parts[3])
                except ValueError:
                    continue
                if self.t0 is None:
                    self.t0 = ms
                self.t.append(ms - self.t0)
                self.sp.append(sp)
                self.rpm.append(rpm)
                updated = True

        if updated:
            self.cSp.setData(list(self.t), list(self.sp))
            self.cRpm.setData(list(self.t), list(self.rpm))
            self.lblRpm.setText(f"RPM: {self.rpm[-1]:.0f}")
            self.lblStatus.setText("Terhubung")


if __name__ == "__main__":
    app = QApplication(sys.argv)
    w = Dashboard()
    w.resize(900, 600)
    w.show()
    sys.exit(app.exec())