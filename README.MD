# PID Motor DC dengan Arduino Due + Dashboard Real-Time

Kontrol kecepatan (RPM) motor DC memakai PID di Arduino Due, dengan dashboard
Python di laptop untuk tuning Kp/Ki/Kd, mengatur setpoint, dan memantau grafik
RPM secara real-time lewat USB.

## Fitur

- Kontrol PID kecepatan motor, loop tetap 50 Hz (timer interrupt)
- Live tuning: ubah Kp, Ki, Kd, dan setpoint dari dashboard tanpa upload ulang
- Grafik RPM vs setpoint real-time (telemetri 50 Hz)
- Anti-windup dan derivative-on-measurement
- Mode open loop: knob encoder di board mengatur PWM langsung
- Pengukuran RPM dua metode (frekuensi dan periode) ditampilkan di LCD
- Pembacaan tegangan suplai

## Mindmap

![Arsitektur Sistem PID Motor DC](images/mindmap.png)

- Arduino Due: baca encoder, hitung RPM, jalankan PID, kirim telemetri.
- Dashboard: kirim perintah, tampilkan grafik.

- Arduino Due: baca encoder, hitung RPM, jalankan PID, kirim telemetri.
- Dashboard: kirim perintah, tampilkan grafik.

## Hardware

| Komponen | Pin |
|---|---|
| Motor DIR / PWM | 2 / 3 |
| Encoder motor A / B | 50 / 52 |
| Knob encoder | 24 / 25 |
| Tombol stop | 26 |
| LCD 16x2 | 8, 9, 4, 5, 6, 7 (backlight 10) |
| Sensor tegangan | A11 |

Encoder motor: 700 pulsa per putaran (kanal A, rising edge).

## Struktur folder

```
firmware/pid_motor/pid_motor.ino   # sketch Arduino Due
dashboard/dashboard_manual.py      # dashboard utama
dashboard/test.py, diag.py         # skrip tes serial
dashboard/requirements.txt         # requirements
```

## Cara menjalankan

### 1. Firmware

1. Buka `firmware/pid_motor/pid_motor.ino` di Arduino IDE.
2. Pasang library: `LiquidCrystal`, `Encoder` (Paul Stoffregen).
3. Pastikan `#define SERIAL_MODE 2` di bagian atas sketch.
4. Pilih board Arduino Due (Programming Port), upload.

### 2. Dashboard

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\Activate.ps1
pip install -r dashboard/requirements.txt
python3 dashboard/dashboard.py
```