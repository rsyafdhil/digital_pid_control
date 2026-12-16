# PID Motor DC dengan Arduino Due + Dashboard Real-Time

Kontrol kecepatan (RPM) motor DC memakai PID di Arduino Due, dengan dashboard
Python di laptop untuk tuning Kp/Ki/Kd, mengatur setpoint, dan memantau grafik
RPM secara real-time lewat USB.

## Fitur

- Kontrol PID kecepatan motor, loop tetap 50 Hz (timer interrupt)
- Live tuning: ubah Kp, Ki, Kd, dan setpoint dari dashboard tanpa upload ulang
- Grafik RPM vs setpoint real-time (telemetri 50 Hz)
- Auto-Tuning Ziegler–Nichols berbasis relay feedback dan RPM aktual encoder
- Preview hasil tuning dan penerapan gain hanya setelah persetujuan pengguna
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
firmware/pidcontrol/pidcontrol.ino # sketch Arduino Due
dashboard/dashboard_auto.py        # dashboard utama
dashboard/test.py, diag.py         # skrip tes serial
requirements.txt                   # dependencies Python
```

## Cara menjalankan

### 1. Firmware

1. Buka `firmware/pidcontrol/pidcontrol.ino` di Arduino IDE.
2. Pasang library: `LiquidCrystal`, `Encoder` (Paul Stoffregen).
3. Pastikan `#define SERIAL_MODE 2` di bagian atas sketch (mode dashboard).
4. Pilih board Arduino Due (Programming Port), upload.

### 2. Dashboard

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\Activate.ps1
pip install -r requirements.txt
python dashboard/dashboard_auto.py
```

### Auto-Tuning

#### Simulasi tanpa motor atau firmware

```bash
python dashboard/dashboard_auto.py --sim
```

Pilih port **SIMULATOR**, tekan **Connect**, atur setpoint 30–200 RPM, lalu
mulai **AUTO TUNING**. Simulator memakai model motor DC orde pertama dan encoder
virtual, sehingga telemetri, relay, grafik, status, dan tombol Apply/Discard
dapat diuji tanpa perangkat keras. Mode ini tidak mengubah alur normal dashboard
atau mengirim perintah ke firmware.

1. Hubungkan dashboard setelah firmware `SERIAL_MODE 2` berjalan dan tunggu
   telemetri masuk.
2. Atur setpoint positif antara **30–200 RPM**. Relay PWM dapat dipilih antara
   **10–120**; mulai dengan nilai rendah dan pastikan motor/driver aman.
3. Tekan **AUTO TUNING**. Dashboard menampilkan RPM aktual dan status osilasi.
   Proses dapat dibatalkan kapan saja dengan **Cancel Tuning** atau **STOP**.
4. Hasil `Ku`, `Pu`, `Kp`, `Ki`, `Kd`, serta durasi akan ditampilkan jika
   osilasi valid. Pilih **Apply Parameters** untuk mengirim gain ke board;
   **Discard** membuang hasil tanpa mengubah gain aktif.

Firmware membatasi pengujian hingga 90 detik, PWM relay 0–120, dan 200 RPM
(batas nominal sesuai model motor yang dicantumkan proyek);
pengujian berhenti bila pulsa encoder tidak terdeteksi saat relay aktif. Nilai
batas RPM ini perlu dikonfirmasi terhadap datasheet motor/hardware dan
diturunkan bila spesifikasinya memerlukan batas yang lebih rendah.