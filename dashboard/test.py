import serial, threading, time

ser = serial.Serial("/dev/ttyACM0", 115200, timeout=0.1)   # sesuaikan port

def reader():
    while True:
        line = ser.readline().decode(errors="ignore").strip()
        if line.startswith("T,"):
            _, ms, sp, rpm, u = line.split(",")
            print(f"{ms} sp={sp} rpm={rpm} u={u}")

threading.Thread(target=reader, daemon=True).start()

for cmd in ["KP 0.8", "KI 2.0", "KD 0", "SP 500", "MODE 1"]:
    ser.write((cmd + "\n").encode())
    time.sleep(0.05)

time.sleep(10)
ser.write(b"STOP\n")