import serial, time

ser = serial.Serial("/dev/ttyACM0", 115200, timeout=0.2)
time.sleep(2.5)                    # tunggu board reset
ser.reset_input_buffer()

t0 = time.time()
n = 0
while time.time() - t0 < 5:
    raw = ser.readline()
    if raw:
        n += 1
        print(repr(raw))           # tampilkan apa adanya

print(f"\nTotal baris diterima: {n}")
ser.close()