"""Single serial transport and telemetry parser for hardware or simulator."""

from dataclasses import dataclass
import queue
import threading
import serial
import serial.tools.list_ports

if __package__:
    from .config import BAUD, PWM_MAX
    from .motor_simulator import MotorSimulatorSerial
else:
    from config import BAUD, PWM_MAX
    from motor_simulator import MotorSimulatorSerial


@dataclass
class TelemetrySample:
    """Single parsed telemetry packet from firmware or simulator."""
    time_s: float
    setpoint: float
    rpm: float
    pwm: int
    saturated: bool
    seq: int | None = None


class SerialClient:
    """Manages one serial connection with non-blocking TX queue for hardware."""

    def __init__(self):
        self._ser = None
        self._buf = b""
        self._is_simulator = False
        self._tx_queue = None
        self._tx_stop = None
        self._tx_thread = None
        self._tx_error = None
        self._error_lock = threading.Lock()
        self.dropped_packets = 0
        self.corrupt_lines = 0
        self._last_seq = None

    @property
    def is_connected(self):
        return self._ser is not None

    @property
    def is_simulator(self):
        return self._is_simulator

    @staticmethod
    def list_ports(simulator_mode=False):
        ports = []
        if simulator_mode:
            ports.append("SIMULATOR")
        for port in serial.tools.list_ports.comports():
            ports.append(port.device)
        return ports

    def connect(self, port_name):
        if self._ser is not None:
            self.disconnect()

        with self._error_lock:
            self._tx_error = None
        self.dropped_packets = 0
        self.corrupt_lines = 0
        self._last_seq = None

        if port_name == "SIMULATOR":
            self._ser = MotorSimulatorSerial(timeout=0)
            self._is_simulator = True
            self._buf = b""
            return "simulator"

        self._ser = serial.Serial(
            port_name,
            BAUD,
            timeout=0,
            write_timeout=0.5,
            rtscts=False,
            dsrdtr=False,
            xonxoff=False,
        )
        try:
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
        except Exception:
            pass

        self._is_simulator = False
        self._buf = b""
        self._tx_queue = queue.Queue()
        self._tx_stop = threading.Event()
        self._tx_thread = threading.Thread(target=self._tx_worker, daemon=True)
        self._tx_thread.start()
        return "hardware"

    def disconnect(self):
        if self._tx_stop is not None:
            self._tx_stop.set()
        if self._tx_queue is not None:
            self._tx_queue.put(None)
        if self._tx_thread is not None and self._tx_thread.is_alive():
            self._tx_thread.join(timeout=0.6)
        self._tx_thread = None
        self._tx_queue = None
        self._tx_stop = None

        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            finally:
                self._ser = None
                self._buf = b""
                self._is_simulator = False
                self._last_seq = None

    def pop_error(self):
        with self._error_lock:
            err = self._tx_error
            self._tx_error = None
            return err

    def send(self, cmd):
        self.send_batch([cmd])

    def send_batch(self, cmds):
        """Queue or write one or more newline-delimited commands without blocking GUI."""
        if self._ser is None or not cmds:
            return
        payload = ("\n".join(cmds) + "\n").encode()
        if self._is_simulator:
            self._ser.write(payload)
            return
        if self._tx_queue is not None:
            is_sp_only = len(cmds) == 1 and cmds[0].startswith("SP ")
            self._tx_queue.put((is_sp_only, payload))

    def _tx_worker(self):
        q = self._tx_queue
        stop = self._tx_stop
        while not stop.is_set():
            try:
                item = q.get(timeout=0.1)
            except queue.Empty:
                continue
            if item is None or stop.is_set():
                break

            is_sp_only, payload = item
            # Coalesce queued SP-only updates so the controller receives the latest slider value
            if is_sp_only:
                while True:
                    try:
                        nxt = q.get_nowait()
                    except queue.Empty:
                        break
                    if nxt is None:
                        return
                    nxt_sp, nxt_payload = nxt
                    if nxt_sp:
                        payload = nxt_payload
                    else:
                        if not self._write_raw(payload):
                            return
                        payload = nxt_payload
                        is_sp_only = False
                        break

            if not self._write_raw(payload):
                return

    def _write_raw(self, payload):
        ser = self._ser
        if ser is None:
            return False
        try:
            ser.write(payload)
            return True
        except Exception as exc:
            with self._error_lock:
                self._tx_error = str(exc)
            return False

    def poll(self):
        """Read pending serial bytes and return (telemetry_samples, status_lines)."""
        if self._ser is None:
            return [], []

        n = self._ser.in_waiting
        if n:
            self._buf += self._ser.read(n)

        samples = []
        statuses = []
        while b"\n" in self._buf:
            line, self._buf = self._buf.split(b"\n", 1)
            text = line.decode(errors="ignore").strip()
            if not text:
                continue
            parts = text.split(",")
            if parts[0] in ("A", "F", "C"):
                statuses.append(text)
                continue
            if parts[0] == "T":
                if len(parts) < 5:
                    self.corrupt_lines += 1
                    continue
                try:
                    time_s = float(parts[1]) / 1000.0
                    setpoint = float(parts[2])
                    rpm = float(parts[3])
                    pwm = int(float(parts[4]))
                    if len(parts) >= 6:
                        saturated = int(parts[5]) != 0
                    else:
                        saturated = abs(pwm) >= PWM_MAX
                    seq = int(parts[6]) if len(parts) >= 7 else None
                except ValueError:
                    self.corrupt_lines += 1
                    continue
                if seq is not None:
                    if self._last_seq is not None and seq > self._last_seq + 1:
                        self.dropped_packets += (seq - self._last_seq - 1)
                    self._last_seq = seq
                samples.append(TelemetrySample(time_s, setpoint, rpm, pwm, saturated, seq))
            else:
                self.corrupt_lines += 1

        return samples, statuses
