"""Connection to the robot.

RobotLink  -> the real ESP32 over the Bluetooth COM port (pyserial)
SimRobot   -> a fake robot on screen with the SAME behaviour, so you can test
              everything without the car (python main.py --sim)

Steps are tuples:  ('A', deg)  turn to absolute heading (+ = left)
                   ('T', deg)  turn relative
                   ('D', cm)   drive straight (negative = backwards)
                   ('W', ms)   wait
"""
import math
import queue
import threading
import time


def wrap180(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


class _Base:
    def __init__(self):
        self.status = "not connected"
        self.connected = False
        self.running = False
        self.homing = False
        self.step = 0
        self.total = 0
        self.gyro = None
        self._last_manual = None
        self._last_manual_t = 0.0

    def manual(self, letter):
        """Manual driving letter: F B L R S. Re-sent every 100 ms (robot watchdog)."""
        now = time.time()
        if letter != self._last_manual or now - self._last_manual_t > 0.1:
            self._send_manual(letter)
            self._last_manual = letter
            self._last_manual_t = now

    def describe(self):
        if not self.connected:
            return self.status
        if self.homing:
            return f"returning home ({self.step}/{self.total})"
        if self.running:
            return f"running step {self.step + 1}/{self.total}"
        if self.status == "connected" and self.gyro is not None:
            return "connected, " + ("gyro ON" if self.gyro else "no gyro (timing mode)")
        return self.status


class RobotLink(_Base):
    def __init__(self, port, cfg):
        super().__init__()
        import serial  # pyserial
        self.cfg = cfg
        self.port = port
        self.ser = None
        self.lines = queue.Queue()
        self.lock = threading.Lock()
        self.status = f"connecting to {port}..."
        threading.Thread(target=self._connect, args=(serial,), daemon=True).start()

    # ---------------------------------------------------------------- io
    def _connect(self, serial):
        try:
            self.ser = serial.Serial(self.port, 115200, timeout=0.1, write_timeout=2)
        except Exception as e:  # noqa: BLE001
            self.status = f"cannot open {self.port}: {e}"
            return
        self.connected = True
        threading.Thread(target=self._reader, daemon=True).start()
        time.sleep(0.5)
        c = self.cfg
        self._cmd("PING")
        self._cmd(f"CAL {c['cm_per_sec']} {c['deg_per_sec']} {c['trim_left']} {c['trim_right']}")
        self._cmd(f"SPD {c['route_speed_pwm']}")
        self._cmd("WD 700")
        self._write(str(c["manual_speed_digit"]))
        self.status = "connected"

    def _reader(self):
        buf = b""
        while True:
            try:
                data = self.ser.read(64)
            except Exception:  # noqa: BLE001
                self.connected = False
                self.status = "connection lost"
                return
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="ignore").strip()
                if line:
                    self._on_line(line)

    def _on_line(self, line):
        if line.startswith("PONG"):
            self.gyro = "gyro=1" in line
        elif line.startswith("STEP"):
            try:
                self.step = int(line.split()[1])
            except (IndexError, ValueError):
                pass
            self.running = True          # only the ROBOT says when it is busy
        elif line == "DONE":
            self.running = False
            self.status = "route finished"
        elif line == "HOME_START":
            self.running, self.homing = True, True
            self.status = "returning home"
        elif line == "HOME_DONE":
            self.running, self.homing = False, False
            self.status = "back home"
        elif line == "ABORTED":
            self.running = False
            self.status = "stopped"
        self.lines.put(line)

    def _write(self, text):
        if not self.ser:
            return
        with self.lock:
            try:
                self.ser.write(text.encode())
            except Exception:  # noqa: BLE001
                self.status = "write failed"

    def _cmd(self, text, wait_ok=False, timeout=1.5):
        if wait_ok:
            while not self.lines.empty():
                self.lines.get_nowait()
        self._write("#" + text + "\n")
        if not wait_ok:
            return True
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = self.lines.get(timeout=0.1)
            except queue.Empty:
                continue
            if line == "OK":
                return True
            if line.startswith("ERR"):
                return False
        return False

    # ---------------------------------------------------------------- api
    def _send_manual(self, letter):
        if not self.running:
            self._write(letter)

    def set_speed_digit(self, d):
        self._write(str(max(0, min(9, d))))

    def send_plan(self, steps):
        def work():
            self.status = "uploading route..."
            self._cmd("STOP")
            time.sleep(0.1)
            if not self._cmd("CLR", wait_ok=True):
                self.status = "robot did not answer (CLR)"
                return
            for t, v in steps:
                if not self._cmd(f"ADD {t} {v:.1f}", wait_ok=True):
                    self.status = "upload failed"
                    return
            self.total, self.step = len(steps), 0
            self.homing = False
            self._cmd("RUN")             # robot answers "STEP 0" -> running = True
            self.status = "running"
        threading.Thread(target=work, daemon=True).start()

    def stop(self):
        self._cmd("STOP")
        self.running = False

    def home(self):
        # robot answers HOME_START -> running/homing = True. We don't set it here:
        # if the robot never answers (not connected), the app must not stay "busy" forever.
        self._cmd("HOME")

    def pose(self):
        return None

    def close(self):
        try:
            self._write("S")
            self._cmd("STOP")
            if self.ser:
                self.ser.close()
        except Exception:  # noqa: BLE001
            pass


class SimRobot(_Base):
    """Software copy of the firmware logic, drawn as a top-down mini map."""

    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        self.connected = True
        self.gyro = True
        self.status = "SIMULATOR"
        self.x = self.y = 0.0          # cm
        self.h = 90.0                  # screen heading, 90 = up
        self.ref = 90.0                # heading that counts as 0 for the route
        self.trail = [(0.0, 0.0)]
        self.queue = []
        self.legs = []
        self.manual_cmd = "S"
        self.manual_t = 0
        self.cur = None
        self.cur_t0 = 0
        self.cur_done = 0.0
        self.wait_until = 0
        self.target = 0.0
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def _send_manual(self, letter):
        if not self.running:
            self.manual_cmd = letter
            self.manual_t = time.time()

    def set_speed_digit(self, d):
        pass

    def send_plan(self, steps):
        with self.lock:
            self.queue = list(steps)
            self.total, self.step = len(steps), 0
            self.legs = []
            self.ref = self.h
            self.target = 0.0
            self.cur = None
            self.running, self.homing = True, False
            self.status = "running"

    def stop(self):
        with self.lock:
            self._log_partial()
            self.queue, self.cur = [], None
            self.running = self.homing = False
            self.status = "stopped"

    def home(self):
        with self.lock:
            self._log_partial()
            q = []
            for hdg, cm in reversed(self.legs):
                q.append(("A", wrap180(hdg + 180 if cm > 0 else hdg)))
                q.append(("D", abs(cm)))
            q.append(("A", 0))
            self.legs = []
            self.queue, self.cur = q, None
            self.total, self.step = len(q), 0
            self.running, self.homing = True, True
            self.status = "returning home"

    def _log_partial(self):
        if self.cur and self.cur[0] == "D" and not self.homing and abs(self.cur_done) > 0.5:
            self.legs.append((self.target, self.cur_done))

    def pose(self):
        return self.x, self.y, self.h, list(self.trail)

    def _move(self, cm):
        r = math.radians(self.h)
        self.x += math.cos(r) * cm
        self.y += math.sin(r) * cm
        if math.dist(self.trail[-1], (self.x, self.y)) > 1:
            self.trail.append((self.x, self.y))
            if len(self.trail) > 3000:
                self.trail.pop(0)

    def _loop(self):
        dt = 0.02
        while True:
            time.sleep(dt)
            cms, dps = self.cfg["cm_per_sec"], 120.0
            with self.lock:
                if not self.running:
                    if time.time() - self.manual_t > 0.7:
                        self.manual_cmd = "S"
                    c = self.manual_cmd
                    if c == "F":
                        self._move(cms * dt)
                    elif c == "B":
                        self._move(-cms * dt)
                    elif c == "L":
                        self.h += dps * dt
                    elif c == "R":
                        self.h -= dps * dt
                    continue
                if self.cur is None:
                    if not self.queue:
                        self.running = False
                        self.status = "back home" if self.homing else "route finished"
                        self.homing = False
                        continue
                    self.cur = self.queue.pop(0)
                    self.cur_t0 = time.time()
                    self.cur_done = 0.0
                    t, v = self.cur
                    if t == "A":
                        self.target = v
                    elif t == "T":
                        self.target = wrap180(self.target + v)
                target = self.target
                t, v = self.cur
                rel = wrap180(self.h - self.ref)
                if t in ("A", "T"):
                    err = wrap180(target - rel)
                    if abs(err) < 1:
                        self.cur = None
                        self.step += 1
                    else:
                        self.h += max(-dps * dt, min(dps * dt, err))
                elif t == "D":
                    move = math.copysign(min(cms * dt, abs(v) - abs(self.cur_done)), v)
                    self._move(move)
                    self.cur_done += move
                    if abs(self.cur_done) >= abs(v) - 1e-6:
                        if not self.homing:
                            self.legs.append((target, v))
                        self.cur = None
                        self.step += 1
                elif t == "W":
                    if time.time() - self.cur_t0 >= v / 1000.0:
                        self.cur = None
                        self.step += 1

    def close(self):
        pass
