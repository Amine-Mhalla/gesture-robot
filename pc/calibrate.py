"""Calibrate the robot so 1 m on the drawing = 1 m on the floor.

    python calibrate.py            (uses serial_port from config.json)
    python calibrate.py COM7

Put the robot on the floor with ~3 m free space in front, have a tape measure ready.
The results are saved into config.json and sent to the robot every time main.py connects.
"""
import json
import os
import sys
import time

import serial

HERE = os.path.dirname(os.path.abspath(__file__))
CFG_PATH = os.path.join(HERE, "config.json")


def main():
    with open(CFG_PATH, encoding="utf-8") as f:
        cfg = json.load(f)
    port = sys.argv[1] if len(sys.argv) > 1 else cfg["serial_port"]
    print(f"Connecting to {port} ...")
    ser = serial.Serial(port, 115200, timeout=0.2)
    time.sleep(1)

    def cmd(text):
        ser.write(("#" + text + "\n").encode())
        time.sleep(0.15)

    def wait_done(timeout=30):
        end, buf = time.time() + timeout, b""
        while time.time() < end:
            buf += ser.read(64)
            if b"DONE" in buf:
                return True
        return False

    def send_cal():
        cmd(f"CAL {cfg['cm_per_sec']} {cfg['deg_per_sec']} {cfg['trim_left']} {cfg['trim_right']}")
        cmd(f"SPD {cfg['route_speed_pwm']}")

    ser.reset_input_buffer()
    ser.write(b"#PING\n")
    time.sleep(0.5)
    reply = ser.read(200).decode(errors="ignore")
    gyro = "gyro=1" in reply
    print("Robot says:", reply.strip() or "(nothing - check the port!)")

    def ask_float(q, default=None):
        while True:
            a = input(q).strip().replace(",", ".")
            if not a and default is not None:
                return default
            try:
                return float(a)
            except ValueError:
                print("  type a number")

    # ---- 1. distance
    input("\n[1/3] DISTANCE: mark the robot's position, then press Enter (robot drives '100 cm')...")
    send_cal()
    cmd("CLR"); cmd("ADD D 100"); cmd("RUN")
    wait_done()
    real = ask_float("How many cm did it REALLY drive? ")
    if real > 5:
        cfg["cm_per_sec"] = round(cfg["cm_per_sec"] * real / 100.0, 2)
    print("  cm_per_sec =", cfg["cm_per_sec"])

    # ---- 2. turning
    if gyro:
        print("\n[2/3] TURNING: gyro found -> turns are measured, nothing to calibrate.")
    else:
        input("\n[2/3] TURNING: press Enter, the robot tries to turn 90 deg left...")
        send_cal()
        cmd("CLR"); cmd("ADD T 90"); cmd("RUN")
        wait_done()
        real = ask_float("How many degrees did it REALLY turn? (90 = perfect) ")
        if real > 5:
            cfg["deg_per_sec"] = round(cfg["deg_per_sec"] * real / 90.0, 1)
        print("  deg_per_sec =", cfg["deg_per_sec"])

    # ---- 3. straightness
    if gyro:
        print("\n[3/3] STRAIGHT LINE: gyro found -> heading is held automatically.")
    else:
        while True:
            input("\n[3/3] STRAIGHT LINE: press Enter, the robot drives 200 cm...")
            send_cal()
            cmd("CLR"); cmd("ADD D 200"); cmd("RUN")
            wait_done()
            d = ask_float("Side drift in cm (+ = ended RIGHT of the line, - = LEFT, 0 = perfect): ", 0)
            if abs(d) < 3:
                break
            k = min(0.15, abs(d) / 200.0 * 0.6)
            if d > 0:     # drifted right -> left side too strong
                cfg["trim_left"] = round(cfg["trim_left"] * (1 - k), 3)
            else:
                cfg["trim_right"] = round(cfg["trim_right"] * (1 - k), 3)
            print(f"  trim_left={cfg['trim_left']}  trim_right={cfg['trim_right']}  (try again)")

    with open(CFG_PATH, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)
    send_cal()
    print("\nSaved to config.json. Done!")
    ser.close()


if __name__ == "__main__":
    main()
