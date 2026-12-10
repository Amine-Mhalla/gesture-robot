"""ENISO gesture robot - main program.

    python main.py              -> uses the Bluetooth COM port from config.json
    python main.py --port COM7  -> another port
    python main.py --sim        -> no robot needed, a simulated robot is drawn on screen

Choose a mode by HOLDING up fingers for 1.5 s (keyboard 1/2/3 also works):
  1 finger  -> MODE 1  free driving (robot moves instantly)
  2 fingers -> MODE 2  gesture route: show the moves, OK sign = go
  3 fingers -> MODE 3  drawing board (mouse / air draw / upload scheme)
FIST in mode 2/3 while the robot drives = force stop + go back the way it came.
"""
import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np

import gestures
import path_planner as pp
from robot_link import RobotLink, SimRobot

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTES = os.path.join(HERE, "routes")
LAST_ROUTE = os.path.join(ROUTES, "last_gesture_route.json")

MODE_NAMES = {0: "MENU", 1: "MODE 1 - FREE DRIVE", 2: "MODE 2 - GESTURE ROUTE", 3: "MODE 3 - DRAW ROUTE"}
HELP = {
    0: ["Hold 1 / 2 / 3 fingers for 1.5 s to choose a mode",
        "keys: 1 2 3 mode | 0 menu | SPACE stop | H home | Q quit"],
    1: ["PALM = forward   POINT left/right = turn",
        "THUMB DOWN = backward   FIST / no hand = stop",
        "+/- keys = speed"],
    2: ["PALM held = forward (seconds count!)  POINT L/R = turn 90",
        "THUMB DOWN held = backward   OK 1 s = GO",
        "FIST 3 s = clear   THUMB UP 1 s = GO new route / replay last",
        "while driving: FIST = stop + return home   (U = undo key)"],
    3: ["Hold 3 fingers = open the drawing board again",
        "while driving: FIST = stop + return home",
        "X marks on the drawing = 30 s pause"],
}


def load_cfg():
    with open(os.path.join(HERE, "config.json"), encoding="utf-8") as f:
        return json.load(f)


def put(img, text, org, scale=0.6, color=(255, 255, 255), thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def draw_minimap(img, pose):
    """Top-down view of the simulated robot (bottom-left corner)."""
    if pose is None:
        return
    x, y, h, trail = pose
    S, scale = 220, 0.5                       # 220 px box, 0.5 px per cm (4.4 m wide)
    H = img.shape[0]
    box = img[H - S - 10:H - 10, 10:10 + S]
    box[:] = (box * 0.25).astype(np.uint8) + 30
    cx, cy = S // 2, S // 2

    def to_px(px, py):
        return int(cx + (px - x) * scale), int(cy - (py - y) * scale)
    if len(trail) > 1:
        cv2.polylines(box, [np.array([to_px(*p) for p in trail], np.int32)], False, (0, 200, 255), 2)
    hx, hy = to_px(0, 0)
    cv2.drawMarker(box, (hx, hy), (0, 255, 0), cv2.MARKER_CROSS, 12, 2)
    r = math.radians(h)
    tip = (int(cx + math.cos(r) * 14), int(cy - math.sin(r) * 14))
    cv2.circle(box, (cx, cy), 8, (255, 255, 255), -1)
    cv2.arrowedLine(box, (cx, cy), tip, (0, 0, 255), 3, tipLength=0.5)
    put(box, "SIM (green + = home)", (5, 15), 0.45)


class App:
    def __init__(self, args):
        self.cfg = load_cfg()
        self.robot = SimRobot(self.cfg) if args.sim else RobotLink(args.port or self.cfg["serial_port"], self.cfg)
        cam = self.cfg["camera_index"] if args.camera is None else args.camera
        self.cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW) if sys.platform == "win32" else cv2.VideoCapture(cam)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 960)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 540)
        if not self.cap.isOpened():
            sys.exit(f"Cannot open camera {cam}. Try: python main.py --camera 1")

        import mediapipe as mp
        self.mp_hands = mp.solutions.hands
        self.mp_draw = mp.solutions.drawing_utils
        self.hands = self.mp_hands.Hands(max_num_hands=1, model_complexity=0,
                                         min_detection_confidence=0.7, min_tracking_confidence=0.6)
        self.stab = gestures.Stabilizer(0.2)
        self.mode = 0
        self.speed = self.cfg["manual_speed_digit"]
        self.route = []                 # mode 2 recording
        self.route_sent = False         # True after OK: route stays visible, next move starts a new one
        self.msg, self.msg_t = "", 0.0
        self.was_running = False

    # ------------------------------------------------------------ helpers
    def say(self, text):
        print(text)
        self.msg, self.msg_t = text, time.time()

    def set_mode(self, m):
        self.robot.manual("S")
        if m != self.mode:
            self.say(f"-> {MODE_NAMES[m]}")
        self.mode = m
        if m == 3:
            self.open_drawing()

    def open_drawing(self):
        import draw_app
        self.robot.manual("S")
        steps = draw_app.open_draw_window(self.cfg, self.cap, self.hands)
        self.stab = gestures.Stabilizer(0.2)      # ignore gestures made while drawing
        if steps:
            self.say(f"Sending drawn route: {len(steps)} steps")
            self.robot.send_plan(steps)
        else:
            self.say("Drawing cancelled")

    def emergency_home(self):
        self.say("FIST: force stop + returning home")
        self.robot.stop()
        time.sleep(0.15)
        self.robot.home()

    def add_move(self, kind, secs=None):
        if self.route_sent:                       # first move after a GO = new route
            self.route, self.route_sent = [], False
        if secs is not None and self.route and self.route[-1][0] == kind:
            self.route[-1] = (kind, round(self.route[-1][1] + secs, 2))
        else:
            self.route.append((kind, secs) if secs is not None else (kind,))
        self.say("recorded: " + " > ".join(self.fmt(r) for r in self.route))

    @staticmethod
    def fmt(r):
        return {"F": f"FWD {r[1] if len(r) > 1 else 0:.1f}s", "B": f"BACK {r[1] if len(r) > 1 else 0:.1f}s",
                "L": "LEFT", "R": "RIGHT"}[r[0]]

    def save_route(self):
        os.makedirs(ROUTES, exist_ok=True)
        with open(LAST_ROUTE, "w", encoding="utf-8") as f:
            json.dump(self.route, f)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        name = os.path.join(ROUTES, f"gesture_route_{stamp}.json")
        with open(name, "w", encoding="utf-8") as f:
            json.dump(self.route, f)
        print("saved", name)

    def run_route(self, route):
        steps = pp.route_to_steps(route, self.cfg)
        if not steps:
            self.say("Route is empty - show some moves first")
            return
        self.say("GO: " + ", ".join(pp.describe_steps(steps)))
        self.robot.send_plan(steps)

    # ------------------------------------------------------------ modes
    def handle(self, g, held, changed):
        busy = self.robot.running
        c = self.cfg

        # choose a mode with 1 / 2 / 3 fingers (not while a route runs)
        if not busy and g in ("ONE", "TWO", "THREE") and held >= c["mode_hold_seconds"] \
                and self.stab.once("mode"):
            want = {"ONE": 1, "TWO": 2, "THREE": 3}[g]
            if want != self.mode or want == 3:
                self.set_mode(want)
            return

        if self.mode == 1:
            letter = {"PALM": "F", "POINT_LEFT": "L", "POINT_RIGHT": "R", "THUMB_DOWN": "B"}.get(g, "S")
            self.robot.manual(letter)

        elif self.mode == 2:
            if busy:
                if g == "FIST" and held >= c["fist_hold_seconds"] and self.stab.once("home") \
                        and not self.robot.homing:
                    self.emergency_home()
                return
            # a move finished -> store it with its duration
            # (the new gesture needed confirm_s to be confirmed -> remove that from the time)
            secs = self.prev_held - self.stab.confirm_s
            if changed and self.prev in ("PALM", "THUMB_DOWN") and secs > 0.3:
                kind = "F" if self.prev == "PALM" else "B"
                self.add_move(kind, round(secs, 2))
            if changed and g in ("POINT_LEFT", "POINT_RIGHT"):
                self.add_move("L" if g == "POINT_LEFT" else "R")
            if g == "OK" and held >= c["ok_hold_seconds"] and self.stab.once("go"):
                if not self.route:
                    self.say("Route is empty - show PALM / POINT first, then OK")
                else:
                    self.save_route()
                    if not self.robot.connected:
                        self.say("Route SAVED, but robot not connected (" + self.robot.describe() + ")")
                    else:
                        self.run_route(self.route)
                    self.route_sent = True
            if g == "FIST" and held >= c["clear_hold_seconds"] and self.stab.once("clear") and self.route:
                self.route, self.route_sent = [], False
                self.say("Route cleared (fist 3 s)")
            if g == "THUMB_UP" and held >= 1.0 and self.stab.once("replay"):
                if self.route and not self.route_sent:
                    # a new route is waiting -> thumb up also means GO (never lose it)
                    self.save_route()
                    if self.robot.connected:
                        self.run_route(self.route)
                    else:
                        self.say("Route SAVED, but robot not connected")
                    self.route_sent = True
                elif os.path.exists(LAST_ROUTE):
                    with open(LAST_ROUTE, encoding="utf-8") as f:
                        saved = [tuple(x) for x in json.load(f)]
                    self.say("Replaying saved route")
                    self.run_route(saved)
                else:
                    self.say("No saved route yet")

        elif self.mode == 3:
            if busy and g == "FIST" and held >= c["fist_hold_seconds"] and self.stab.once("home") \
                    and not self.robot.homing:
                self.emergency_home()

    # ------------------------------------------------------------ main loop
    def loop(self):
        win = "ENISO gesture robot"
        self.prev, self.prev_held = "NONE", 0.0
        while True:
            ok, frame = self.cap.read()
            if not ok:
                print("camera read failed")
                break
            frame = cv2.flip(frame, 1)
            fh, fw = frame.shape[:2]
            res = self.hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            raw = None
            if res.multi_hand_landmarks:
                hand = res.multi_hand_landmarks[0]
                self.mp_draw.draw_landmarks(frame, hand, self.mp_hands.HAND_CONNECTIONS)
                raw = gestures.classify([(p.x * fw, p.y * fh, p.z * fw) for p in hand.landmark])

            g, held, changed = self.stab.update(raw)
            self.handle(g, held, changed)
            if changed:
                self.prev, self.prev_held = g, 0.0
            else:
                self.prev, self.prev_held = g, held

            if self.was_running and not self.robot.running:
                self.say(self.robot.describe())
            self.was_running = self.robot.running

            self.draw_hud(frame, raw, g, held)
            cv2.imshow(win, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if not self.keys(key):
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
        self.robot.manual("S")
        self.robot.close()
        self.cap.release()
        cv2.destroyAllWindows()

    def keys(self, key):
        if key == 255:
            return True
        ch = chr(key)
        if ch in "0123" and not self.robot.running:
            self.set_mode(int(ch))
        elif ch == " ":
            self.robot.stop()
            self.robot.manual("S")
            self.say("STOP (space)")
        elif ch in "hH":
            self.robot.home()
            self.say("Going home (H)")
        elif ch in "+=":
            self.speed = min(9, self.speed + 1)
            self.robot.set_speed_digit(self.speed)
            self.say(f"manual speed {self.speed}")
        elif ch in "-_":
            self.speed = max(1, self.speed - 1)
            self.robot.set_speed_digit(self.speed)
            self.say(f"manual speed {self.speed}")
        elif ch in "uU" and self.route:
            self.route.pop()
            self.say("undo")
        elif ch in "cC":
            self.route, self.route_sent = [], False
            self.say("Route cleared")
        return True

    def draw_hud(self, img, raw, g, held):
        h, w = img.shape[:2]
        overlay = img.copy()
        cv2.rectangle(overlay, (0, 0), (w, 120), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.45, img, 0.55, 0, img)
        put(img, MODE_NAMES[self.mode], (12, 30), 0.85, (0, 255, 255), 2)
        put(img, f"gesture: {g} ({held:.1f}s)   raw: {raw}", (12, 58), 0.6)
        put(img, f"robot: {self.robot.describe()}", (12, 84), 0.6, (180, 255, 180))
        if time.time() - self.msg_t < 4:
            put(img, self.msg[:90], (12, 110), 0.6, (0, 200, 255))

        # progress bar for hold-to-trigger gestures
        need = {"ONE": self.cfg["mode_hold_seconds"], "TWO": self.cfg["mode_hold_seconds"],
                "THREE": self.cfg["mode_hold_seconds"], "OK": self.cfg["ok_hold_seconds"],
                "THUMB_UP": 1.0}.get(g)
        if g == "FIST":
            need = self.cfg["fist_hold_seconds"] if self.robot.running else (
                self.cfg["clear_hold_seconds"] if self.mode == 2 else None)
        if need and not (g in ("ONE", "TWO", "THREE") and self.robot.running):
            frac = min(1.0, held / need)
            cv2.rectangle(img, (w - 220, 20), (w - 20, 40), (255, 255, 255), 1)
            cv2.rectangle(img, (w - 220, 20), (w - 220 + int(200 * frac), 40), (0, 200, 0), -1)
            put(img, g, (w - 220, 60), 0.55)

        if self.mode == 2:
            items = [self.fmt(r) for r in self.route]
            if g in ("PALM", "THUMB_DOWN") and not self.robot.running:
                items.append(f"[{'FWD' if g == 'PALM' else 'BACK'} {held:.1f}s...]")
            text = " > ".join(items) or "(no moves yet)"
            label = "route (sent, saved): " if self.route_sent else "route: "
            put(img, label + text[-80:], (12, h - 95), 0.6, (255, 220, 120))
            if self.robot.running:
                put(img, "ROBOT BUSY - gestures ignored (fist = go home, SPACE = stop)",
                    (12, h - 120), 0.6, (0, 0, 255), 2)

        for i, line in enumerate(HELP[self.mode]):
            put(img, line, (12, h - 70 + i * 20), 0.5, (230, 230, 230))
        draw_minimap(img, self.robot.pose())


def main():
    ap = argparse.ArgumentParser(description="ENISO gesture robot")
    ap.add_argument("--sim", action="store_true", help="no robot: simulate it on screen")
    ap.add_argument("--port", help="Bluetooth COM port, e.g. COM5")
    ap.add_argument("--camera", type=int, help="camera index (0 = built-in)")
    ap.add_argument("--list-ports", action="store_true", help="show COM ports and exit")
    args = ap.parse_args()
    if args.list_ports:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(p.device, "-", p.description)
        return
    App(args).loop()


if __name__ == "__main__":
    main()
