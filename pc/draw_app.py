"""Mode 3: drawing board.

Ways to make the route:
  * draw with the mouse
  * "Air draw": draw with your finger in front of the camera
  * "Upload scheme": a photo/scan of a drawn path (X marks next to the line = pauses),
    or a saved .json route
X marks: draw two short crossing lines anywhere on the path, or use the "X pause"
tool and click. The robot stops 30 s (config: pause_seconds) at every X.
"""
import os
import time
import tkinter as tk
from tkinter import filedialog, messagebox

import cv2

import gestures
import path_planner as pp

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTES = os.path.join(HERE, "routes")


class DrawBoard:
    def __init__(self, cfg, cap=None, hands=None):
        self.cfg = cfg
        self.cap, self.hands = cap, hands
        self.W, self.H = cfg["canvas_width_px"], cfg["canvas_height_px"]
        self.strokes, self.pauses = [], []
        self.current = None
        self.result = None
        self.bg_photo = None

        self.root = tk.Tk()
        self.root.title("Mode 3 - draw the robot's route")
        self.root.protocol("WM_DELETE_WINDOW", self.cancel)
        self.root.attributes("-topmost", True)
        self.root.after(500, lambda: self.root.attributes("-topmost", False))

        left = tk.Frame(self.root)
        left.pack(side=tk.LEFT, padx=8, pady=8)
        self.canvas = tk.Canvas(left, width=self.W, height=self.H, bg="white",
                                highlightthickness=1, highlightbackground="#888")
        self.canvas.pack()
        self.info = tk.Label(left, anchor="w", justify="left")
        self.info.pack(fill=tk.X)

        side = tk.Frame(self.root)
        side.pack(side=tk.LEFT, fill=tk.Y, padx=8, pady=8)
        self.tool = tk.StringVar(value="pen")
        tk.Label(side, text="Tool", font=("Segoe UI", 10, "bold")).pack(anchor="w")
        tk.Radiobutton(side, text="Pen (draw path)", variable=self.tool, value="pen").pack(anchor="w")
        tk.Radiobutton(side, text="X pause (click)", variable=self.tool, value="x").pack(anchor="w")

        for text, cmd in [("Undo", self.undo), ("Clear", self.clear),
                          ("Air draw (camera)", self.air_draw),
                          ("Upload scheme (image/json)", self.upload),
                          ("Save drawing", self.save)]:
            tk.Button(side, text=text, command=cmd, width=26).pack(pady=2)

        tk.Label(side, text="Floor width (cm) of this board").pack(anchor="w", pady=(10, 0))
        self.floor = tk.Scale(side, from_=100, to=1500, resolution=25, orient=tk.HORIZONTAL,
                              length=200, command=lambda _v: self.refresh())
        self.floor.set(cfg["floor_width_cm"])
        self.floor.pack(anchor="w")
        tk.Label(side, text="Straightening (higher = straighter)").pack(anchor="w")
        self.straight = tk.Scale(side, from_=2, to=40, orient=tk.HORIZONTAL, length=200,
                                 command=lambda _v: self.refresh())
        self.straight.set(cfg["straightness_px"])
        self.straight.pack(anchor="w")
        self.align = tk.BooleanVar(value=True)
        tk.Checkbutton(side, text="Robot already faces the first line",
                       variable=self.align, command=self.refresh).pack(anchor="w")

        tk.Label(side, text="Robot steps", font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(10, 0))
        self.listbox = tk.Listbox(side, width=30, height=14)
        self.listbox.pack()

        tk.Button(side, text="GO  - send to robot", bg="#2e7d32", fg="white",
                  font=("Segoe UI", 11, "bold"), width=24, command=self.go).pack(pady=(10, 2))
        tk.Button(side, text="Cancel", width=26, command=self.cancel).pack()

        self.canvas.bind("<ButtonPress-1>", self.on_down)
        self.canvas.bind("<B1-Motion>", self.on_move)
        self.canvas.bind("<ButtonRelease-1>", self.on_up)
        self.root.bind("<Control-z>", lambda _e: self.undo())
        self.root.bind("<Return>", lambda _e: self.go())
        self.root.bind("<Escape>", lambda _e: self.cancel())
        self.refresh()

    # ----------------------------------------------------------- mouse
    def on_down(self, e):
        if self.tool.get() == "x":
            self.pauses.append((e.x, e.y))
            self.refresh()
            return
        self.current = [(e.x, e.y)]

    def on_move(self, e):
        if self.current is not None:
            self.current.append((e.x, e.y))
            p = self.current
            self.canvas.create_line(p[-2][0], p[-2][1], e.x, e.y, fill="#444", width=3, tags="live")

    def on_up(self, _e):
        if self.current and len(self.current) > 1:
            self.strokes.append(self.current)
        self.current = None
        self.refresh()

    # ----------------------------------------------------------- buttons
    def undo(self):
        if self.pauses and self.tool.get() == "x":
            self.pauses.pop()
        elif self.strokes:
            self.strokes.pop()
        elif self.pauses:
            self.pauses.pop()
        self.refresh()

    def clear(self):
        self.strokes, self.pauses, self.bg_photo = [], [], None
        self.refresh()

    def save(self):
        os.makedirs(ROUTES, exist_ok=True)
        path = filedialog.asksaveasfilename(parent=self.root, initialdir=ROUTES,
                                            defaultextension=".json",
                                            filetypes=[("Route drawing", "*.json")])
        if path:
            pp.save_drawing(path, self.strokes, self.pauses)

    def upload(self):
        os.makedirs(ROUTES, exist_ok=True)
        path = filedialog.askopenfilename(parent=self.root, initialdir=ROUTES, filetypes=[
            ("Scheme image or route", "*.png *.jpg *.jpeg *.bmp *.json"), ("All", "*.*")])
        if not path:
            return
        try:
            if path.lower().endswith(".json"):
                self.strokes, self.pauses = pp.load_drawing(path)
                self.bg_photo = None
            else:
                strokes, pauses, img = pp.trace_image(path, self.W, self.H)
                if not strokes:
                    messagebox.showwarning("Upload", "No line found in that picture.", parent=self.root)
                    return
                self.strokes, self.pauses = strokes, pauses
                self._set_background(img)
        except Exception as ex:  # noqa: BLE001
            messagebox.showerror("Upload", f"Could not read the file:\n{ex}", parent=self.root)
            return
        self.refresh()

    def _set_background(self, img):
        # light, faded copy of the scheme behind the traced path
        faded = cv2.addWeighted(img, 0.35, img * 0 + 255, 0.65, 0)
        ok, png = cv2.imencode(".png", faded)
        if ok:
            import base64
            self.bg_photo = tk.PhotoImage(data=base64.b64encode(png.tobytes()))

    def air_draw(self):
        if self.cap is None or self.hands is None:
            messagebox.showinfo("Air draw", "Camera not available.", parent=self.root)
            return
        self.root.withdraw()
        try:
            strokes = air_draw(self.cap, self.hands, self.W, self.H)
        finally:
            self.root.deiconify()
        if strokes:
            self.strokes.extend(strokes)
        self.refresh()

    def go(self):
        steps, _ = self._plan()
        if not steps:
            messagebox.showwarning("Route", "Draw a path first.", parent=self.root)
            return
        os.makedirs(ROUTES, exist_ok=True)
        pp.save_drawing(os.path.join(ROUTES, "last_drawing.json"), self.strokes, self.pauses)
        self.result = steps
        self.root.destroy()

    def cancel(self):
        self.result = None
        self.root.destroy()

    # ----------------------------------------------------------- preview
    def _plan(self):
        cfg = dict(self.cfg)
        cfg["floor_width_cm"] = float(self.floor.get())
        cfg["straightness_px"] = float(self.straight.get())
        return pp.drawing_to_steps(self.strokes, self.pauses, cfg, self.align.get())

    def refresh(self):
        if not hasattr(self, "listbox"):
            return          # called by a slider while the window is still being built
        c = self.canvas
        c.delete("all")
        if self.bg_photo is not None:
            c.create_image(self.W // 2, self.H // 2, image=self.bg_photo)
        cm_per_px = float(self.floor.get()) / self.W
        grid = max(10, int(round(50 / cm_per_px)))       # a line every 50 cm
        for x in range(0, self.W, grid):
            c.create_line(x, 0, x, self.H, fill="#eee")
        for y in range(0, self.H, grid):
            c.create_line(0, y, self.W, y, fill="#eee")

        for s in self.strokes:
            c.create_line(*[v for p in s for v in p], fill="#bbb", width=3, smooth=True)

        steps, nodes = self._plan()
        if len(nodes) >= 2:
            c.create_line(*[v for n in nodes for v in n[:2]], fill="#1565c0", width=4, arrow=tk.LAST,
                          arrowshape=(14, 16, 6))
        for n in nodes:
            c.create_oval(n[0] - 3, n[1] - 3, n[0] + 3, n[1] + 3, fill="#1565c0", outline="")
            if n[2]:
                self._x(n[0], n[1])
        if nodes:
            x, y = nodes[0][:2]
            c.create_oval(x - 9, y - 9, x + 9, y + 9, outline="#2e7d32", width=3)
            c.create_text(x, y - 18, text="START", fill="#2e7d32", font=("Segoe UI", 9, "bold"))
        for p in self.pauses:
            c.create_text(p[0] + 12, p[1] - 12, text="X", fill="#c62828")

        self.listbox.delete(0, tk.END)
        for i, line in enumerate(pp.describe_steps(steps), 1):
            self.listbox.insert(tk.END, f"{i:>2}. {line}")
        total_cm = sum(abs(v) for t, v in steps if t == "D")
        n_pause = sum(1 for t, _ in steps if t == "W")
        self.info.config(text=(f"grid = 50 cm   |   path {total_cm / 100:.2f} m, {n_pause} pause(s) of "
                               f"{self.cfg['pause_seconds']} s   |   draw two small crossing lines = X pause"))

    def _x(self, x, y, r=9):
        self.canvas.create_line(x - r, y - r, x + r, y + r, fill="#c62828", width=3)
        self.canvas.create_line(x - r, y + r, x + r, y - r, fill="#c62828", width=3)
        self.canvas.create_text(x + 22, y, text=f"{self.cfg['pause_seconds']}s", fill="#c62828")

    def run(self):
        self.root.mainloop()
        return self.result


def open_draw_window(cfg, cap=None, hands=None):
    """Blocks until the user presses GO (returns steps) or Cancel (returns None)."""
    return DrawBoard(cfg, cap, hands).run()


# =================================================================== air drawing

def air_draw(cap, hands, W, H):
    """Draw in the air with your index finger.
    index finger only = pen down, open palm = pen up (move without drawing),
    OK sign held 1 s = finished, fist held 1 s = cancel."""
    import numpy as np
    win = "Air draw - index finger draws, palm lifts the pen, OK = done, fist = cancel"
    stab = gestures.Stabilizer(0.12)
    strokes, cur = [], None
    smooth = None
    result = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame = cv2.flip(frame, 1)
        fh, fw = frame.shape[:2]
        res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        board = np.full((H, W, 3), 255, np.uint8)
        g = None
        tip = None
        if res.multi_hand_landmarks:
            lm = res.multi_hand_landmarks[0].landmark
            pts = [(p.x * fw, p.y * fh, p.z * fw) for p in lm]
            g = gestures.classify(pts)
            # the middle 70 % of the camera image = the whole board
            bx = (lm[8].x - 0.15) / 0.7 * W
            by = (lm[8].y - 0.15) / 0.7 * H
            bx, by = min(max(bx, 0), W - 1), min(max(by, 0), H - 1)
            smooth = (bx, by) if smooth is None else (smooth[0] * 0.55 + bx * 0.45, smooth[1] * 0.55 + by * 0.45)
            tip = smooth
        stable, held, _ = stab.update(g)
        pen = stable in ("ONE", "POINT_LEFT", "POINT_RIGHT", "POINT_DOWN") and tip is not None
        if pen:
            if cur is None:
                cur = [tip]
            elif np.hypot(tip[0] - cur[-1][0], tip[1] - cur[-1][1]) > 3:
                cur.append(tip)
        elif cur is not None:
            if len(cur) > 1:
                strokes.append(cur)
            cur = None
        if stable == "OK" and held > 1.0:
            result = strokes
            break
        if stable == "FIST" and held > 1.0:
            result = None
            break

        for s in strokes + ([cur] if cur else []):
            if len(s) > 1:
                cv2.polylines(board, [np.array(s, np.int32)], False, (60, 60, 60), 3, cv2.LINE_AA)
        if tip is not None:
            cv2.circle(board, (int(tip[0]), int(tip[1])), 8, (0, 160, 0) if pen else (0, 0, 220), -1)
        small = cv2.resize(frame, (W // 3, int(fh * (W // 3) / fw)))
        board[0:small.shape[0], W - small.shape[1]:W] = small
        cv2.putText(board, f"{stable}  {'PEN DOWN' if pen else 'pen up'}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
        cv2.putText(board, "index = draw | palm = lift | OK 1s = done | fist 1s = cancel | ESC",
                    (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1)
        cv2.imshow(win, board)
        key = cv2.waitKey(1) & 0xFF
        if key == 27:
            result = None
            break
        if key in (13, 32):
            result = strokes + ([cur] if cur and len(cur) > 1 else [])
            break
    cv2.destroyWindow(win)
    time.sleep(0.05)
    if result:
        return [[(float(x), float(y)) for x, y in s] for s in result]
    return result
