"""Hand gesture recognition on top of MediaPipe hand landmarks.

Gestures (camera image is mirrored, so "right" = YOUR right):
  PALM         open hand (4 or 5 fingers up)         -> forward
  POINT_LEFT   only index finger, pointing left       -> turn left
  POINT_RIGHT  only index finger, pointing right      -> turn right
  THUMB_DOWN   fist with thumb pointing down          -> backward
  THUMB_UP     fist with thumb pointing up            -> replay saved route (mode 2)
  FIST         closed hand                            -> stop / force stop + go home
  OK           thumb tip touches index tip, other 3 up -> start the route
  ONE / TWO / THREE  1, 2 or 3 fingers up (index, +middle, +ring) -> choose mode
"""
import math
import time

WRIST = 0
TIPS = [8, 12, 16, 20]
PIPS = [6, 10, 14, 18]


MCPS = [5, 9, 13, 17]


def _d(a, b):
    """Distance; uses depth (z) too when MediaPipe gives it, so fingers that point
    towards the camera are not mistaken for folded fingers."""
    if len(a) > 2 and len(b) > 2:
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)
    return math.hypot(a[0] - b[0], a[1] - b[1])


def classify(pts):
    """pts: 21 landmark points (x, y) or (x, y, z) in PIXELS. Returns a gesture name."""
    palm = _d(pts[0], pts[9]) or 1.0
    ext = [_d(pts[WRIST], pts[t]) > _d(pts[WRIST], pts[p]) * 1.12 for t, p in zip(TIPS, PIPS)]
    index, middle, ring, pinky = ext
    # looser "not curled into the palm" test (tip clearly beyond the knuckle)
    opened = [_d(pts[WRIST], pts[t]) > _d(pts[WRIST], pts[m]) * 1.25 for t, m in zip(TIPS, MCPS)]
    pinch = _d(pts[4], pts[8])

    # OK: thumb tip touches index tip, the other fingers (at least 2 of 3) not curled.
    if pinch < 0.45 * palm and (sum(opened[1:]) >= 2 or (middle + ring + pinky) >= 2):
        return "OK"

    if all(ext):
        return "PALM"

    if not any(ext):
        vx, vy = pts[4][0] - pts[2][0], pts[4][1] - pts[2][1]
        length = math.hypot(vx, vy)
        if length > 0.45 * palm:
            # thumb up = thumb tip far from the index (an OK sign has them touching)
            if vy < -0.65 * length and pts[4][1] < pts[5][1] and pinch > 0.5 * palm:
                return "THUMB_UP"
            if vy > 0.65 * length and pts[4][1] > pts[17][1]:
                return "THUMB_DOWN"
        return "FIST"

    if index and not middle and not ring and not pinky:
        dx, dy = pts[8][0] - pts[5][0], pts[8][1] - pts[5][1]
        if abs(dx) > abs(dy) * 1.1:
            return "POINT_RIGHT" if dx > 0 else "POINT_LEFT"
        return "ONE" if dy < 0 else "POINT_DOWN"

    if index and middle and not ring and not pinky:
        return "TWO"
    if index and middle and ring and not pinky:
        return "THREE"
    if index and pinky and not middle and not ring:
        return "ROCK"
    return "UNKNOWN"


class Stabilizer:
    """Turns noisy per-frame gestures into a stable gesture + how long it is held."""

    def __init__(self, confirm_s=0.2):
        self.confirm_s = confirm_s
        self.raw = None
        self.raw_since = 0.0
        self.stable = "NONE"
        self.stable_since = time.time()
        self.fired = set()          # one-shot triggers already used for this hold

    def update(self, raw, now=None):
        now = now or time.time()
        raw = raw or "NONE"
        if raw != self.raw:
            self.raw, self.raw_since = raw, now
        changed = False
        if raw != self.stable and now - self.raw_since >= self.confirm_s:
            self.stable = raw
            self.stable_since = self.raw_since   # count from when it first appeared
            self.fired = set()
            changed = True
        return self.stable, now - self.stable_since, changed

    def once(self, key):
        """True only the first time per hold -> use for triggers like 'OK held 1 s'."""
        if key in self.fired:
            return False
        self.fired.add(key)
        return True
