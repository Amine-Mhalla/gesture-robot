"""Turns drawings / gesture routes into robot steps.

Why straight lines stay straight:
  1. A hand-drawn "straight" line is wobbly. Ramer-Douglas-Peucker simplification
     plus merging of almost-collinear pieces turns it into ONE segment -> ONE drive
     command instead of 20 small zig-zags.
  2. Every turn is sent as an ABSOLUTE heading ('A'), not "turn +90". The robot's gyro
     then corrects any error of the previous turn, so errors never add up.
"""
import json
import math

# --------------------------------------------------------------- geometry


def wrap180(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


def length(poly):
    return sum(math.dist(poly[i], poly[i + 1]) for i in range(len(poly) - 1))


def rdp(points, eps):
    if len(points) < 3:
        return list(points)
    (x1, y1), (x2, y2) = points[0], points[-1]
    dx, dy = x2 - x1, y2 - y1
    norm = math.hypot(dx, dy)
    best_i, best_d = 0, -1.0
    for i in range(1, len(points) - 1):
        px, py = points[i]
        if norm == 0:
            d = math.hypot(px - x1, py - y1)
        else:
            d = abs(dy * px - dx * py + x2 * y1 - y2 * x1) / norm
        if d > best_d:
            best_i, best_d = i, d
    if best_d > eps:
        left = rdp(points[: best_i + 1], eps)
        right = rdp(points[best_i:], eps)
        return left[:-1] + right
    return [points[0], points[-1]]


def _seg_intersection(p1, p2, p3, p4):
    d = (p2[0] - p1[0]) * (p4[1] - p3[1]) - (p2[1] - p1[1]) * (p4[0] - p3[0])
    if abs(d) < 1e-9:
        return None
    t = ((p3[0] - p1[0]) * (p4[1] - p3[1]) - (p3[1] - p1[1]) * (p4[0] - p3[0])) / d
    u = ((p3[0] - p1[0]) * (p2[1] - p1[1]) - (p3[1] - p1[1]) * (p2[0] - p1[0])) / d
    if 0 <= t <= 1 and 0 <= u <= 1:
        return (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))
    return None


def strokes_cross(a, b):
    for i in range(len(a) - 1):
        for j in range(len(b) - 1):
            hit = _seg_intersection(a[i], a[i + 1], b[j], b[j + 1])
            if hit:
                return hit
    return None


# --------------------------------------------------------------- drawing -> path


def split_x_marks(strokes, max_len):
    """Two short strokes that cross each other = an X mark (pause point)."""
    short = [i for i, s in enumerate(strokes) if len(s) >= 2 and length(s) <= max_len]
    used, pauses = set(), []
    for a in short:
        if a in used:
            continue
        for b in short:
            if b == a or b in used:
                continue
            hit = strokes_cross(strokes[a], strokes[b])
            if hit:
                used.update((a, b))
                pauses.append(hit)
                break
    path = [s for i, s in enumerate(strokes) if i not in used and len(s) >= 2]
    return path, pauses


def join_strokes(strokes):
    """All path strokes become one polyline (the robot drives straight between them)."""
    poly = []
    for s in strokes:
        for p in s:
            if not poly or math.dist(poly[-1], p) > 0.5:
                poly.append((float(p[0]), float(p[1])))
    return poly


def simplify(poly, eps_px, min_turn_deg, min_seg_px):
    if len(poly) < 2:
        return poly
    pts = rdp(poly, eps_px)
    changed = True
    while changed and len(pts) > 2:
        changed = False
        # drop tiny segments (shaking hand)
        for i in range(1, len(pts) - 1):
            if math.dist(pts[i - 1], pts[i]) < min_seg_px:
                del pts[i]
                changed = True
                break
        if changed:
            continue
        # merge almost-straight corners -> one long straight segment
        for i in range(1, len(pts) - 1):
            a1 = math.degrees(math.atan2(pts[i][1] - pts[i - 1][1], pts[i][0] - pts[i - 1][0]))
            a2 = math.degrees(math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]))
            if abs(wrap180(a2 - a1)) < min_turn_deg:
                del pts[i]
                changed = True
                break
    if len(pts) == 2 and math.dist(pts[0], pts[1]) < 1e-6:
        return pts[:1]
    return pts


def insert_pauses(pts, pauses, snap_px=80):
    """Put every X mark on the nearest point of the path. Returns [(x, y, pause?)]."""
    nodes = [[p[0], p[1], False] for p in pts]
    for px, py in pauses:
        best = None
        for i in range(len(nodes) - 1):
            ax, ay, _ = nodes[i]
            bx, by, _ = nodes[i + 1]
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            t = 0 if l2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
            qx, qy = ax + t * dx, ay + t * dy
            d = math.hypot(px - qx, py - qy)
            if best is None or d < best[0]:
                best = (d, i, t, qx, qy)
        if best is None and nodes:
            best = (math.dist(nodes[0][:2], (px, py)), 0, 0.0, nodes[0][0], nodes[0][1])
        if best is None or best[0] > snap_px:
            continue
        _, i, t, qx, qy = best
        seg_len = math.dist(nodes[i][:2], nodes[i + 1][:2]) if i + 1 < len(nodes) else 0
        if t * seg_len < 6:
            nodes[i][2] = True
        elif (1 - t) * seg_len < 6:
            nodes[i + 1][2] = True
        else:
            nodes.insert(i + 1, [qx, qy, True])
    return [tuple(n) for n in nodes]


def nodes_to_steps(nodes, cm_per_px, pause_ms, align_start=True):
    """Canvas nodes -> robot steps. Canvas: y goes DOWN, robot heading + = left."""
    steps = []
    if not nodes:
        return steps
    if nodes[0][2]:
        steps.append(("W", pause_ms))
    if len(nodes) < 2:
        return steps

    def ang(a, b):
        return math.degrees(math.atan2(-(b[1] - a[1]), b[0] - a[0]))

    start_dir = ang(nodes[0], nodes[1]) if align_start else 90.0
    heading = 0.0
    for i in range(len(nodes) - 1):
        a, b = nodes[i], nodes[i + 1]
        dist_cm = math.dist(a[:2], b[:2]) * cm_per_px
        if dist_cm >= 0.5:
            target = round(wrap180(ang(a, b) - start_dir), 1)
            if abs(wrap180(target - heading)) > 1.0:
                steps.append(("A", target))
                heading = target
            steps.append(("D", round(dist_cm, 1)))
        if b[2]:
            steps.append(("W", pause_ms))
    return steps


def drawing_to_steps(strokes, extra_pauses, cfg, align_start=True):
    """Full pipeline. Returns (steps, nodes) - nodes are for drawing the preview."""
    cm_per_px = cfg["floor_width_cm"] / cfg["canvas_width_px"]
    path_strokes, x_pauses = split_x_marks(strokes, cfg["x_mark_max_len_px"])
    poly = join_strokes(path_strokes)
    pts = simplify(poly, cfg["straightness_px"], cfg["min_turn_deg"],
                   cfg["min_segment_cm"] / cm_per_px)
    nodes = insert_pauses(pts, list(x_pauses) + list(extra_pauses))
    steps = nodes_to_steps(nodes, cm_per_px, int(cfg["pause_seconds"] * 1000), align_start)
    return steps, nodes


# --------------------------------------------------------------- gesture route (mode 2)


def route_to_steps(route, cfg):
    """route items: ('F', seconds) ('B', seconds) ('L',) ('R',)"""
    steps, heading = [], 0.0
    turn = cfg["turn_angle_deg"]
    for item in route:
        kind = item[0]
        if kind == "L":
            heading = wrap180(heading + turn)
            steps.append(("A", heading))
        elif kind == "R":
            heading = wrap180(heading - turn)
            steps.append(("A", heading))
        elif kind in ("F", "B"):
            cm = item[1] * cfg["cm_per_sec"]
            steps.append(("D", round(cm if kind == "F" else -cm, 1)))
    return steps


def describe_steps(steps):
    out = []
    for t, v in steps:
        if t == "A":
            out.append(f"face {v:+.0f} deg")
        elif t == "T":
            out.append(f"turn {v:+.0f} deg")
        elif t == "D":
            out.append(f"{'forward' if v >= 0 else 'back'} {abs(v):.0f} cm")
        elif t == "W":
            out.append(f"PAUSE {v / 1000:.0f} s")
    return out


# --------------------------------------------------------------- uploaded scheme image


def trace_image(path, canvas_w, canvas_h):
    """Read a scheme picture (dark lines on light paper).

    Returns (strokes, pauses, bgr_image_resized).
      - the biggest drawing = the path (thinned to a 1-pixel line and followed)
      - small separate marks (like an X next to the line) = pause points
    """
    import cv2
    import numpy as np

    img = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("cannot read image")
    h, w = img.shape[:2]
    scale = min(canvas_w / w, canvas_h / h)
    img = cv2.resize(img, (max(1, int(w * scale)), max(1, int(h * scale))))
    ox, oy = (canvas_w - img.shape[1]) // 2, (canvas_h - img.shape[0]) // 2

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    n, labels, stats, cents = cv2.connectedComponentsWithStats(bw)
    if n <= 1:
        return [], [], img
    sizes = stats[1:, cv2.CC_STAT_AREA]
    main = 1 + int(np.argmax(sizes))
    pauses = []
    for k in range(1, n):
        if k == main or stats[k, cv2.CC_STAT_AREA] < 30:
            continue
        bw_k, bh_k = stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT]
        if max(bw_k, bh_k) < 0.25 * max(img.shape[:2]):
            pauses.append((cents[k][0] + ox, cents[k][1] + oy))

    mask = (labels == main).astype(np.uint8) * 255
    skel = _thin(mask)
    pts = _follow_skeleton(skel)
    stroke = [(x + ox, y + oy) for x, y in pts]
    return ([stroke] if len(stroke) > 1 else []), pauses, img


def _thin(mask):
    import cv2
    import numpy as np
    try:
        return cv2.ximgproc.thinning(mask)
    except AttributeError:
        # fallback: morphological skeleton (needs no opencv-contrib)
        skel = np.zeros_like(mask)
        el = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
        img = mask.copy()
        while cv2.countNonZero(img):
            eroded = cv2.erode(img, el)
            skel |= cv2.subtract(img, cv2.dilate(eroded, el))
            img = eroded
        return skel


def _follow_skeleton(skel):
    import numpy as np
    ys, xs = np.nonzero(skel)
    pix = set(zip(xs.tolist(), ys.tolist()))
    if not pix:
        return []
    nbrs = [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)]

    def neigh(p):
        return [(p[0] + dx, p[1] + dy) for dx, dy in nbrs if (p[0] + dx, p[1] + dy) in pix]

    ends = [p for p in pix if len(neigh(p)) == 1]
    cur = min(ends) if ends else min(pix)          # open line: start at an end
    total = len(pix)
    seen, path = {cur}, [cur]
    while True:
        nxt = [q for q in neigh(cur) if q not in seen]
        if not nxt:
            left = pix - seen
            if len(left) < 0.15 * total:
                break
            cur = min(left, key=lambda q: (q[0] - cur[0]) ** 2 + (q[1] - cur[1]) ** 2)
        else:
            # prefer straight-ahead neighbours (4-connected first)
            nxt.sort(key=lambda q: abs(q[0] - cur[0]) + abs(q[1] - cur[1]))
            cur = nxt[0]
        seen.add(cur)
        path.append(cur)
    if not ends and len(path) > 10:
        path.append(path[0])                          # closed shape: finish the loop
    return path


# --------------------------------------------------------------- save / load


def save_drawing(path, strokes, pauses):
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"strokes": strokes, "pauses": pauses}, f)


def load_drawing(path):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    return [[tuple(p) for p in s] for s in d.get("strokes", [])], [tuple(p) for p in d.get("pauses", [])]
