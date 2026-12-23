"""Angle of the three-face paddle from the outline of each visible face.

0 degrees is maximal red. Positive rotation shows black at 120 degrees,
then blue at 240 degrees, then red again. A wide window covers the faces
above and below the axle. Red and blue come from color. Black tape is the
dark panel whose outline is a real edge, not the perforated plate behind
it. The quadrilateral's taper, compared with the face-on red face, is the
perspective angle.

The HSV conversion matches OpenCV's 8-bit BGR to HSV path so the Java
port classifies the same pixels. The perspective math matches PaddleAngle.
"""

import json
import math
import os

import cv2
import numpy as np

COLORS = ("red", "black", "blue")
CENTERS = {"red": 0.0, "black": 120.0, "blue": 240.0}
SQRT3 = math.sqrt(3.0)
HSV_SHIFT = 12
CONFIG_NAME = "paddle_calibration.json"

_SDIV = [0] * 256
_HDIV = [0] * 256


def _cv_round(value):
    if value >= 0:
        return int(math.floor(value + 0.5))
    return int(math.ceil(value - 0.5))


for _i in range(1, 256):
    _SDIV[_i] = _cv_round((255 << HSV_SHIFT) / float(_i))
    _HDIV[_i] = _cv_round((180 << HSV_SHIFT) / (6.0 * _i))


def wrap360(deg):
    deg = deg % 360.0
    if deg < 0.0:
        deg += 360.0
    return deg


def wrap_signed(deg):
    wrapped = wrap360(deg)
    if wrapped >= 180.0:
        wrapped -= 360.0
    return wrapped


def bgr_to_hsv(blue, green, red):
    """OpenCV 8-bit COLOR_BGR2HSV for one pixel. Returns H, S, V."""
    value = blue
    vmin = blue
    if green > value:
        value = green
    if red > value:
        value = red
    if green < vmin:
        vmin = green
    if red < vmin:
        vmin = red
    diff = value - vmin
    vr = -1 if value == red else 0
    vg = -1 if value == green else 0
    saturation = (diff * _SDIV[value] + (1 << (HSV_SHIFT - 1))) >> HSV_SHIFT
    hue = (vr & (green - blue)) + (
        (~vr) & ((vg & (blue - red + 2 * diff)) + ((~vg) & (red - green + 4 * diff)))
    )
    hue = (hue * _HDIV[diff] + (1 << (HSV_SHIFT - 1))) >> HSV_SHIFT
    if hue < 0:
        hue += 180
    return hue, saturation, value


class PaddleView:
    def __init__(self, fractions, balances, counts, roi_pixels, bounds, faces=None, axle_y=0, floor_y=0):
        self.fractions = fractions
        self.balances = balances
        self.counts = counts
        self.roi_pixels = roi_pixels
        self.bounds = bounds
        self.faces = faces or []
        self.axle_y = axle_y
        self.floor_y = floor_y

    def fraction(self, color):
        return self.fractions[color]

    def balance(self, color):
        return self.balances[color]


class PaddleEstimate:
    def __init__(self, angle_deg, confidence, geometric_deg, corrected, covered, present):
        self.angle_deg = angle_deg
        self.confidence = confidence
        self.geometric_deg = geometric_deg
        self.corrected = corrected
        self.covered = covered
        self.present = present

    @property
    def valid(self):
        return self.angle_deg is not None and not math.isnan(self.angle_deg)


class PaddleCalibration:
    def __init__(self):
        self.roi = {"x": 0.18, "y": 0.0, "w": 0.64, "h": 0.70}
        # Face-on red outline: top width, bottom width, height, in pixels at 640x360.
        self.ref_top = 278.3
        self.ref_bottom = 161.0
        self.ref_height = 151.5
        self.black_v_max = 48
        self.canny_low = 50
        self.canny_high = 140
        self.keystone_deadzone = 0.08
        self.perspective_sign = 1
        self.red_h_low_max = 12
        self.red_h_high_min = 168
        self.red_s_min = 90
        self.red_v_min = 70
        self.blue_h_low = 95
        self.blue_h_high = 130
        self.blue_s_min = 90
        self.blue_v_min = 50
        self.black_s_max = 45
        self.black_v_min = 0
        self.black_v_max = 45
        # Share of the bottom-half ROI filled by the face-on red blade.
        peak = 0.8335227272727272
        self.scales = {"red": peak, "black": peak, "blue": peak}
        self.presence = 0.08
        self.min_total = 0.08
        self.balance_axis = "y"
        self.balance_sign = 1
        self.centroid_deadzone = 0.08
        # Centroid of each face when it is parallel to the camera.
        # The red blade is wider toward the axle, so its vertical center
        # sits above the middle of the box even at 0 degrees.
        self.neutral_x = {"red": 0.008778459441036057, "black": 0.0, "blue": 0.0}
        self.neutral_y = {"red": -0.11772479395178792, "black": 0.0, "blue": 0.0}
        self.samples = []

    def to_dict(self):
        return {
            "version": 1,
            "roi": {
                "x": self.roi["x"],
                "y": self.roi["y"],
                "w": self.roi["w"],
                "h": self.roi["h"],
            },
            "red": {
                "h_low_max": self.red_h_low_max,
                "h_high_min": self.red_h_high_min,
                "s_min": self.red_s_min,
                "v_min": self.red_v_min,
            },
            "blue": {
                "h_low": self.blue_h_low,
                "h_high": self.blue_h_high,
                "s_min": self.blue_s_min,
                "v_min": self.blue_v_min,
            },
            "black": {
                "s_max": self.black_s_max,
                "v_min": self.black_v_min,
                "v_max": self.black_v_max,
            },
            "scales": {
                "red": self.scales["red"],
                "black": self.scales["black"],
                "blue": self.scales["blue"],
            },
            "presence": self.presence,
            "min_total": self.min_total,
            "balance_axis": self.balance_axis,
            "balance_sign": self.balance_sign,
            "centroid_deadzone": self.centroid_deadzone,
            "balance_neutral_x": dict(self.neutral_x),
            "balance_neutral_y": dict(self.neutral_y),
            "ref_top": self.ref_top,
            "ref_bottom": self.ref_bottom,
            "ref_height": self.ref_height,
            "black_v_max": self.black_v_max,
            "canny_low": self.canny_low,
            "canny_high": self.canny_high,
            "keystone_deadzone": self.keystone_deadzone,
            "perspective_sign": self.perspective_sign,
            "samples": [dict(sample) for sample in self.samples],
        }

    @classmethod
    def from_dict(cls, data):
        cal = cls()
        roi = data.get("roi") or {}
        cal.roi = {
            "x": float(roi.get("x", cal.roi["x"])),
            "y": float(roi.get("y", cal.roi["y"])),
            "w": float(roi.get("w", cal.roi["w"])),
            "h": float(roi.get("h", cal.roi["h"])),
        }
        red = data.get("red") or {}
        cal.red_h_low_max = int(red.get("h_low_max", cal.red_h_low_max))
        cal.red_h_high_min = int(red.get("h_high_min", cal.red_h_high_min))
        cal.red_s_min = int(red.get("s_min", cal.red_s_min))
        cal.red_v_min = int(red.get("v_min", cal.red_v_min))
        blue = data.get("blue") or {}
        cal.blue_h_low = int(blue.get("h_low", cal.blue_h_low))
        cal.blue_h_high = int(blue.get("h_high", cal.blue_h_high))
        cal.blue_s_min = int(blue.get("s_min", cal.blue_s_min))
        cal.blue_v_min = int(blue.get("v_min", cal.blue_v_min))
        black = data.get("black") or {}
        cal.black_s_max = int(black.get("s_max", cal.black_s_max))
        cal.black_v_min = int(black.get("v_min", cal.black_v_min))
        cal.black_v_max = int(black.get("v_max", cal.black_v_max))
        scales = data.get("scales") or {}
        for color in COLORS:
            if color in scales:
                cal.scales[color] = float(scales[color])
        cal.presence = float(data.get("presence", cal.presence))
        cal.min_total = float(data.get("min_total", cal.min_total))
        axis = data.get("balance_axis", cal.balance_axis)
        cal.balance_axis = axis if axis in ("x", "y") else "y"
        cal.balance_sign = 1 if int(data.get("balance_sign", cal.balance_sign)) >= 0 else -1
        cal.centroid_deadzone = float(data.get("centroid_deadzone", cal.centroid_deadzone))
        cal._read_neutral(data.get("balance_neutral_x"), cal.neutral_x)
        cal._read_neutral(data.get("balance_neutral_y"), cal.neutral_y)
        cal.ref_top = float(data.get("ref_top", cal.ref_top))
        cal.ref_bottom = float(data.get("ref_bottom", cal.ref_bottom))
        cal.ref_height = float(data.get("ref_height", cal.ref_height))
        cal.black_v_max = int(data.get("black_v_max", cal.black_v_max))
        cal.canny_low = int(data.get("canny_low", cal.canny_low))
        cal.canny_high = int(data.get("canny_high", cal.canny_high))
        cal.keystone_deadzone = float(data.get("keystone_deadzone", cal.keystone_deadzone))
        cal.perspective_sign = 1 if int(data.get("perspective_sign", cal.perspective_sign)) >= 0 else -1
        cal.samples = []
        for sample in data.get("samples") or []:
            cal.samples.append({
                "angle": float(sample["angle"]),
                "geometric": float(sample["geometric"]),
                "red": float(sample["red"]),
                "black": float(sample["black"]),
                "blue": float(sample["blue"]),
                "balance_red": float(sample.get("balance_red", 0.0)),
                "balance_black": float(sample.get("balance_black", 0.0)),
                "balance_blue": float(sample.get("balance_blue", 0.0)),
                "faces": sample.get("faces") or [],
            })
        return cal

    @staticmethod
    def _read_neutral(raw, target):
        if not raw:
            return
        for color in COLORS:
            if color in raw:
                target[color] = float(raw[color])

    def active_neutral(self):
        return self.neutral_x if self.balance_axis == "x" else self.neutral_y


def repo_root():
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def vision_config_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), CONFIG_NAME)


def asset_config_path():
    return os.path.join(repo_root(), "TeamCode", "src", "main", "assets", CONFIG_NAME)


def load_calibration(path=None):
    path = path or vision_config_path()
    if not os.path.exists(path):
        return PaddleCalibration()
    with open(path, "r", encoding="utf-8") as handle:
        return PaddleCalibration.from_dict(json.load(handle))


def save_calibration(cal, path=None):
    """Write the laptop copy and the robot asset so they stay the same."""
    payload = json.dumps(cal.to_dict(), indent=2) + "\n"
    targets = [path] if path else [vision_config_path(), asset_config_path()]
    written = []
    for target in targets:
        folder = os.path.dirname(target)
        if folder and not os.path.isdir(folder):
            os.makedirs(folder)
        with open(target, "w", encoding="utf-8") as handle:
            handle.write(payload)
        written.append(target)
    return written


def roi_bounds(width, height, roi):
    x = int(round(roi["x"] * width))
    y = int(round(roi["y"] * height))
    w = int(round(roi["w"] * width))
    h = int(round(roi["h"] * height))
    if x < 0:
        x = 0
    if y < 0:
        y = 0
    if x >= width:
        x = width - 1
    if y >= height:
        y = height - 1
    if x + w > width:
        w = width - x
    if y + h > height:
        h = height - y
    if w < 1:
        w = 1
    if h < 1:
        h = 1
    return x, y, w, h


def classify_hsv(hue, saturation, value, cal):
    if ((hue <= cal.red_h_low_max or hue >= cal.red_h_high_min)
            and saturation >= cal.red_s_min and value >= cal.red_v_min):
        return "red"
    if (cal.blue_h_low <= hue <= cal.blue_h_high
            and saturation >= cal.blue_s_min and value >= cal.blue_v_min):
        return "blue"
    if cal.black_v_min <= value <= cal.black_v_max and saturation <= cal.black_s_max:
        return "black"
    return None


def _empty_view(bounds):
    zero = {color: 0.0 for color in COLORS}
    return PaddleView(zero, dict(zero), {color: 0 for color in COLORS}, 0, bounds)


def _masks(hsv, cal):
    hue = hsv[:, :, 0]
    saturation = hsv[:, :, 1]
    value = hsv[:, :, 2]
    red = (((hue <= cal.red_h_low_max) | (hue >= cal.red_h_high_min))
           & (saturation >= cal.red_s_min) & (value >= cal.red_v_min))
    blue = ((hue >= cal.blue_h_low) & (hue <= cal.blue_h_high)
            & (saturation >= cal.blue_s_min) & (value >= cal.blue_v_min)
            & ~red)
    black = ((value >= cal.black_v_min) & (value <= cal.black_v_max)
             & (saturation <= cal.black_s_max) & ~red & ~blue)
    return red, black, blue


def _balance(mask, axis, roi_w, roi_h):
    count = int(mask.sum())
    if count == 0:
        return 0.0, 0
    ys, xs = np.nonzero(mask)
    if axis == "x":
        center = (float(xs.mean()) + 0.5) / float(roi_w) * 2.0 - 1.0
    else:
        center = (float(ys.mean()) + 0.5) / float(roi_h) * 2.0 - 1.0
    return center, count


def _order_corners(pts):
    """Top-left, top-right, bottom-right, bottom-left."""
    ordered = pts.astype(np.float64)
    by_y = np.argsort(ordered[:, 1])
    top = ordered[by_y[:2]]
    bottom = ordered[by_y[2:]]
    top = top[np.argsort(top[:, 0])]
    bottom = bottom[np.argsort(bottom[:, 0])]
    return np.stack([top[0], top[1], bottom[1], bottom[0]])


def _quad_lengths(quad):
    def dist(a, b):
        return float(np.hypot(a[0] - b[0], a[1] - b[1]))
    top = dist(quad[0], quad[1])
    bottom = dist(quad[3], quad[2])
    height = 0.5 * (dist(quad[0], quad[3]) + dist(quad[1], quad[2]))
    return top, bottom, height


def _fit_quad(mask, min_area):
    closed = cv2.morphologyEx(mask.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    closed = cv2.morphologyEx(closed, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _hierarchy = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for contour in contours:
        area = float(cv2.contourArea(contour))
        if area < min_area:
            continue
        hull = cv2.convexHull(contour)
        peri = cv2.arcLength(hull, True)
        chosen = None
        for scale in np.linspace(0.015, 0.10, 18):
            approx = cv2.approxPolyDP(hull, float(scale) * peri, True)
            if len(approx) == 4 and cv2.isContourConvex(approx):
                chosen = approx.reshape(4, 2).astype(np.float64)
                break
        if chosen is None:
            continue
        quad = _order_corners(chosen)
        top, bottom, height = _quad_lengths(quad)
        if min(top, bottom, height) < 28.0:
            continue
        if best is None or area > best["area"]:
            best = {
                "area": area,
                "top": top,
                "bottom": bottom,
                "height": height,
                "quad": quad,
            }
    return best


def _axle_row(hsv, x0, x1):
    """Bright, low-saturation bar the paddle turns on. Blue tape is saturated."""
    value = hsv[:, x0:x1, 2].astype(np.float64)
    saturation = hsv[:, x0:x1, 1].astype(np.float64)
    score = value.mean(axis=1)
    score[saturation.mean(axis=1) > 90.0] *= 0.15
    limit = max(1, int(0.55 * hsv.shape[0]))
    return int(np.argmax(score[:limit]))


def _hole_mask(hsv):
    value = hsv[:, :, 2]
    saturation = hsv[:, :, 1]
    bright = ((value >= 165) & (saturation < 80)).astype(np.uint8) * 255
    contours, _hierarchy = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    holes = np.zeros(value.shape, np.uint8)
    for contour in contours:
        area = cv2.contourArea(contour)
        peri = cv2.arcLength(contour, True)
        if area < 6 or area > 140 or peri <= 0:
            continue
        circularity = 4.0 * math.pi * area / (peri * peri)
        if circularity < 0.4:
            continue
        cv2.drawContours(holes, [contour], -1, 255, -1)
    return holes


def _floor_row(hole_density, axle_y, x0, x1):
    """First row where the center of the view becomes a field of round holes."""
    height = hole_density.shape[0]
    span = max(1, x1 - x0)
    cx0 = x0 + int(0.28 * span)
    cx1 = x0 + int(0.72 * span)
    floor_y = min(height - 2, axle_y + 190)
    for y in range(axle_y + 55, min(height - 2, axle_y + 210)):
        if float(hole_density[y, cx0:cx1].mean()) > 4.0:
            return max(axle_y + 70, y - 8)
    return floor_y


def _clipped(quad, width, height, margin=2):
    """A corner on the image border is the frame, not the face."""
    if quad is None:
        return False
    return bool(
        np.any(quad[:, 0] <= margin)
        or np.any(quad[:, 0] >= width - 1 - margin)
        or np.any(quad[:, 1] <= margin)
        or np.any(quad[:, 1] >= height - 1 - margin)
    )


def _edge_supported(edges, quad):
    outline = np.zeros(edges.shape, np.uint8)
    cv2.polylines(outline, [quad.astype(np.int32)], True, 255, 3)
    border = int((outline > 0).sum())
    if border < 10:
        return False
    near = cv2.dilate(edges, np.ones((3, 3), np.uint8))
    return float(((near > 0) & (outline > 0)).sum()) / float(border) >= 0.22


def _black_quad(value, red, blue, hole_density, edges, y0, y1, x0, x1, cal):
    """Dark panel between the axle and the hole field, gated by its upper edges."""
    height, width = value.shape
    cx = (x0 + x1) // 2

    def walk(row, x, step):
        gaps = 0
        last = x
        while 0 < x < width - 1:
            if row[x] < cal.black_v_max + 25:
                gaps = 0
                last = x
            else:
                gaps += 1
                if gaps > 10:
                    return last
            x += step
        return last

    lefts = []
    rights = []
    for y in range(y0 + 4, min(y1, y0 + 55)):
        left = walk(value[y], cx, -1)
        right = walk(value[y], cx, 1)
        if 90 < right - left < int(0.55 * width):
            lefts.append(left)
            rights.append(right)
    if len(lefts) < 8:
        return None
    origin_left = int(np.median(lefts))
    origin_right = int(np.median(rights))
    gate_width = origin_right - origin_left
    if gate_width < 40:
        return None
    # Follow the outer edge downward. A highlight on the tape is still inside
    # the gate, so it does not pull the edge inward. The edge may not wander
    # out into the dark floor past the gate found under the axle.
    tape_thr = cal.black_v_max + 25
    highlight_thr = min(145, cal.black_v_max + 100)

    def on_tape(y, x):
        if x <= 0 or x >= width - 1:
            return False
        pixel = int(value[y, x])
        if pixel < tape_thr:
            return True
        return pixel < highlight_thr and origin_left < x < origin_right

    def border(y, previous, step, origin):
        x = int(previous)
        for _ in range(16):
            nxt = x + step
            outside = (step < 0 and nxt < origin - 14) or (step > 0 and nxt > origin + 14)
            if outside or not on_tape(y, nxt):
                break
            x = nxt
        for _ in range(60):
            if on_tape(y, x):
                break
            x -= step
        return x

    sample_y = []
    sample_l = []
    sample_r = []
    left = origin_left
    right = origin_right
    for y in range(y0 + 2, y1):
        core = value[y, origin_left + gate_width // 3:origin_right - gate_width // 3]
        if core.size and y > y0 + 40 and float(np.median(core)) > cal.black_v_max + 40:
            break
        left = border(y, left, -1, origin_left)
        right = border(y, right, 1, origin_right)
        span = right - left
        if span < 0.55 * gate_width or span > 1.35 * gate_width:
            continue
        sample_y.append(y)
        sample_l.append(left)
        sample_r.append(right)
    if len(sample_y) < 16:
        return None
    band = max(4, len(sample_y) // 5)
    top_y = float(sample_y[0])
    bot_y = float(sample_y[-1])
    left_top = float(np.median(sample_l[:band]))
    right_top = float(np.median(sample_r[:band]))
    left_bot = float(np.median(sample_l[-band:]))
    right_bot = float(np.median(sample_r[-band:]))
    if bot_y - top_y < 40 or min(right_top - left_top, right_bot - left_bot) < 40:
        return None
    quad = np.array(
        [[left_top, top_y], [right_top, top_y], [right_bot, bot_y], [left_bot, bot_y]],
        np.float64,
    )
    top, bottom, height_px = _quad_lengths(quad)
    if max(top, bottom) > width * 0.62 or height_px < 40:
        return None
    if not _edge_supported(edges, quad):
        return None
    return {
        "area": float(cv2.contourArea(quad.astype(np.float32))),
        "top": top,
        "bottom": bottom,
        "height": height_px,
        "quad": quad,
        "color": "black",
        "above": False,
    }


def measure(frame, cal):
    """Find each visible face over the wide window and measure its quadrilateral.

    Red and blue are color. Black is the dark panel below or above the axle,
    kept only when its border is an edge and it is not the perforated plate.
    """
    height, width = frame.shape[:2]
    x0, y0, roi_w, roi_h = roi_bounds(width, height, cal.roi)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    hue, saturation, value = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    red = ((hue <= cal.red_h_low_max) | (hue >= cal.red_h_high_min)) & (saturation >= cal.red_s_min) & (value >= cal.red_v_min)
    blue = (hue >= cal.blue_h_low) & (hue <= cal.blue_h_high) & (saturation >= cal.blue_s_min) & (value >= cal.blue_v_min)
    axle_y = _axle_row(hsv, x0, min(width, x0 + roi_w))
    holes = _hole_mask(hsv)
    hole_density = cv2.boxFilter(holes.astype(np.float32), -1, (15, 15))
    floor_y = _floor_row(hole_density, axle_y, x0, min(width, x0 + roi_w))
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    edges = cv2.Canny(gray, cal.canny_low, cal.canny_high)
    search_x = np.zeros((height, width), bool)
    search_x[:, x0:x0 + roi_w] = True
    bands = (
        ("up", max(0, axle_y - 155), max(0, axle_y - 4)),
        ("down", min(height - 1, axle_y + 6), min(height - 1, floor_y)),
    )
    found = []
    for _name, y_start, y_end in bands:
        if y_end - y_start < 20:
            continue
        band = np.zeros((height, width), bool)
        band[y_start:y_end, :] = True
        band &= search_x
        for color, mask, minimum in (("red", red, 4500), ("blue", blue, 3500)):
            hit = _fit_quad(mask & band, minimum)
            if hit is None or max(hit["top"], hit["bottom"]) > width * 0.62:
                continue
            if not _edge_supported(edges, hit["quad"]):
                continue
            hit["color"] = color
            hit["above"] = _name == "up"
            hit["clipped"] = _clipped(hit["quad"], width, height)
            found.append(hit)
        if _name == "down":
            hit = _black_quad(value, red, blue, hole_density, edges, y_start, y_end, x0, x0 + roi_w, cal)
            if hit is not None:
                hit["clipped"] = _clipped(hit["quad"], width, height)
                found.append(hit)
    color_area = max([face["area"] for face in found if face["color"] != "black"] or [0.0])
    faces = []
    for face in found:
        if face["color"] == "black" and color_area > 0 and face["area"] < 0.55 * color_area:
            continue
        faces.append(face)
    # One quad per color: keep the larger one.
    kept = {}
    for face in faces:
        previous = kept.get(face["color"])
        if previous is None or face["area"] > previous["area"]:
            kept[face["color"]] = face
    faces = [kept[color] for color in COLORS if color in kept]
    counts = {color: 0 for color in COLORS}
    for face in faces:
        counts[face["color"]] = int(face["area"])
    roi_pixels = max(1, roi_w * roi_h)
    fractions = {color: counts[color] / float(roi_pixels) for color in COLORS}
    balances = {color: 0.0 for color in COLORS}
    view = PaddleView(fractions, balances, counts, roi_pixels, (x0, y0, roi_w, roi_h), faces, axle_y, floor_y)
    view.edges = edges
    return view


def view_from_fractions(red, black, blue, balance_red=0.0, balance_black=0.0, balance_blue=0.0):
    fractions = {"red": red, "black": black, "blue": blue}
    balances = {"red": balance_red, "black": balance_black, "blue": balance_blue}
    counts = {color: 0 for color in COLORS}
    return PaddleView(fractions, balances, counts, 0, (0, 0, 0, 0))


def _covered(view, cal):
    covered = {}
    for color in COLORS:
        scale = cal.scales[color]
        if scale <= 1e-9:
            covered[color] = 0.0
        else:
            covered[color] = view.fractions[color] / scale
    return covered


def perspective_delta(top, bottom, height, ref_top, ref_bottom, ref_height, deadzone, sign):
    """Signed degrees away from this face being parallel to the camera.

    The face-on outline is wider at the top. Turning the face changes that
    taper (the keystone) and shortens the height. Keystone picks the side.
    A short face with no clear taper stays on the parallel angle at low
    confidence, which the caller reads from the returned magnitude.
    """
    if min(top, bottom, height, ref_top, ref_bottom, ref_height) <= 1.0:
        return 0.0, 0.0
    ref_ratio = ref_top / ref_bottom
    keystone = (top / bottom) / ref_ratio
    ref_width = 0.5 * (ref_top + ref_bottom)
    obs_width = 0.5 * (top + bottom)
    width_scale = obs_width / ref_width if ref_width > 1.0 else 1.0
    squeeze = (height / ref_height) / max(width_scale, 0.25)
    if squeeze < 0.0:
        squeeze = 0.0
    if squeeze > 1.0:
        squeeze = 1.0
    magnitude = math.degrees(math.acos(squeeze))
    tilt = keystone - 1.0
    if abs(tilt) < deadzone:
        direction = 0.0
    else:
        direction = 1.0 if tilt > 0.0 else -1.0
    return sign * direction * magnitude, magnitude


def _circular_mean(weighted):
    sx = 0.0
    sy = 0.0
    for angle, weight in weighted:
        radians = math.radians(angle)
        sx += weight * math.cos(radians)
        sy += weight * math.sin(radians)
    if abs(sx) < 1e-9 and abs(sy) < 1e-9:
        return None
    return wrap360(math.degrees(math.atan2(sy, sx)))


def corrected_angle(geometric, samples):
    if geometric is None or len(samples) < 3:
        return geometric, False
    points = []
    for sample in samples:
        geo = sample.get("geometric")
        if geo is None or (isinstance(geo, float) and math.isnan(geo)):
            continue
        points.append((float(geo), wrap_signed(float(sample["angle"]) - float(geo))))
    if len(points) < 3:
        return geometric, False
    points.sort(key=lambda item: item[0])
    extended = (
        [(geo - 360.0, err) for geo, err in points]
        + points
        + [(geo + 360.0, err) for geo, err in points]
    )
    for index in range(len(extended) - 1):
        start, err0 = extended[index]
        end, err1 = extended[index + 1]
        if start <= geometric <= end:
            span = end - start
            if span > 180.0:
                continue
            if span < 1e-6:
                error = err0
            else:
                error = err0 + ((geometric - start) / span) * wrap_signed(err1 - err0)
            return wrap360(geometric + error), True
    return geometric, False


def _invalid(covered):
    return PaddleEstimate(float("nan"), 0.0, float("nan"), False, covered, ())


def _steer(color, other):
    """Which way `color` turns to face `other`. Positive follows red, black, blue."""
    index = COLORS.index(color)
    if other == COLORS[(index + 1) % 3]:
        return 1.0
    if other == COLORS[(index - 1) % 3]:
        return -1.0
    return 0.0


def estimate_view(view, cal, correct=True):
    covered = _covered(view, cal)
    if not view.faces:
        return _invalid(covered)
    present = [face["color"] for face in view.faces]
    for face in view.faces:
        top = face["top"]
        bottom = face["bottom"]
        # Above the axle the root of the blade is the lower edge of the quad.
        if face.get("above"):
            top, bottom = bottom, top
        delta, magnitude = perspective_delta(
            top, bottom, face["height"],
            cal.ref_top, cal.ref_bottom, cal.ref_height,
            cal.keystone_deadzone, cal.perspective_sign,
        )
        face["delta"] = delta
        face["magnitude"] = magnitude
    # A face cut by the image border has no far edge, so its keystone is not
    # an angle. It still says which color is on the other side of the axle.
    voters = [face for face in view.faces if not face.get("clipped")]
    if not voters:
        voters = list(view.faces)
    weighted = []
    magnitudes = []
    for face in voters:
        others = [color for color in present if color != face["color"]]
        delta = face["delta"]
        if len(set(others)) == 1 and others:
            delta = _steer(face["color"], others[0]) * face["magnitude"]
            face["delta"] = delta
        magnitudes.append(face["magnitude"])
        weight = face["area"] * (0.35 + 0.65 * max(0.0, 1.0 - face["magnitude"] / 80.0))
        if face["magnitude"] > 18.0 and abs(delta) < 1.0:
            weight *= 0.35
        weighted.append((wrap360(CENTERS[face["color"]] + delta), weight))
    geometric = _circular_mean(weighted)
    if geometric is None:
        return _invalid(covered)
    spread = 0.0
    if len(weighted) > 1:
        offsets = [abs(wrap_signed(angle - geometric)) for angle, _weight in weighted]
        spread = max(offsets)
    confidence = 1.0 - min(spread, 90.0) / 120.0
    if max(magnitudes) > 50.0 and min(magnitudes) > 35.0:
        confidence *= 0.7
    corrected = False
    angle = geometric
    if correct:
        angle, corrected = corrected_angle(geometric, cal.samples)
    if confidence < 0.0:
        confidence = 0.0
    if confidence > 1.0:
        confidence = 1.0
    return PaddleEstimate(angle, confidence, geometric, corrected, covered, tuple(present))


def estimate(frame, cal, correct=True):
    return estimate_view(measure(frame, cal), cal, correct=correct)


def record_sample(cal, view, labeled_deg):
    """Store a labeled pose. A face-on lock also becomes the perspective reference."""
    labeled = wrap360(labeled_deg)
    previous_ref = (cal.ref_top, cal.ref_bottom, cal.ref_height)
    for color, center in CENTERS.items():
        if abs(wrap_signed(labeled - center)) > 15.0:
            continue
        for face in view.faces:
            if face["color"] == color and face["area"] > 4000:
                cal.ref_top = face["top"]
                cal.ref_bottom = face["bottom"]
                cal.ref_height = face["height"]
    geometric = estimate_view(view, cal, correct=False)
    if not geometric.valid:
        cal.ref_top, cal.ref_bottom, cal.ref_height = previous_ref
        return None
    sample = {
        "angle": labeled,
        "geometric": geometric.geometric_deg,
        "red": view.fractions["red"],
        "black": view.fractions["black"],
        "blue": view.fractions["blue"],
        "balance_red": view.balances["red"],
        "balance_black": view.balances["black"],
        "balance_blue": view.balances["blue"],
        "faces": [
            {
                "color": face["color"],
                "top": face["top"],
                "bottom": face["bottom"],
                "height": face["height"],
                "area": face["area"],
            }
            for face in view.faces
        ],
    }
    cal.samples = [
        existing for existing in cal.samples
        if abs(wrap_signed(existing["angle"] - labeled)) > 0.5
    ]
    cal.samples.append(sample)
    cal.samples.sort(key=lambda item: item["angle"])
    return geometric


def view_from_faces(faces):
    """Build a view from quadrilateral measurements. Used by tests and replay."""
    fractions = {color: 0.0 for color in COLORS}
    counts = {color: 0 for color in COLORS}
    stored = []
    for face in faces:
        stored.append({
            "color": face["color"],
            "top": float(face["top"]),
            "bottom": float(face["bottom"]),
            "height": float(face["height"]),
            "area": float(face.get("area", 10000.0)),
            "above": bool(face.get("above", False)),
            "clipped": bool(face.get("clipped", False)),
            "quad": None,
        })
        counts[face["color"]] = int(stored[-1]["area"])
        fractions[face["color"]] = stored[-1]["area"]
    balances = {color: 0.0 for color in COLORS}
    return PaddleView(fractions, balances, counts, 1, (0, 0, 0, 0), stored)


def replay_errors(cal):
    """Absolute error at each stored pose after the correction is applied."""
    errors = []
    for sample in cal.samples:
        view = view_from_faces(sample.get("faces") or [])
        estimate = estimate_view(view, cal, correct=True)
        if not estimate.valid:
            errors.append(180.0)
        else:
            errors.append(abs(wrap_signed(estimate.angle_deg - sample["angle"])))
    return errors


def label_roi(frame, cal):
    """Per-pixel labels in the ROI: 0 none, 1 red, 2 black, 3 blue."""
    height, width = frame.shape[:2]
    x0, y0, roi_w, roi_h = roi_bounds(width, height, cal.roi)
    crop = frame[y0:y0 + roi_h, x0:x0 + roi_w]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    red, black, blue = _masks(hsv, cal)
    labels = np.zeros((roi_h, roi_w), np.uint8)
    labels[red] = 1
    labels[black] = 2
    labels[blue] = 3
    return labels, (x0, y0, roi_w, roi_h)


def draw_overlay(frame, view, estimate, cal, status):
    vis = frame.copy()
    x0, y0, roi_w, roi_h = view.bounds
    edges = getattr(view, "edges", None)
    if edges is not None and roi_w > 0:
        band = edges[y0:y0 + roi_h, x0:x0 + roi_w]
        vis[y0:y0 + roi_h, x0:x0 + roi_w][band > 0] = (0, 180, 0)
    if roi_w > 0 and roi_h > 0:
        cv2.rectangle(vis, (x0, y0), (x0 + roi_w - 1, y0 + roi_h - 1), (0, 255, 0), 1)
    if view.axle_y > 0:
        cv2.line(vis, (x0, view.axle_y), (x0 + roi_w, view.axle_y), (0, 255, 255), 1)
    colors = {"red": (0, 0, 255), "black": (255, 255, 255), "blue": (255, 80, 0)}
    detail = []
    for face in view.faces:
        quad = face.get("quad")
        if quad is not None:
            cv2.polylines(vis, [quad.astype(np.int32)], True, colors[face["color"]], 2)
        if face.get("clipped"):
            detail.append("{0} edge".format(face["color"]))
        else:
            detail.append("{0} {1:+.0f}".format(face["color"], face.get("delta", 0.0)))
    panel = np.zeros((128, vis.shape[1], 3), np.uint8)
    lines = []
    if estimate.valid:
        lines.append("angle {0:6.1f} deg   conf {1:.2f}   {2}".format(
            estimate.angle_deg,
            estimate.confidence,
            "corrected" if estimate.corrected else "perspective",
        ))
    else:
        lines.append("angle ------        no paddle face in the wide window")
    lines.append("faces {0}   samples {1}".format(
        "  ".join(detail) if detail else "none",
        len(cal.samples),
    ))
    lines.append("sign {0:+d}   {1}".format(cal.perspective_sign, status or ""))
    lines.append("1-6 lock 0/60/120/180/240/300   f flip perspective   w save")
    y = 22
    for line in lines:
        cv2.putText(panel, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 240), 1, cv2.LINE_AA)
        y += 28
    return np.vstack([vis, panel])
