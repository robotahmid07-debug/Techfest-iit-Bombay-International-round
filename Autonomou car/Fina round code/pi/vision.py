"""
vision.py (v2) - classical-CV + optional ONNX/YOLO perception for the UAMC car.

Everything runs on the Pi 5 CPU. Nothing here commands the car.

What it produces (per frame):
  LaneResult      metric centre-line (pts_m), signed curvature, offset, heading, confidence
  LightResult     traffic-light colour, estimated distance, bbox (round-blob verified)
  SignResult      the closest *stable* sign + the list of all stable signs (9 classes)
  CrosswalkResult painted zebra stripes ahead
  BlobResult      obstacle ON THE ROAD found by road segmentation (advisory; sonar is the authority)

Pipeline notes
  Lane      : ROI -> bird's-eye warp -> top-hat (thin bright lines, lighting robust) AND white gate
              -> gated by the segmented road area (kills clutter off the mat)
              -> histogram bases picked NEAR the expected lane-line positions (ignores the
                 opposite lane) -> sliding windows with drift prediction (follows tight curves)
              -> quadratic fit per line -> centre-line (missing/odd line is synthesised from the
                 other using the self-calibrating lane width) -> metric path in the vehicle frame.
  Segment   : road = low-saturation pixels near the median brightness of the mat. Used to gate the
              lane mask and to find obstacles on the road. It does not steer the car.
  Signs     : colour gate (red/blue/yellow/green) -> contour -> shape checks (convex, square-ish,
              size) -> symbol extracted from INSIDE the silhouette -> matched against templates
              (built from pi/signs/*.png if you provide real crops, else built-in drawings).
              Optional YOLOv8-ONNX backend (pi/models/signs.onnx). N-of-M voting before a sign is
              reported, distance from apparent size (sign face is 6 cm).
  Lights    : colour blob that is ROUND, filled and has a bright emissive core, never inside a sign
              box (so a red stop sign cannot be taken for a red light). Distance from 4.5 cm lamp.
"""

from __future__ import annotations

import math
import os
import glob
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

try:
    from calibration import BoardCalibrator, CalibResult
except Exception:                                      # calibration is optional
    BoardCalibrator = None
    CalibResult = None


SIGN_KINDS = ("stop", "parking", "priority", "crosswalk", "highway_entry",
              "highway_exit", "roundabout", "oneway", "noentry")
COLORS = ("red", "blue", "yellow", "green")

# expected silhouette fill (contour area / bbox area) per kind: square 1.0, circle .785,
# octagon .83, diamond .5
KIND_FILL = {"stop": 0.83, "noentry": 0.785, "priority": 0.50, "parking": 1.0,
             "crosswalk": 1.0, "oneway": 1.0, "roundabout": 0.785,
             "highway_entry": 1.0, "highway_exit": 1.0, "highway_toggle": 1.0}
# colour group assumed for the built-in drawings (overridden by real template crops)
KIND_COLOR = {"stop": "red", "noentry": "red", "priority": "yellow", "parking": "blue",
              "crosswalk": "blue", "oneway": "blue", "roundabout": "blue",
              "highway_entry": "green", "highway_exit": "green", "highway_toggle": "green"}
DEFAULT_TEMPLATE_KINDS = ("stop", "noentry", "parking", "crosswalk", "oneway", "roundabout")
ROTATABLE = ("oneway",)
TSZ = 24


# --------------------------------------------------------------------------- #
# Result types
# --------------------------------------------------------------------------- #
@dataclass
class LaneResult:
    found: bool = False
    offset: float = 0.0              # normalised cross-track (+ = lane centre is to the right)
    heading: float = 0.0             # rad, + = path veers right ahead
    curvature: float = 0.0           # 0..1 (|curv| / curv_ref)
    curve_signed: float = 0.0        # 1/m, + = bending right
    curv_max: float = 0.0            # 1/m, max |curvature| along the visible path
    width_ratio: float = 1.0
    confidence: float = 0.0
    used_gap_bridge: bool = False
    source: str = "none"             # lines | memory | none
    pts_m: Optional[np.ndarray] = None   # (n,2): x right [m], y forward [m] from the camera


@dataclass
class LightResult:
    color: str = "none"              # red | yellow | green | none (voted)
    confidence: float = 0.0
    dist_m: Optional[float] = None
    bbox: Optional[Tuple[int, int, int, int]] = None


@dataclass
class SignDet:
    kind: str
    conf: float
    bbox: Tuple[int, int, int, int]
    area: float
    dist_m: float


@dataclass
class SignResult:
    kind: str = "none"               # closest stable sign (or "none")
    area: float = 0.0
    conf: float = 0.0
    dist_m: Optional[float] = None
    bbox: Optional[Tuple[int, int, int, int]] = None
    all: List[SignDet] = field(default_factory=list)   # every stable sign this frame
    raw: List[SignDet] = field(default_factory=list)   # un-voted detections (debug)


@dataclass
class CrosswalkResult:
    present: bool = False
    stripes: int = 0
    dist_m: Optional[float] = None       # BEV-bottom -> nearest stripe edge
    stopline: bool = False               # single thick bar across the lane (stop line / start line)
    stopline_m: Optional[float] = None


@dataclass
class BlobResult:
    present: bool = False
    sector: str = "none"             # L | C | R | none
    area: float = 0.0                # fraction of the corridor
    near: bool = False
    dist_m: Optional[float] = None


# --------------------------------------------------------------------------- #
# small helpers
# --------------------------------------------------------------------------- #
def _odd(n: float) -> int:
    n = int(round(n))
    return n if n % 2 == 1 else n + 1


class Vote:
    """N-of-M voting on string labels; holds the last accepted state."""

    def __init__(self, m: int, k: int, default: str = "none"):
        self.m, self.k = max(1, int(m)), max(1, int(k))
        self.buf: deque = deque(maxlen=self.m)
        self.state = default
        self.default = default

    def update(self, label: str) -> str:
        self.buf.append(label)
        counts: Dict[str, int] = {}
        for l in self.buf:
            counts[l] = counts.get(l, 0) + 1
        best, cnt = max(counts.items(), key=lambda kv: kv[1])
        if cnt >= self.k:
            self.state = best
        return self.state

    def reset(self):
        self.buf.clear()
        self.state = self.default


class Debouncer:
    """Require N consecutive identical readings (kept for compatibility)."""

    def __init__(self, n: int):
        self.n = max(1, int(n))
        self.buf: deque = deque(maxlen=self.n)
        self.state = None

    def update(self, value):
        self.buf.append(value)
        if len(self.buf) == self.n and len(set(self.buf)) == 1:
            self.state = self.buf[0]
        return self.state


def _poly_fit(pts: List[Tuple[float, float]]) -> Optional[np.ndarray]:
    n = len(pts)
    if n < 3:
        return None
    ys = np.array([p[1] for p in pts], np.float64)
    xs = np.array([p[0] for p in pts], np.float64)
    try:
        if n >= 5:
            return np.polyfit(ys, xs, 2)
        k = np.polyfit(ys, xs, 1)
        return np.array([0.0, k[0], k[1]])
    except Exception:
        return None


def _iou(a, b) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x1, y1 = max(ax, bx), max(ay, by)
    x2, y2 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


# --------------------------------------------------------------------------- #
# Road segmentation (low saturation, near the median brightness of the mat)
# --------------------------------------------------------------------------- #
class RoadSegmenter:
    def __init__(self, cfg: dict):
        self.sc = cfg["segmentation"]
        self._k3 = np.ones((3, 3), np.uint8)
        k = _odd(self.sc["close_k"])
        self._kc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))

    def segment(self, hsv: np.ndarray) -> Tuple[np.ndarray, float]:
        sc = self.sc
        H, W = hsv.shape[:2]
        v = hsv[:, :, 2]
        s = hsv[:, :, 1]
        med = float(np.median(v[H // 3:, W // 4: 3 * W // 4]))
        road = ((s < sc["s_max"]) &
                (np.abs(v.astype(np.int16) - med) <= sc["v_band"])).astype(np.uint8) * 255
        road = cv2.morphologyEx(road, cv2.MORPH_OPEN, self._k3)
        closed = cv2.morphologyEx(road, cv2.MORPH_CLOSE, self._kc)   # lines are filled in
        frac = float(closed.mean()) / 255.0
        return closed, frac


# --------------------------------------------------------------------------- #
# Lane detector (bird's-eye)
# --------------------------------------------------------------------------- #
class LaneDetector:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        lc = self.lc = cfg["lane"]
        self.w_exp = float(lc["lane_width_px"])         # self-calibrating (highway is wider)
        self.mpp = float(lc["lane_width_m"]) / float(lc["lane_width_px"])   # metres per BEV pixel
        k = _odd(lc["tophat_k"])
        self._k_th = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        self._k3 = np.ones((3, 3), np.uint8)
        self._k5 = np.ones((5, 5), np.uint8)
        self.base_l: Optional[int] = None
        self.base_r: Optional[int] = None
        self._gap = 0
        self._last: Optional[LaneResult] = None
        self._cx_prev: Optional[np.ndarray] = None
        self.last_mask: Optional[np.ndarray] = None
        self.shift_px = 0.0          # navigator's lateral offset (px): keeps lane-line identity during a pass

    def reset(self):
        """Forget tracking state (after a new calibration / restart)."""
        self.w_exp = float(self.lc["lane_width_px"])
        self.base_l = self.base_r = None
        self._last = None
        self._cx_prev = None
        self._gap = 0

    # ---- masks ---------------------------------------------------------- #
    def white_mask(self, hsv: np.ndarray) -> np.ndarray:
        lc = self.lc
        H = hsv.shape[0]
        med = float(np.median(hsv[H // 3:, :, 2]))
        vmin = int(np.clip(med + lc["white_over_med"], 80, lc["white_v_min"]))
        return cv2.inRange(hsv, (0, 0, vmin), (179, int(lc["white_s_max"]), 255))

    def _suppress_checker(self, mask: np.ndarray, cx: float, w: float) -> np.ndarray:
        """Start-area chessboard: rows with many white runs across the lane are blanked INSIDE the
        lane (the two lane lines at the edges are kept), so squares are never tracked as lines."""
        lc = self.lc
        H, W = mask.shape
        x0, x1 = int(max(0, cx - 0.56 * w)), int(min(W, cx + 0.56 * w))
        band = (mask[:, x0:x1] > 0).astype(np.int8)
        runs = np.sum((band[:, 1:] == 1) & (band[:, :-1] == 0), axis=1) + band[:, 0]
        flag = (runs >= lc["checker_runs"]).astype(np.uint8)
        if not flag.any():
            return mask
        flag = cv2.dilate(flag.reshape(-1, 1), np.ones((7, 1), np.uint8)).ravel() > 0
        ix0, ix1 = int(max(0, cx - 0.455 * w)), int(min(W, cx + 0.455 * w))
        out = mask.copy()
        out[flag, ix0:ix1] = 0
        return out

    def line_mask(self, hsv: np.ndarray) -> np.ndarray:
        lc = self.lc
        v = cv2.GaussianBlur(hsv[:, :, 2], (3, 3), 0)
        th = cv2.morphologyEx(v, cv2.MORPH_TOPHAT, self._k_th)
        _, bright = cv2.threshold(th, lc["tophat_thr"], 255, cv2.THRESH_BINARY)
        if lc["use_white_gate"]:
            mask = cv2.bitwise_and(bright, self.white_mask(hsv))
        else:
            mask = bright
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._k3)

    # ---- helpers -------------------------------------------------------- #
    def _pick(self, hist: np.ndarray, exp_x: float, radius: float,
              prev: Optional[int]) -> Optional[int]:
        lc = self.lc
        W = len(hist)
        if prev is not None:                                   # warm start
            a, b = max(0, prev - lc["window_margin_px"]), min(W, prev + lc["window_margin_px"])
            if b > a and hist[a:b].max() >= lc["hist_min"]:
                return a + int(np.argmax(hist[a:b]))
        lo, hi = int(max(0, exp_x - radius)), int(min(W, exp_x + radius))
        seg = hist[lo:hi]
        if seg.size == 0 or seg.max() < lc["hist_min"]:
            return None
        xs = np.arange(lo, hi)
        wgt = 1.0 - 0.5 * np.abs(xs - exp_x) / max(1.0, radius)   # prefer the expected spot
        return lo + int(np.argmax(seg * wgt))

    def _track(self, b01: np.ndarray, base: int) -> List[Tuple[float, float]]:
        lc = self.lc
        H, W = b01.shape
        win_h = max(1, H // lc["n_windows"])
        x, dx, last = float(base), 0.0, None
        pts: List[Tuple[float, float]] = []
        for i in range(lc["n_windows"]):
            y1, y0 = H - i * win_h, H - (i + 1) * win_h
            if y0 < 0:
                break
            xc = int(np.clip(x, 0, W - 1))
            lo, hi = max(0, xc - lc["window_margin_px"]), min(W, xc + lc["window_margin_px"])
            ys, xs = np.nonzero(b01[y0:y1, lo:hi])
            if xs.size >= lc["min_pixels_recenter"]:
                nx = float(xs.mean()) + lo
                if last is not None:
                    dx = 0.6 * dx + 0.4 * (nx - last)          # drift prediction follows curves
                last = nx
                x = nx + dx
                pts.append((nx, (y0 + y1) / 2.0))
            else:
                x += dx
        return pts

    # ---- main ----------------------------------------------------------- #
    def detect(self, hsv: np.ndarray, road_closed: Optional[np.ndarray],
               road_frac: float) -> LaneResult:
        lc = self.lc
        H, W = hsv.shape[:2]
        mask = self.line_mask(hsv)
        if road_closed is not None and road_frac >= lc["seg_min_frac"]:
            mask = cv2.bitwise_and(mask, cv2.dilate(road_closed, self._k5))
        if lc["suppress_checker"]:
            mask = self._suppress_checker(mask, W / 2.0 + lc["cam_center_offset_px"] - self.shift_px, self.w_exp)
        self.last_mask = mask
        b01 = mask > 0

        col = b01[2 * H // 3:, :].sum(axis=0).astype(np.float32)
        hist = np.convolve(col, np.ones(7, np.float32), mode="same")
        cam_x = W / 2.0 + lc["cam_center_offset_px"]
        exp_x = cam_x - self.shift_px           # where OUR lane's centre is in the image
        w = self.w_exp
        bl = self._pick(hist, exp_x - w / 2.0, 0.62 * w, self.base_l)
        br = self._pick(hist, exp_x + w / 2.0, 0.62 * w, self.base_r)
        if bl is not None and br is not None and abs(bl - br) < 0.35 * w:
            p = bl if hist[bl] >= hist[br] else br              # one line seen by both searches
            bl, br = (p, None) if p < exp_x else (None, p)
        self.base_l, self.base_r = bl, br

        pts_l = self._track(b01, bl) if bl is not None else []
        pts_r = self._track(b01, br) if br is not None else []
        cl, cr = _poly_fit(pts_l), _poly_fit(pts_r)
        rows = np.linspace(H - 1, 0.12 * H, 10)                  # near -> far

        xl = np.clip(np.polyval(cl, rows), -W, 2 * W) if cl is not None else None
        xr = np.clip(np.polyval(cr, rows), -W, 2 * W) if cr is not None else None

        ratio, bridged = 1.0, False
        if xl is not None and xr is not None:
            gap = float(np.mean(xr - xl))
            ratio = gap / w
            if 1 - lc["lane_width_tolerance"] <= ratio <= 1 + lc["lane_width_tolerance"]:
                cx = 0.5 * (xl + xr)
                if 0.8 < ratio < 1.25:                          # learn highway / varying width
                    self.w_exp = 0.93 * self.w_exp + 0.07 * gap
            elif len(pts_l) >= len(pts_r):
                cx, bridged = xl + w / 2.0, True
            else:
                cx, bridged = xr - w / 2.0, True
        elif xl is not None:
            cx, bridged = xl + w / 2.0, True
        elif xr is not None:
            cx, bridged = xr - w / 2.0, True
        else:
            return self._bridge()

        a = lc["center_ema"]
        if self._cx_prev is not None and len(self._cx_prev) == len(cx):
            cx = a * cx + (1.0 - a) * self._cx_prev
        self._cx_prev = cx.copy()

        cc = np.polyfit(rows, cx, 2)
        a2, b1 = cc[0], cc[1]
        slope = 2 * a2 * rows + b1
        kappa_px = (2 * a2) / np.power(1.0 + slope ** 2, 1.5)    # 1/px, + = bends right
        kappa_m = kappa_px / self.mpp
        mid = slice(2, 8)
        curve_signed = float(np.mean(kappa_m[mid]))
        curv_max = float(np.max(np.abs(kappa_m)))
        y_look = H * (1.0 - lc["lookahead_frac"])
        heading = float(math.atan(-(2 * a2 * y_look + b1)))
        offset = float(np.clip((cx[0] - cam_x) / (W / 2.0), -1.5, 1.5))

        pts_m = np.stack([(cx - cam_x) * self.mpp, (H - 1 - rows) * self.mpp], axis=1)
        conf = (len(pts_l) + len(pts_r)) / float(2 * lc["n_windows"])
        res = LaneResult(
            found=True, offset=offset, heading=heading,
            curvature=float(min(1.0, abs(curve_signed) / lc["curv_ref_1pm"])),
            curve_signed=curve_signed, curv_max=curv_max, width_ratio=ratio,
            confidence=float(min(1.0, conf)), used_gap_bridge=bridged, source="lines",
            pts_m=pts_m)
        self._last = res
        self._gap = 0
        return res

    def _bridge(self) -> LaneResult:
        """No usable line this frame: replay the last path for a bounded time."""
        self._gap += 1
        if self._last is not None and self._gap <= self.lc["max_gap_frames"]:
            r = LaneResult(**{**self._last.__dict__})
            r.confidence = 0.25
            r.used_gap_bridge = True
            r.source = "memory"
            return r
        self._cx_prev = None
        self.base_l = self.base_r = None
        return LaneResult(found=False, source="none")


# --------------------------------------------------------------------------- #
# Optional YOLOv8-ONNX backend
# --------------------------------------------------------------------------- #
def decode_yolo(out: np.ndarray, n_cls: int, conf_thr: float, nms_thr: float,
                scale: float, pad: Tuple[float, float], orig_wh: Tuple[int, int]):
    """Decode a YOLOv8 head (1,4+nc,N) or (1,N,4+nc) -> [(cls, conf, (x,y,w,h))] in image pixels."""
    o = np.asarray(out)
    if o.ndim == 3:
        o = o[0]
    if o.shape[0] == 4 + n_cls:
        o = o.T
    boxes, scores, cls = [], [], []
    sc = o[:, 4:4 + n_cls]
    best = sc.argmax(axis=1)
    conf = sc[np.arange(len(sc)), best]
    keep = conf >= conf_thr
    for (cx, cy, w, h), c, k in zip(o[keep, :4], conf[keep], best[keep]):
        x = (cx - w / 2 - pad[0]) / scale
        y = (cy - h / 2 - pad[1]) / scale
        boxes.append([float(x), float(y), float(w / scale), float(h / scale)])
        scores.append(float(c))
        cls.append(int(k))
    res = []
    if boxes:
        idx = cv2.dnn.NMSBoxes(boxes, scores, conf_thr, nms_thr)
        for i in np.array(idx).flatten():
            x, y, w, h = boxes[i]
            x, y = max(0, x), max(0, y)
            w, h = min(w, orig_wh[0] - x), min(h, orig_wh[1] - y)
            res.append((cls[i], scores[i], (int(x), int(y), int(w), int(h))))
    return res


class OnnxSignModel:
    def __init__(self, path: str, names: List[str], imgsz: int, conf: float, nms: float):
        self.net = cv2.dnn.readNetFromONNX(path)
        self.names, self.imgsz, self.conf, self.nms = names, imgsz, conf, nms

    def detect(self, frame: np.ndarray):
        H, W = frame.shape[:2]
        s = min(self.imgsz / W, self.imgsz / H)
        nw, nh = int(round(W * s)), int(round(H * s))
        canvas = np.full((self.imgsz, self.imgsz, 3), 114, np.uint8)
        px, py = (self.imgsz - nw) // 2, (self.imgsz - nh) // 2
        canvas[py:py + nh, px:px + nw] = cv2.resize(frame, (nw, nh))
        blob = cv2.dnn.blobFromImage(canvas, 1 / 255.0, (self.imgsz, self.imgsz), swapRB=True)
        self.net.setInput(blob)
        out = self.net.forward()
        return decode_yolo(out, len(self.names), self.conf, self.nms, s, (px, py), (W, H))


# --------------------------------------------------------------------------- #
# Built-in sign drawings (used to make default templates; real crops override them)
# --------------------------------------------------------------------------- #
_BGR = {"red": (35, 35, 205), "blue": (175, 85, 15), "yellow": (25, 205, 250),
        "green": (75, 165, 25), "white": (250, 250, 250), "black": (25, 25, 25)}


def render_default_sign(kind: str, size: int = 96) -> np.ndarray:
    s = size
    img = np.full((s, s, 3), 255, np.uint8)
    c, r = s // 2, int(s * 0.46)
    W, R, B = _BGR["white"], _BGR["red"], _BGR["blue"]

    def text(t, scale, thick):
        (tw, th), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
        cv2.putText(img, t, (c - tw // 2, c + th // 2), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, W, thick, cv2.LINE_AA)

    if kind == "stop":
        pts = np.array([(c + r * math.cos(math.radians(22.5 + 45 * i)),
                         c + r * math.sin(math.radians(22.5 + 45 * i))) for i in range(8)], np.int32)
        cv2.fillConvexPoly(img, pts, R)
        text("STOP", s / 105.0, max(1, s // 48))
    elif kind == "noentry":
        cv2.circle(img, (c, c), r, R, -1, cv2.LINE_AA)
        cv2.rectangle(img, (c - int(0.62 * r), c - int(0.15 * r)),
                      (c + int(0.62 * r), c + int(0.15 * r)), W, -1)
    elif kind == "priority":
        pts = np.array([(c, c - r), (c + r, c), (c, c + r), (c - r, c)], np.int32)
        cv2.fillConvexPoly(img, pts, _BGR["yellow"])
        cv2.polylines(img, [pts], True, W, max(1, s // 32), cv2.LINE_AA)
    elif kind == "parking":
        cv2.rectangle(img, (c - r, c - r), (c + r, c + r), B, -1)
        text("P", s / 38.0, max(2, s // 14))
    elif kind == "oneway":
        cv2.rectangle(img, (c - r, c - r), (c + r, c + r), B, -1)
        cv2.rectangle(img, (c - int(.12 * r), c - int(.1 * r)), (c + int(.12 * r), c + int(.62 * r)), W, -1)
        cv2.fillConvexPoly(img, np.array([(c, c - int(.65 * r)), (c - int(.42 * r), c - int(.05 * r)),
                                          (c + int(.42 * r), c - int(.05 * r))], np.int32), W)
    elif kind == "crosswalk":
        cv2.rectangle(img, (c - r, c - r), (c + r, c + r), B, -1)
        tri = np.array([(c, c - int(.78 * r)), (c - int(.72 * r), c + int(.62 * r)),
                        (c + int(.72 * r), c + int(.62 * r))], np.int32)
        cv2.fillConvexPoly(img, tri, W)
        cv2.circle(img, (c, c - int(.1 * r)), max(2, int(.12 * r)), _BGR["black"], -1)
        cv2.line(img, (c, c), (c, c + int(.35 * r)), _BGR["black"], max(2, s // 24))
        cv2.line(img, (c - int(.2 * r), c + int(.5 * r)), (c, c + int(.3 * r)), _BGR["black"], max(2, s // 28))
        cv2.line(img, (c + int(.2 * r), c + int(.5 * r)), (c, c + int(.3 * r)), _BGR["black"], max(2, s // 28))
    elif kind == "roundabout":
        cv2.circle(img, (c, c), r, B, -1, cv2.LINE_AA)
        rr = int(.55 * r)
        for k in range(3):
            a0 = 120 * k + 15
            cv2.ellipse(img, (c, c), (rr, rr), 0, a0, a0 + 85, W, max(2, s // 22), cv2.LINE_AA)
            ang = math.radians(a0 + 85)
            tip = (int(c + (rr + 1) * math.cos(ang) - 0.0), int(c + (rr + 1) * math.sin(ang)))
            d = max(3, int(.2 * r))
            tdir = ang + math.pi / 2
            p1 = (int(tip[0] + d * math.cos(tdir)), int(tip[1] + d * math.sin(tdir)))
            p2 = (int(tip[0] + d * 0.8 * math.cos(ang)), int(tip[1] + d * 0.8 * math.sin(ang)))
            p3 = (int(tip[0] - d * 0.8 * math.cos(ang)), int(tip[1] - d * 0.8 * math.sin(ang)))
            cv2.fillConvexPoly(img, np.array([p1, p2, p3], np.int32), W)
    elif kind in ("highway_entry", "highway_exit"):
        G = _BGR["green"]
        cv2.rectangle(img, (c - r, c - r), (c + r, c + r), G, -1)
        flip = -1 if kind == "highway_exit" else 1
        cv2.line(img, (c - int(.45 * r), c + int(.7 * r)), (c - int(.1 * r * flip), c - int(.6 * r)), W, max(2, s // 20))
        cv2.line(img, (c + int(.45 * r), c + int(.7 * r)), (c + int(.1 * r * flip), c - int(.6 * r)), W, max(2, s // 20))
    return img


# --------------------------------------------------------------------------- #
# Sign detector
# --------------------------------------------------------------------------- #
class SignDetector:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        sc = self.sc = cfg["sign"]
        self.enable = bool(sc["enable"])
        self._k3 = np.ones((3, 3), np.uint8)
        self._k5 = np.ones((5, 5), np.uint8)
        self.f_px: Optional[float] = None
        self.templates: Dict[str, List[np.ndarray]] = {}
        self.kind_color: Dict[str, str] = {}
        self.kind_fill: Dict[str, float] = dict(KIND_FILL)
        self.kind_circ: Dict[str, float] = {}
        self.onnx: Optional[OnnxSignModel] = None
        self.backend = "classical"
        self._tracks: Dict[str, deque] = {}
        self._last_det: Dict[str, SignDet] = {}
        self.template_source = "built-in"
        self._load_templates()
        self._load_onnx()

    # ---- geometry ------------------------------------------------------- #
    def set_width(self, W: int, hfov_deg: float):
        self.f_px = (W / 2.0) / math.tan(math.radians(hfov_deg / 2.0))

    # ---- colour masks --------------------------------------------------- #
    def _color_mask(self, hsv: np.ndarray, color: str) -> np.ndarray:
        sc = self.sc
        if color == "red":
            lo1, hi1 = (0, sc["red_s_min"], sc["red_v_min"]), (10, 255, 255)
            lo2, hi2 = (165, sc["red_s_min"], sc["red_v_min"]), (179, 255, 255)
            m = cv2.inRange(hsv, lo1, hi1) | cv2.inRange(hsv, lo2, hi2)
        elif color == "blue":
            m = cv2.inRange(hsv, (90, sc["blue_s_min"], sc["blue_v_min"]), (135, 255, 255))
        elif color == "yellow":
            m = cv2.inRange(hsv, (16, sc["yellow_s_min"], sc["yellow_v_min"]), (36, 255, 255))
        else:
            m = cv2.inRange(hsv, (40, sc["green_s_min"], sc["green_v_min"]), (88, 255, 255))
        return cv2.morphologyEx(m, cv2.MORPH_OPEN, self._k3)

    # ---- candidate extraction ------------------------------------------- #
    @staticmethod
    def _norm_content(mask: np.ndarray) -> Optional[np.ndarray]:
        ys, xs = np.nonzero(mask)
        if xs.size < 6:
            return None
        crop = mask[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
        h, w = crop.shape
        sc = (TSZ - 2) / float(max(h, w))
        nw, nh = max(1, int(round(w * sc))), max(1, int(round(h * sc)))
        crop = cv2.resize(crop, (nw, nh), interpolation=cv2.INTER_AREA)
        out = np.zeros((TSZ, TSZ), np.float32)
        y0, x0 = (TSZ - nh) // 2, (TSZ - nw) // 2
        out[y0:y0 + nh, x0:x0 + nw] = crop.astype(np.float32) / 255.0
        return cv2.GaussianBlur(out, (3, 3), 0)

    def _extract(self, hsv: np.ndarray, min_area: float, min_side: int, max_side: int) -> List[dict]:
        out: List[dict] = []
        for color in COLORS:
            m_raw = self._color_mask(hsv, color)
            m = cv2.morphologyEx(m_raw, cv2.MORPH_CLOSE, self._k5)      # heal cuts through the face
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                a = cv2.contourArea(c)
                if a < min_area:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                if not (min_side <= max(w, h) <= max_side):
                    continue
                if not (0.6 <= w / float(h) <= 1.6):
                    continue
                ha = cv2.contourArea(cv2.convexHull(c))
                if ha <= 0 or a / ha < self.sc["min_solidity"]:
                    continue                                   # signs are convex; clutter is not
                sil = np.zeros((h, w), np.uint8)
                cv2.drawContours(sil, [c - np.array([x, y])], -1, 255, -1)
                inner = cv2.bitwise_and(sil, cv2.bitwise_not(m_raw[y:y + h, x:x + w]))
                inner = cv2.bitwise_and(inner, cv2.erode(sil, self._k3))
                (_, _), rad = cv2.minEnclosingCircle(c)
                circ = a / max(1.0, math.pi * rad * rad)
                cfrac = float(cv2.countNonZero(inner)) / max(1.0, float(cv2.countNonZero(sil)))
                out.append({"color": color, "bbox": (x, y, w, h), "area": a, "cfrac": cfrac, "circ": circ,
                            "fill": a / float(w * h), "content": self._norm_content(inner)})
        return out

    # ---- templates ------------------------------------------------------ #
    def _add_template(self, kind: str, img: np.ndarray):
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        h, w = img.shape[:2]
        cands = self._extract(hsv, 0.02 * h * w, int(0.25 * max(h, w)), 4 * max(h, w))
        if not cands:
            return False
        best = max(cands, key=lambda d: d["area"])
        if best["content"] is not None:
            self.templates.setdefault(kind, []).append(best["content"])
        else:
            self.templates.setdefault(kind, [])
        self.kind_color[kind] = best["color"]
        self.kind_fill[kind] = best["fill"]
        self.kind_circ[kind] = best["circ"]
        return True

    def _load_templates(self):
        d = self.sc.get("template_dir") or ""
        files = sorted(glob.glob(os.path.join(d, "*.png")) + glob.glob(os.path.join(d, "*.jpg"))) if d else []
        found = set()
        for f in files:
            name = os.path.splitext(os.path.basename(f))[0].lower()
            kind = name.split("__")[0].split("-")[0]
            if kind not in SIGN_KINDS:
                continue
            img = cv2.imread(f)
            if img is None:
                continue
            variants = [img]
            if kind in ROTATABLE:
                variants = [np.ascontiguousarray(np.rot90(img, k)) for k in range(4)]
            for v in variants:
                if self._add_template(kind, v):
                    found.add(kind)
        if found:
            self.template_source = "files:" + ",".join(sorted(found))
        for kind in DEFAULT_TEMPLATE_KINDS:                     # fill gaps with drawings
            if kind in found:
                continue
            base = render_default_sign(kind, 96)
            variants = [base] if kind not in ROTATABLE else [np.ascontiguousarray(np.rot90(base, k)) for k in range(4)]
            for v in variants:
                self._add_template(kind, v)
        # kinds with no symbol template: shape/colour only
        self.templates.setdefault("priority", [])
        self.kind_color.setdefault("priority", "yellow")
        if not any(k in found for k in ("highway_entry", "highway_exit")):
            self.templates["highway_toggle"] = []
            self.kind_color["highway_toggle"] = "green"
            self.kind_fill["highway_toggle"] = 1.0
            self.kind_circ["highway_toggle"] = 0.64
        for k in ("highway_entry", "highway_exit"):
            if k in found:
                self.kind_color[k] = self.kind_color.get(k, "green")

    def _load_onnx(self):
        sc = self.sc
        mode = sc.get("backend", "auto")
        if mode == "classical":
            return
        path = sc.get("onnx_model") or ""
        if not path or not os.path.exists(path):
            return
        try:
            names_f = os.path.splitext(path)[0] + ".names"
            names = ([l.strip() for l in open(names_f) if l.strip()]
                     if os.path.exists(names_f) else list(SIGN_KINDS))
            self.onnx = OnnxSignModel(path, names, int(sc["onnx_imgsz"]),
                                      float(sc["onnx_conf"]), float(sc["onnx_nms"]))
            self.backend = "onnx"
        except Exception as exc:                                 # bad model must never kill the run
            print(f"[vision] ONNX sign model disabled: {exc}")
            self.onnx = None

    # ---- classification ------------------------------------------------- #
    @staticmethod
    def _cos(a: np.ndarray, b: np.ndarray) -> float:
        a = a - a.mean()
        b = b - b.mean()                                       # zero-mean => real NCC
        d = float(np.sqrt((a * a).sum() * (b * b).sum()))
        return max(0.0, float((a * b).sum() / d)) if d > 1e-6 else 0.0

    def _classify(self, cand: dict) -> Optional[Tuple[str, float]]:
        sc = self.sc
        group = [k for k, c in self.kind_color.items() if c == cand["color"] and k in self.templates]
        if not group:
            return None
        scored: Dict[str, float] = {}
        has_symbol = self.sc["min_symbol_frac"] <= cand["cfrac"] <= self.sc["max_symbol_frac"]
        for k in group:
            if not has_symbol and k != "priority":
                continue                                   # every sign (except the diamond) carries a symbol
            if k == "priority" and cand["color"] != "yellow":
                continue
            shape = max(0.0, 1.0 - 0.5 * abs(cand["fill"] - self.kind_fill[k]) / sc["fill_tol"]
                        - 0.5 * abs(cand["circ"] - self.kind_circ.get(k, cand["circ"])) / sc["circ_tol"])
            tmpl = self.templates.get(k) or []
            if cand["content"] is not None and tmpl:
                csim = max(self._cos(cand["content"], t) for t in tmpl)
                scored[k] = 0.45 * shape + 0.55 * csim
            else:
                scored[k] = 0.6 * shape if len(group) > 1 else shape     # shape only
        if not scored:
            return None
        order = sorted(scored.items(), key=lambda kv: kv[1], reverse=True)
        best, bs = order[0]
        if bs < sc["accept_score"]:
            return None
        if len(order) > 1 and bs - order[1][1] < sc["margin"]:
            return None                                          # ambiguous: say nothing
        return best, float(min(1.0, bs))

    # ---- one frame ------------------------------------------------------ #
    def detect_raw(self, frame: np.ndarray) -> List[SignDet]:
        if not self.enable:
            return []
        sc = self.sc
        H, W = frame.shape[:2]
        if self.f_px is None:
            self.set_width(W, self.cfg["camera"]["hfov_deg"])
        y0, y1 = int(sc["roi_top"] * H), int(sc["roi_bottom"] * H)
        roi = frame[y0:y1]
        dets: List[SignDet] = []

        if self.onnx is not None:
            for cls, conf, (x, y, w, h) in self.onnx.detect(frame):
                name = self.onnx.names[cls] if cls < len(self.onnx.names) else "none"
                if name in SIGN_KINDS or name == "highway_toggle":
                    side = max(w, h)
                    if side >= sc["min_side_px"]:
                        dets.append(SignDet(name, conf, (x, y, w, h), float(w * h),
                                            self.f_px * sc["sign_size_m"] / side))
            if self.backend == "onnx" and sc.get("backend", "auto") == "onnx":
                return dets

        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (3, 3), 0), cv2.COLOR_BGR2HSV)
        for cand in self._extract(hsv, sc["min_area_px"], sc["min_side_px"], sc["max_side_px"]):
            r = self._classify(cand)
            if r is None:
                continue
            x, y, w, h = cand["bbox"]
            box = (x, y + y0, w, h)
            if any(_iou(box, d.bbox) > 0.3 for d in dets):       # ONNX already covers it
                continue
            side = max(w, h)
            dets.append(SignDet(r[0], r[1], box, float(cand["area"]),
                                self.f_px * sc["sign_size_m"] / side))
        return dets

    def update(self, frame: np.ndarray) -> SignResult:
        sc = self.sc
        raw = self.detect_raw(frame)
        seen = {}
        for d in raw:
            if d.kind not in seen or d.area > seen[d.kind].area:
                seen[d.kind] = d
        for k, d in seen.items():
            self._tracks.setdefault(k, deque(maxlen=int(sc["vote_m"])))
            self._last_det[k] = d
        for k in list(self._tracks):
            self._tracks[k].append(1 if k in seen else 0)
            if not any(self._tracks[k]):
                del self._tracks[k]
                self._last_det.pop(k, None)
        stable = [self._last_det[k] for k, h in self._tracks.items()
                  if sum(h) >= int(sc["vote_k"]) and k in self._last_det and h[-1] == 1]
        stable.sort(key=lambda d: d.area, reverse=True)
        if not stable:
            return SignResult(raw=raw)
        top = stable[0]
        return SignResult(kind=top.kind, area=top.area, conf=top.conf,
                          dist_m=top.dist_m, bbox=top.bbox, all=stable, raw=raw)


# --------------------------------------------------------------------------- #
# Traffic light detector
# --------------------------------------------------------------------------- #
class LightDetector:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        tc = self.tc = cfg["traffic_light"]
        self.vote = Vote(tc["vote_m"], tc["vote_k"])
        self.f_px: Optional[float] = None
        self._k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self._k5 = np.ones((5, 5), np.uint8)

    def set_width(self, W: int, hfov_deg: float):
        self.f_px = (W / 2.0) / math.tan(math.radians(hfov_deg / 2.0))

    def _best(self, mask: np.ndarray, v: np.ndarray, exclude) -> Optional[Tuple[int, int, int, int]]:
        tc = self.tc
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._k5)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for c in cnts:
            x, y, w, h = cv2.boundingRect(c)
            if w < tc["min_side_px"] or h < tc["min_side_px"]:
                continue
            if not (0.65 <= w / float(h) <= 1.5):
                continue
            filled = np.zeros((h, w), np.uint8)
            cv2.drawContours(filled, [c - np.array([x, y])], -1, 255, -1)
            area = float(cv2.countNonZero(filled))
            per = cv2.arcLength(c, True)
            if per <= 0 or 4.0 * math.pi * area / (per * per) < tc["min_circ"]:
                continue
            fill = area / float(w * h)
            if fill < tc["min_fill"] or fill > tc["max_fill"]:
                continue                                         # circle = 0.785, squares/bars = 1.0
            core = v[y:y + h, x:x + w][filled > 0]
            if core.size == 0 or float(np.percentile(core, 90)) < tc["peak_v"]:
                continue                                         # lamps are emissive
            cx, cy = x + w / 2.0, y + h / 2.0
            if any(ex[0] - 0.15 * ex[2] <= cx <= ex[0] + 1.15 * ex[2] and
                   ex[1] - 0.15 * ex[3] <= cy <= ex[1] + 1.15 * ex[3] for ex in exclude):
                continue                                         # inside a sign: not a lamp
            if best is None or h > best[3]:
                best = (x, y, w, h)
        return best

    def _core_route(self, hsv: np.ndarray, exclude) -> Dict[str, Tuple[int, int, int, int]]:
        """LED lamps bloom: white-hot core + coloured halo. Find the core, read the halo colour."""
        tc = self.tc
        v, s = hsv[:, :, 2], hsv[:, :, 1]
        core = cv2.inRange(hsv, (0, 0, int(tc["core_v"])), (179, int(tc["core_s_max"]), 255))
        core = cv2.morphologyEx(core, cv2.MORPH_OPEN, self._k3)
        cnts, _ = cv2.findContours(core, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        H, W = core.shape
        out: Dict[str, Tuple[int, int, int, int]] = {}
        score: Dict[str, float] = {}
        for c in cnts:
            x, y, w, h = cv2.boundingRect(c)
            if max(w, h) < tc["min_core_px"] or max(w, h) > tc["max_core_px"]:
                continue
            if not (0.6 <= w / float(h) <= 1.6):
                continue
            fill = cv2.contourArea(c) / float(w * h)
            if fill < 0.40 or fill > 0.95:
                continue
            cx, cy = x + w / 2.0, y + h / 2.0
            if any(ex[0] - 0.15 * ex[2] <= cx <= ex[0] + 1.15 * ex[2] and
                   ex[1] - 0.15 * ex[3] <= cy <= ex[1] + 1.15 * ex[3] for ex in exclude):
                continue
            pad = max(3, int(0.9 * max(w, h)))
            x0, y0, x1, y1 = max(0, x - pad), max(0, y - pad), min(W, x + w + pad), min(H, y + h + pad)
            hh, ss, vv = hsv[y0:y1, x0:x1, 0], hsv[y0:y1, x0:x1, 1], hsv[y0:y1, x0:x1, 2]
            colored = (ss >= tc["s_min"]) & (vv >= tc["v_min"])
            n = int(colored.sum())
            if n < 0.25 * w * h + 4:
                continue
            red = int((colored & ((hh <= 10) | (hh >= 165))).sum())
            yel = int((colored & (hh >= 16) & (hh <= 36)).sum())
            grn = int((colored & (hh >= 40) & (hh <= 90)).sum())
            name, cnt = max((("red", red), ("yellow", yel), ("green", grn)), key=lambda kv: kv[1])
            if cnt < 0.6 * n:
                continue                                         # mixed colours: not a lamp
            d = max(w, h) / tc["core_ratio"]
            bx, by = int(cx - d / 2), int(cy - d / 2)
            sc = cnt
            if sc > score.get(name, 0):
                score[name] = sc
                out[name] = (bx, by, int(d), int(d))
        return out

    def detect(self, frame: np.ndarray, exclude: Sequence[Tuple[int, int, int, int]] = ()) -> LightResult:
        tc = self.tc
        if not tc["enable"]:
            return LightResult()
        H, W = frame.shape[:2]
        if self.f_px is None:
            self.set_width(W, self.cfg["camera"]["hfov_deg"])
        y0, y1 = int(tc["roi_top"] * H), int(tc["roi_bottom"] * H)
        roi = frame[y0:y1]
        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (3, 3), 0), cv2.COLOR_BGR2HSV)
        v = hsv[:, :, 2]
        s_min, v_min = tc["s_min"], tc["v_min"]
        ex = [(x, y - y0, w, h) for (x, y, w, h) in exclude]
        found = self._core_route(hsv, ex)                        # 1) bloom-aware (white core + halo)
        red = (cv2.inRange(hsv, (0, s_min, v_min), (10, 255, 255)) |
               cv2.inRange(hsv, (165, s_min, v_min), (179, 255, 255)))
        green = cv2.inRange(hsv, (40, s_min, v_min), (90, 255, 255))
        yellow = cv2.inRange(hsv, (16, s_min, v_min), (36, 255, 255))
        for name, m in (("red", red), ("yellow", yellow), ("green", green)):
            if name in found:
                continue
            b = self._best(m, v, ex)                             # 2) plain round coloured blob
            if b is not None:
                found[name] = b
        if not found:
            raw = "none"
        else:
            raw = max(found.items(), key=lambda kv: (kv[1][3], kv[0] == "red"))[0]
        state = self.vote.update(raw)
        if state in found:
            x, y, w, h = found[state]
            side = float(max(w, h))
            return LightResult(state, min(1.0, side / 25.0),
                               self.f_px * tc["lamp_diameter_m"] / side, (x, y + y0, w, h))
        return LightResult("none", 0.0, None, None)


# --------------------------------------------------------------------------- #
# Vision: ties it together
# --------------------------------------------------------------------------- #
class Vision:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.lane = LaneDetector(cfg)
        self.seg = RoadSegmenter(cfg)
        self.signs = SignDetector(cfg)
        self.lights = LightDetector(cfg)
        self.cross_vote = Vote(cfg["crosswalk"]["vote_m"], cfg["crosswalk"]["vote_k"], "no")
        self.stop_vote = Vote(cfg["crosswalk"]["vote_m"], cfg["crosswalk"]["vote_k"], "no")
        self.blob_vote = Vote(cfg["obstacle"]["vote_m"], cfg["obstacle"]["vote_k"], "no")
        self._shape: Optional[Tuple[int, int]] = None
        self.overlay: Optional[np.ndarray] = None
        self.road_frac = 0.0
        self._last_bev: Optional[np.ndarray] = None
        self.extras: dict = {}
        # ---- chessboard calibration state
        self.calibrator = BoardCalibrator(cfg) if BoardCalibrator is not None else None
        self.calibrated = False
        self.calibrated_this_run = False      # a board was actually seen since the last CALIB:CLEAR
        self.calib_msg = "static warp (config.yaml)"
        self.M_cal: Optional[np.ndarray] = None
        self.d0_m = 0.0                       # BEV bottom row is this far ahead of the image-bottom ground point
        self._lens_maps = None

    # ---- calibration ----------------------------------------------------- #
    def _orient(self, frame):
        cam = self.cfg["camera"]
        if cam["rotate_180"]:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        if cam["flip_horizontal"]:
            frame = cv2.flip(frame, 1)
        return self._undistort(frame)

    def _undistort(self, frame):
        lens = self.cfg["camera"].get("lens")
        if not lens:
            return frame
        if self._lens_maps is None:
            H, W = frame.shape[:2]
            K = np.array([[lens["fx"], 0, lens["cx"]], [0, lens["fy"], lens["cy"]], [0, 0, 1]], np.float64)
            D = np.array(lens["dist"], np.float64)
            self._lens_maps = cv2.initUndistortRectifyMap(K, D, None, K, (W, H), cv2.CV_16SC2)
        return cv2.remap(frame, self._lens_maps[0], self._lens_maps[1], cv2.INTER_LINEAR)

    def apply_calibration(self, res, source="board") -> None:
        self.M_cal = res.M
        self.d0_m = float(getattr(res, "d0_m", 0.0))
        self.calibrated = True
        self.calib_msg = f"{source}: rms {res.rms_mm:.1f} mm, BEV starts {self.d0_m*100:.0f} cm past image bottom"
        self.lane.reset()

    def clear_calibration(self):
        self.M_cal, self.calibrated, self.d0_m = None, False, 0.0
        self.calib_msg = "static warp (config.yaml)"
        self.lane.reset()

    def calibrate(self, frame: np.ndarray):
        """Try to calibrate from ONE frame showing the start chessboard. Returns CalibResult."""
        if self.calibrator is None:
            return None
        fr = self._orient(frame)
        self._geom(fr.shape)
        res = self.calibrator.try_frame(fr)
        if res.ok:
            verdict, info = self._verify_calibration(fr, res.M)
            if verdict is False:                       # lane lines in view contradict the fit: reject it
                res.ok = False
                res.msg = f"rejected: {info}"
                return res
            self.apply_calibration(res, "chessboard")
            self.calib_msg += f" ({info})"
            self.calibrated_this_run = True
        return res

    def _verify_calibration(self, fr, M):
        """Cross-check a board fit against the painted lane (if its lines are in view):
        in a correct bird's-eye view they are parallel/vertical and lane_width_px apart.
        -> (True|False|None, text);  None = no lines visible, cannot judge."""
        try:
            mpp = self.lane.mpp
            extra = int(0.9 / mpp)                      # also look NEARER than the BEV bottom: the board
            warped = cv2.warpPerspective(fr, M, (self.out_w, self.out_h + extra))   # often fills the BEV itself
            hsv = cv2.cvtColor(warped, cv2.COLOR_BGR2HSV)
            white = self.lane.white_mask(hsv) > 0
            H, W = white.shape
            lo, hi = 0.012 / mpp, 0.040 / mpp                 # a 2 cm (or highway 4 cm) line, not a 5 cm square
            tol = float(self.cfg["calibration"].get("verify_width_tol", 0.10))
            rows = []
            for y in np.linspace(0.02 * H, 0.98 * H, 40).astype(int):
                xs = self._runs(white[y])
                c = [(a_ + b_) / 2.0 for (a_, b_) in xs if lo <= (b_ - a_ + 1) <= hi]
                if len(c) >= 2:
                    rows.append((y, c[0], c[-1]))
            if len(rows) < 3:
                return None, "no lane lines to verify"
            ys = np.array([r_[0] for r_ in rows], float)
            wl = np.array([r_[2] - r_[1] for r_ in rows], float)
            wmed = float(np.median(wl))
            exp = self.lane.w_exp
            hw = self.cfg["lane"].get("highway_lane_m")
            ok_w = abs(wmed - exp) <= tol * exp or (hw and abs(wmed - hw / mpp) <= tol * hw / mpp)
            sl = np.polyfit(ys, np.array([r_[1] for r_ in rows], float), 1)[0]   # px of drift per row
            sr = np.polyfit(ys, np.array([r_[2] for r_ in rows], float), 1)[0]
            ok_s = abs(sl - sr) < 0.045          # parallel (the BEV is camera-aligned, so a common tilt = camera yaw is fine)
            if ok_w and ok_s:
                return True, f"lane check ok: {wmed:.0f}px vs {exp:.0f}"
            return False, f"lane lines {wmed:.0f}px wide (want {exp:.0f}), not parallel {sl:+.3f}/{sr:+.3f}"
        except Exception as exc:
            return None, f"verify skipped ({exc})"

    def load_calibration(self, path: str, frame_wh) -> bool:
        if self.calibrator is None:
            return False
        res = BoardCalibrator.load(path, frame_wh)
        if res is None:
            return False
        self.apply_calibration(res, "saved")
        return True

    def set_lane_shift(self, lat_off_m: float):
        """Tell the lane tracker how far the navigator is deliberately off-centre (metres, + right)."""
        self.lane.shift_px = float(lat_off_m) / self.lane.mpp

    # ---- geometry ------------------------------------------------------- #
    def _geom(self, shape):
        if self._shape == shape:
            return
        cam = self.cfg["camera"]
        H, W = shape[:2]
        self.roi = (int(cam["roi_top"] * H), int(cam["roi_bottom"] * H),
                    int(cam["roi_left"] * W), int(cam["roi_right"] * W))
        roiH, roiW = self.roi[1] - self.roi[0], self.roi[3] - self.roi[2]
        self.out_w, self.out_h = int(cam["warp_out_w"]), int(cam["warp_out_h"])
        src = np.float32([[cam["warp_top_left"] * roiW, 0], [cam["warp_top_right"] * roiW, 0],
                          [cam["warp_bot_right"] * roiW, roiH], [cam["warp_bot_left"] * roiW, roiH]])
        dst = np.float32([[0, 0], [self.out_w, 0], [self.out_w, self.out_h], [0, self.out_h]])
        self.M = cv2.getPerspectiveTransform(src, dst)
        self.signs.set_width(W, cam["hfov_deg"])
        self.lights.set_width(W, cam["hfov_deg"])
        self._shape = shape

    def _preprocess(self, frame):
        frame = self._orient(frame)
        self._geom(frame.shape)
        if self.calibrated and self.M_cal is not None:
            warped = cv2.warpPerspective(frame, self.M_cal, (self.out_w, self.out_h))
        else:
            t, b, l, r = self.roi
            warped = cv2.warpPerspective(frame[t:b, l:r], self.M, (self.out_w, self.out_h))
        return frame, warped

    # ---- crosswalk + obstacle ------------------------------------------- #
    @staticmethod
    def _runs(on: np.ndarray):
        d = np.diff(np.concatenate([[0], on.astype(np.int8), [0]]))
        s, e = np.nonzero(d == 1)[0], np.nonzero(d == -1)[0] - 1
        return list(zip(s.tolist(), e.tolist()))

    def _markings(self, hsv: np.ndarray) -> CrosswalkResult:
        """Painted bars across the lane (bird's-eye): >=3 = zebra crossing, one thick bar = stop
        line. Also the parking-bay delimiter bars beside the lane (self.extras['bay'])."""
        cc = self.cfg["crosswalk"]
        H, W = hsv.shape[:2]
        mpp, w = self.lane.mpp, self.lane.w_exp
        cx = W / 2.0 + self.cfg["lane"]["cam_center_offset_px"] - self.lane.shift_px
        white = self.lane.white_mask(hsv) > 0
        # ---- bars across the lane interior
        x0, x1 = int(max(0, cx - 0.44 * w)), int(min(W, cx + 0.44 * w))
        cov = white[:, x0:x1].mean(axis=1)
        runs = self._runs(cov >= cc["row_frac"])
        thick = [(s, e) for (s, e) in runs if cc["bar_min_m"] <= (e - s + 1) * mpp <= cc["bar_max_m"]]
        res = CrosswalkResult()
        stripes = len(thick)
        near = max(thick, key=lambda r: r[1]) if thick else None
        raw_cross = (cc["enable"] and stripes >= cc["min_stripes"])
        raw_stop = (cc["enable"] and 1 <= stripes <= 2 and not raw_cross)
        cs = self.cross_vote.update("yes" if raw_cross else "no")
        ss = self.stop_vote.update("yes" if raw_stop else "no")
        res.stripes = stripes
        if cs == "yes":
            res.present = True
            res.dist_m = float(max(0.0, (H - 1 - near[1]) * mpp)) if near else None
        elif ss == "yes" and near:
            res.stopline = True
            res.stopline_m = float(max(0.0, (H - 1 - near[1]) * mpp))
        # ---- parking bay delimiters (white bars in the strip beside the lane)
        bay = {"R": None, "L": None}
        bc = self.cfg["bay"]
        if bc["enable"]:
            ppm = 1.0 / mpp
            for side, sgn in (("R", 1), ("L", -1)):
                a0 = cx + sgn * (0.5 * w + 0.025 * ppm)
                a1 = cx + sgn * (0.5 * w + bc["strip_m"] * ppm)
                lo, hi = int(max(0, min(a0, a1))), int(min(W, max(a0, a1)))
                if hi - lo < 8:
                    continue
                bcov = white[:, lo:hi].mean(axis=1)
                bruns = [(s, e) for (s, e) in self._runs(bcov >= bc["cov"])
                         if 0.012 <= (e - s + 1) * mpp <= 0.06]
                if bruns:
                    bay[side] = sorted([float(max(0.0, (H - 1 - e) * mpp)) for (s, e) in bruns])
        self.extras["bay"] = bay
        return res

    def _obstacle(self, road_closed: np.ndarray, road_frac: float) -> BlobResult:
        oc = self.cfg["obstacle"]
        H, W = road_closed.shape
        if not oc["vision_enable"] or road_frac < self.cfg["lane"]["seg_min_frac"]:
            self.blob_vote.update("no")
            return BlobResult()
        w = self.lane.w_exp
        cx = W / 2.0 + self.cfg["lane"]["cam_center_offset_px"]
        x0, x1 = int(max(0, cx - 0.40 * w)), int(min(W, cx + 0.40 * w))   # inside the lane: separators/lines excluded
        y0, y1 = int(0.15 * H), int(0.85 * H)
        corr = road_closed[y0:y1, x0:x1] == 0
        frac = float(corr.mean())
        res = BlobResult()
        if oc["blob_frac"] <= frac < 0.85:
            n, lab, stats, cent = cv2.connectedComponentsWithStats(corr.astype(np.uint8), 8)
            if n > 1:
                i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
                area = stats[i, cv2.CC_STAT_AREA] / float(corr.size)
                if area >= oc["blob_frac"]:
                    gx = cent[i][0] / float(corr.shape[1])
                    ybot = y0 + stats[i, cv2.CC_STAT_TOP] + stats[i, cv2.CC_STAT_HEIGHT]
                    res = BlobResult(True, "L" if gx < 0.33 else ("R" if gx > 0.66 else "C"),
                                     float(area), ybot > 0.7 * H,
                                     max(0.0, (H - 1 - ybot) * self.lane.mpp))
        state = self.blob_vote.update("yes" if res.present else "no")
        return res if state == "yes" else BlobResult()

    # ---- one frame ------------------------------------------------------ #
    def process(self, frame: np.ndarray, want_overlay: bool = False):
        full, warped = self._preprocess(frame)
        sign = self.signs.update(full)
        light = self.lights.detect(full, [d.bbox for d in sign.raw])
        hsv = cv2.cvtColor(warped, cv2.COLOR_BGR2HSV)
        road_closed, self.road_frac = self.seg.segment(hsv)
        lane = self.lane.detect(hsv, road_closed, self.road_frac)
        cross = self._markings(hsv)
        blob = self._obstacle(road_closed, self.road_frac)
        self._last_bev = warped
        gray_v = hsv[:, :, 2]
        self.extras["brightness"] = float(np.median(full[::8, ::8]))            # whole-frame median
        self.extras["dark"] = self.extras["brightness"] < self.cfg["tunnel"]["dark_v"]
        self.extras["calib"] = self.calib_msg
        self.extras["d0_m"] = self.d0_m
        if want_overlay:
            self.overlay = self._make_overlay(full, warped, road_closed, lane, light, sign, cross, blob)
        return lane, light, sign, cross, blob

    # ---- overlay -------------------------------------------------------- #
    def _make_overlay(self, full, warped, road, lane, light, sign, cross, blob):
        ov = full.copy()
        for d in sign.all:
            x, y, w, h = d.bbox
            cv2.rectangle(ov, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.putText(ov, f"{d.kind} {d.dist_m:.2f}m", (x, max(12, y - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
        if light.bbox:
            x, y, w, h = light.bbox
            col = {"red": (0, 0, 255), "green": (0, 255, 0), "yellow": (0, 220, 255)}.get(light.color, (255, 255, 255))
            cv2.rectangle(ov, (x, y), (x + w, y + h), col, 2)
            cv2.putText(ov, f"{light.color} {light.dist_m:.2f}m", (x, y + h + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
        lines = [f"lane:{lane.found}/{lane.source} off:{lane.offset:+.2f} k:{lane.curve_signed:+.2f}/m "
                 f"conf:{lane.confidence:.2f} road:{self.road_frac:.2f}",
                 f"light:{light.color} sign:{sign.kind} cross:{cross.present} obst:{blob.sector}"]
        for i, t in enumerate(lines):
            cv2.putText(ov, t, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        # bird's-eye inset with the planned path
        bev = warped.copy()
        if self.lane.last_mask is not None:
            bev[self.lane.last_mask > 0] = (255, 255, 0)
        if lane.pts_m is not None:
            H, W = bev.shape[:2]
            cam_x = W / 2.0 + self.cfg["lane"]["cam_center_offset_px"]
            pts = np.array([[cam_x + p[0] / self.lane.mpp, H - 1 - p[1] / self.lane.mpp]
                            for p in lane.pts_m], np.int32).reshape(-1, 1, 2)
            cv2.polylines(bev, [pts], False, (0, 255, 0), 2)
        bev = cv2.resize(bev, (200, 150))
        h, w = ov.shape[:2]
        ov[0:150, w - 200:w] = bev
        return ov
