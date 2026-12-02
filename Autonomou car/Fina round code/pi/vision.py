"""
vision.py - fast classical CV perception for the UAMC car.

Everything here is deliberately lightweight (thresholds + histograms + a couple
of small contour passes) so it runs comfortably at 30 Hz on a Pi 5 with no GPU
and no neural nets. Each detector returns a small dataclass; the navigator fuses
them. Nothing here commands the car.

Outputs:
  LaneResult      center offset + heading + confidence (handles gaps & widths)
  LightResult     traffic-light color (debounced upstream)
  SignResult      stop / speed / generic sign cue
  CrosswalkResult zebra-crossing present
  BlobResult      large obstacle blob ahead (vision half of obstacle fusion)
"""

from __future__ import annotations
import time
from dataclasses import dataclass, field
from collections import deque
from typing import Optional, Tuple

import numpy as np
import cv2


# --------------------------------------------------------------------------- #
# Result types
# --------------------------------------------------------------------------- #
@dataclass
class LaneResult:
    found: bool = False
    # cross-track error in [-1, 1]: + means car is left of center (steer right)
    offset: float = 0.0
    # heading error in radians: + means path bends right ahead
    heading: float = 0.0
    curvature: float = 0.0          # 0 straight .. 1 very sharp
    width_ratio: float = 1.0        # observed/expected lane width
    confidence: float = 0.0         # 0..1
    used_gap_bridge: bool = False


@dataclass
class LightResult:
    color: str = "none"             # "red" | "yellow" | "green" | "none"
    confidence: float = 0.0


@dataclass
class SignResult:
    kind: str = "none"              # "stop" | "speed" | "sign" | "none"
    area: float = 0.0


@dataclass
class CrosswalkResult:
    present: bool = False
    stripes: int = 0


@dataclass
class BlobResult:
    present: bool = False
    # which third of the frame the blob sits in: "L" | "C" | "R" | "none"
    sector: str = "none"
    area: float = 0.0


# --------------------------------------------------------------------------- #
# Small debounce helper: require N consecutive agreeing readings.
# --------------------------------------------------------------------------- #
class Debouncer:
    def __init__(self, n: int):
        self.n = max(1, int(n))
        self.buf: deque = deque(maxlen=self.n)
        self.state = None

    def update(self, value):
        self.buf.append(value)
        if len(self.buf) == self.n and len(set(self.buf)) == 1:
            self.state = self.buf[0]
        return self.state


# --------------------------------------------------------------------------- #
# Vision pipeline
# --------------------------------------------------------------------------- #
class Vision:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        cam = cfg["camera"]
        self.W = cam["width"]
        self.H = cam["height"]
        self._build_warp(cam)

        # Gap-bridging memory
        self._last_center = 0.0
        self._last_heading = 0.0
        self._gap_count = 0
        self._center_ema = 0.0
        self._ema_a = cfg["lane"]["center_ema"]

        # Debouncers for perception cues
        self.d_light = Debouncer(cfg["traffic_light"]["debounce_frames"])
        self.d_sign = Debouncer(cfg["sign"]["debounce_frames"])
        self.d_cross = Debouncer(cfg["crosswalk"]["debounce_frames"])

        # Keep the last overlay so main.py can save/stream it.
        self.overlay: Optional[np.ndarray] = None

    # ----- camera geometry ------------------------------------------------- #
    def _build_warp(self, cam):
        H, W = self.H, self.W
        rt, rb = cam["roi_top"], cam["roi_bottom"]
        rl, rr = cam["roi_left"], cam["roi_right"]
        self.roi = (int(rt * H), int(rb * H), int(rl * W), int(rr * W))
        roiH = self.roi[1] - self.roi[0]
        roiW = self.roi[3] - self.roi[2]
        self.out_w = cam["warp_out_w"]
        self.out_h = cam["warp_out_h"]
        src = np.float32([
            [cam["warp_top_left"]  * roiW, 0],
            [cam["warp_top_right"] * roiW, 0],
            [cam["warp_bot_right"] * roiW, roiH],
            [cam["warp_bot_left"]  * roiW, roiH],
        ])
        dst = np.float32([
            [0, 0], [self.out_w, 0],
            [self.out_w, self.out_h], [0, self.out_h],
        ])
        self.M = cv2.getPerspectiveTransform(src, dst)

    def _preprocess(self, frame):
        cam = self.cfg["camera"]
        if cam["rotate_180"]:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        if cam["flip_horizontal"]:
            frame = cv2.flip(frame, 1)
        t, b, l, r = self.roi
        roi = frame[t:b, l:r]
        warped = cv2.warpPerspective(roi, self.M, (self.out_w, self.out_h))
        return frame, warped

    # ----- white-line mask ------------------------------------------------- #
    def _lane_mask(self, warped):
        lc = self.cfg["lane"]
        gray = cv2.cvtColor(warped, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        if lc["use_adaptive_threshold"]:
            mask = cv2.adaptiveThreshold(
                gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY,
                lc["adaptive_block"] | 1, -lc["adaptive_C"])
        else:
            _, mask = cv2.threshold(gray, 0, 255,
                                    cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        # HSV white gate catches bright glare the adaptive step may blow out.
        hsv = cv2.cvtColor(warped, cv2.COLOR_BGR2HSV)
        white = cv2.inRange(
            hsv,
            np.array([0, 0, lc["white_v_min"]]),
            np.array([179, lc["white_s_max"], 255]))
        mask = cv2.bitwise_or(mask, white)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                np.ones((3, 3), np.uint8))
        return mask

    # ----- lane estimation with gap + width handling ----------------------- #
    def detect_lane(self, warped) -> LaneResult:
        lc = self.cfg["lane"]
        mask = self._lane_mask(warped)
        h, w = mask.shape
        res = LaneResult()

        # Column histogram of the lower half -> two dominant line bases.
        hist = np.sum(mask[h // 2:, :], axis=0).astype(np.float32)
        if hist.max() < 1:
            return self._bridge_gap(res)       # nothing visible this frame

        mid = w // 2
        left_base = int(np.argmax(hist[:mid])) if hist[:mid].max() > 0 else -1
        right_base = (mid + int(np.argmax(hist[mid:]))
                      if hist[mid:].max() > 0 else -1)

        # Sliding windows to trace each line upward.
        def trace(base):
            if base < 0:
                return None
            xs, ys = [], []
            margin = lc["window_margin_px"]
            cur = base
            win_h = h // lc["n_windows"]
            for i in range(lc["n_windows"]):
                y0 = h - (i + 1) * win_h
                y1 = h - i * win_h
                x0 = max(0, cur - margin)
                x1 = min(w, cur + margin)
                win = mask[y0:y1, x0:x1]
                col = np.sum(win, axis=0)
                if col.sum() > lc["min_pixels_recenter"] * 255:
                    cur = x0 + int(np.argmax(col))
                xs.append(cur)
                ys.append((y0 + y1) // 2)
            return np.array(xs, np.float32), np.array(ys, np.float32)

        left = trace(left_base)
        right = trace(right_base)

        exp_w = lc["lane_width_px"]
        tol = lc["lane_width_tolerance"]

        # Decide how to form a centerline given what we actually saw.
        center_x = None
        width_ratio = 1.0
        if left is not None and right is not None:
            obs_w = float(np.mean(right[0] - left[0]))
            width_ratio = obs_w / exp_w if exp_w else 1.0
            if (1 - tol) <= width_ratio <= (1 + tol):
                center_series = (left[0] + right[0]) / 2.0
            else:
                # One "line" is probably spurious; trust the stronger base side.
                if hist[:mid].max() >= hist[mid:].max():
                    center_series = left[0] + exp_w / 2.0
                else:
                    center_series = right[0] - exp_w / 2.0
            ys = left[1]
        elif left is not None:
            center_series = left[0] + exp_w / 2.0   # synthesize missing right
            ys = left[1]
            res.used_gap_bridge = True
        elif right is not None:
            center_series = right[0] - exp_w / 2.0  # synthesize missing left
            ys = right[1]
            res.used_gap_bridge = True
        else:
            return self._bridge_gap(res)

        # Lookahead point (where we aim) and the near point (where we are).
        la_idx = int(lc["lookahead_frac"] * (len(center_series) - 1))
        la_idx = max(1, min(len(center_series) - 1, la_idx))
        near_x = center_series[0]
        look_x = center_series[la_idx]

        # Cross-track error: image center vs near centerline, normalized.
        offset = (near_x - (w / 2.0)) / (w / 2.0)
        offset = float(np.clip(offset, -1.0, 1.0))

        # Heading: angle of the line from near point to lookahead point.
        dx = look_x - near_x
        dy = max(1.0, ys[0] - ys[la_idx])     # pixels upward
        heading = float(np.arctan2(dx, dy))

        # Curvature proxy from a quadratic fit (cheap, robust enough).
        try:
            fit = np.polyfit(ys, center_series, 2)
            curv = float(min(1.0, abs(fit[0]) * (h ** 2) / (w)))
        except Exception:
            curv = abs(heading) / (np.pi / 2)

        # EMA smoothing of the commanded center to avoid jerks.
        self._center_ema = (self._ema_a * offset
                            + (1 - self._ema_a) * self._center_ema)

        res.found = True
        res.offset = self._center_ema
        res.heading = heading
        res.curvature = curv
        res.width_ratio = width_ratio
        res.confidence = float(min(1.0, hist.max() / (h * 255 * 0.15)))

        # Refresh gap memory
        self._last_center = res.offset
        self._last_heading = res.heading
        self._gap_count = 0
        return res

    def _bridge_gap(self, res: LaneResult) -> LaneResult:
        """No usable line this frame: hold last heading for a bounded time."""
        self._gap_count += 1
        if self._gap_count <= self.cfg["lane"]["max_gap_frames"]:
            res.found = True
            res.offset = self._last_center
            res.heading = self._last_heading
            res.confidence = 0.25
            res.used_gap_bridge = True
        else:
            res.found = False
            res.confidence = 0.0
        return res

    # ----- traffic light --------------------------------------------------- #
    def detect_light(self, frame) -> LightResult:
        tc = self.cfg["traffic_light"]
        if not tc["enable"]:
            return LightResult()
        H, W = frame.shape[:2]
        y0, y1 = int(tc["roi_top"] * H), int(tc["roi_bottom"] * H)
        roi = frame[y0:y1, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        s, v = tc["s_min"], tc["v_min"]

        def area(h_ranges):
            m = None
            for (lo, hi) in h_ranges:
                part = cv2.inRange(hsv, np.array([lo, s, v]),
                                   np.array([hi, 255, 255]))
                m = part if m is None else cv2.bitwise_or(m, part)
            return int(cv2.countNonZero(m)), m

        red_a, _ = area([tc["red_h1"], tc["red_h2"]])
        grn_a, _ = area([tc["green_h"]])
        yel_a, _ = area([tc["yellow_h"]])

        best = max(("red", red_a), ("green", grn_a), ("yellow", yel_a),
                   key=lambda kv: kv[1])
        raw = best[0] if best[1] >= tc["min_blob_px"] else "none"
        color = self.d_light.update(raw) or "none"
        conf = min(1.0, best[1] / (tc["min_blob_px"] * 6.0))
        return LightResult(color=color, confidence=conf)

    # ----- stop / speed sign ---------------------------------------------- #
    def detect_sign(self, frame) -> SignResult:
        sc = self.cfg["sign"]
        if not sc["enable"]:
            return SignResult()
        H, W = frame.shape[:2]
        y0, y1 = int(sc["roi_top"] * H), int(sc["roi_bottom"] * H)
        if sc["roi_side"] == "right":
            x0, x1 = W // 2, W
        elif sc["roi_side"] == "left":
            x0, x1 = 0, W // 2
        else:
            x0, x1 = 0, W
        roi = frame[y0:y1, x0:x1]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        red = cv2.bitwise_or(
            cv2.inRange(hsv, np.array([0, sc["stop_red_s_min"], sc["stop_red_v_min"]]),
                        np.array([10, 255, 255])),
            cv2.inRange(hsv, np.array([160, sc["stop_red_s_min"], sc["stop_red_v_min"]]),
                        np.array([179, 255, 255])))
        red = cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(red, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        kind, area_best = "none", 0.0
        for c in cnts:
            a = cv2.contourArea(c)
            if a < sc["min_area_px"]:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            aspect = bw / float(bh + 1e-6)
            # Stop sign is near-square (octagon). Keep the shape test cheap.
            if 0.7 <= aspect <= 1.4 and a > area_best:
                kind, area_best = "stop", a
        raw = kind
        state = self.d_sign.update(raw) or "none"
        return SignResult(kind=state, area=area_best)

    # ----- zebra crossing -------------------------------------------------- #
    def detect_crosswalk(self, warped) -> CrosswalkResult:
        cc = self.cfg["crosswalk"]
        if not cc["enable"]:
            return CrosswalkResult()
        h, w = warped.shape[:2]
        y0 = int(cc["roi_top"] * h)
        y1 = int(cc["roi_bottom"] * h)
        roi = warped[y0:y1, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        _, bright = cv2.threshold(gray, cc["stripe_v_min"], 255,
                                  cv2.THRESH_BINARY)
        # Count bright horizontal bands via row-sum peaks.
        rowsum = np.sum(bright, axis=1) / 255.0
        thresh = 0.4 * w
        stripes, prev = 0, False
        for val in rowsum:
            on = val > thresh
            if on and not prev:
                stripes += 1
            prev = on
        present_raw = stripes >= cc["min_stripes"]
        state = self.d_cross.update(present_raw)
        present = bool(state) if state is not None else False
        return CrosswalkResult(present=present, stripes=stripes)

    # ----- vision obstacle blob ------------------------------------------- #
    def detect_blob(self, frame) -> BlobResult:
        """Big dark/low-texture mass low in the frame = something in the way.
        Pairs with ultrasonics; vision gives the left/center/right sector."""
        H, W = frame.shape[:2]
        roi = frame[int(0.5 * H):, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 60, 160)
        # Obstacle = region with strong edge density not matching thin lines.
        kernel = np.ones((7, 7), np.uint8)
        dense = cv2.dilate(edges, kernel)
        cnts, _ = cv2.findContours(dense, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        best_area, best_cx = 0.0, None
        for c in cnts:
            a = cv2.contourArea(c)
            if a < 0.03 * roi.shape[0] * roi.shape[1]:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            if bh < 0.25 * roi.shape[0]:
                continue
            if a > best_area:
                best_area, best_cx = a, x + bw / 2.0
        if best_cx is None:
            return BlobResult()
        third = W / 3.0
        sector = "L" if best_cx < third else ("R" if best_cx > 2 * third else "C")
        return BlobResult(present=True, sector=sector, area=best_area)

    # ----- one-shot perception for the navigator --------------------------- #
    def process(self, frame, want_overlay=False):
        full, warped = self._preprocess(frame)
        lane = self.detect_lane(warped)
        light = self.detect_light(full)
        sign = self.detect_sign(full)
        cross = self.detect_crosswalk(warped)
        blob = self.detect_blob(full)
        if want_overlay:
            self.overlay = self._make_overlay(full, warped, lane, light,
                                              sign, cross, blob)
        return lane, light, sign, cross, blob

    def _make_overlay(self, full, warped, lane, light, sign, cross, blob):
        ov = full.copy()
        txt = [
            f"lane:{lane.found} off:{lane.offset:+.2f} hd:{lane.heading:+.2f} "
            f"curv:{lane.curvature:.2f} gap:{lane.used_gap_bridge}",
            f"light:{light.color}({light.confidence:.2f}) sign:{sign.kind} "
            f"cross:{cross.present}({cross.stripes}) blob:{blob.sector}",
        ]
        for i, t in enumerate(txt):
            cv2.putText(ov, t, (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 0), 1, cv2.LINE_AA)
        # center guide
        cv2.line(ov, (ov.shape[1] // 2, ov.shape[0]),
                 (int(ov.shape[1] / 2 * (1 + lane.offset)),
                  int(ov.shape[0] * 0.6)), (0, 128, 255), 2)
        return ov
