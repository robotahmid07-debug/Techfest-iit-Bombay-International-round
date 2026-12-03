"""
calibration.py - automatic camera <-> road calibration from the START-area chessboard.

Track spec: a 7x6 grid of 5 cm squares (=> 6x5 INNER corners), spanning the lane width,
lying flat on the road 56 cm after the start rectangle.

What this does (single flat view is enough for the road plane):
  1. find the inner corners (findChessboardCornersSB, classic detector as fallback),
  2. fit the image -> ground homography with the known 5 cm grid,
  3. build the bird's-eye matrix M (image -> BEV pixels) at a FIXED scale
     (ppm = lane_width_px / lane_width_m), with the BEV axes aligned to the CAMERA's forward
     direction (so a car that is a bit crooked in the start box still gets a straight BEV),
  4. validate (reprojection error, geometry, field of view) and persist to a JSON file.
If the board is not seen, nothing changes: the caller keeps the static warp from config.yaml
(or the last saved calibration).

BEV convention (matches vision.py / navigator.py):
  u = W/2 + lateral_m * ppm          (right = +)
  v = (H-1) - forward_m * ppm        (bottom row = ground point under the bottom-centre pixel)
"""

from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass
class CalibResult:
    ok: bool
    M: Optional[np.ndarray] = None          # 3x3, image px -> BEV px
    rms_mm: float = 0.0
    pattern: Tuple[int, int] = (0, 0)
    msg: str = ""
    frame_wh: Tuple[int, int] = (0, 0)
    top_v_frac: float = 1.0                 # image row (fraction of H) of the BEV top-centre
    d0_m: float = 0.0                       # BEV bottom row is this far beyond the image-bottom ground point
    corners: Optional[np.ndarray] = None    # (N,1,2) for the overlay


class BoardCalibrator:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        cc = self.cc = cfg["calibration"]
        self.cols, self.rows = int(cc["inner_cols"]), int(cc["inner_rows"])     # across lane, along lane
        self.sq = float(cc["square_m"])
        lc = cfg["lane"]
        self.ppm = float(lc["lane_width_px"]) / float(lc["lane_width_m"])
        self.out_w, self.out_h = int(cfg["camera"]["warp_out_w"]), int(cfg["camera"]["warp_out_h"])
        self.result: Optional[CalibResult] = None
        self.attempts = 0

    # ---- detection ------------------------------------------------------ #
    def _find(self, gray: np.ndarray):
        flags_sb = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
        for pat in ((self.cols, self.rows), (self.rows, self.cols)):          # board may be rotated
            try:
                ok, c = cv2.findChessboardCornersSB(gray, pat, flags_sb)
            except Exception:
                ok, c = False, None
            if ok:
                return pat, c
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
        for pat in ((self.cols, self.rows), (self.rows, self.cols)):
            ok, c = cv2.findChessboardCorners(gray, pat, flags)
            if ok:
                c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
                return pat, c
        return None, None

    @staticmethod
    def _grid(c: np.ndarray, pat: Tuple[int, int]) -> np.ndarray:
        """Return corners as grid[row][col] with row 0 = NEAREST to the camera, col 0 = left."""
        n_x, n_y = pat
        g = c.reshape(n_y, n_x, 2).copy()
        if g[0, 0, 1] < g[-1, 0, 1]:                  # row 0 is the far row -> flip rows
            g = g[::-1]
        if g[0, 0, 0] > g[0, -1, 0]:                  # col 0 is on the right -> flip cols
            g = g[:, ::-1]
        return g

    def _saddles(self, gray: np.ndarray, thr_rel: float):
        g = gray.astype(np.float32) / 255.0
        R = None
        for sig in (1.5, 2.5):
            b = cv2.GaussianBlur(g, (0, 0), sig)
            ixx = cv2.Sobel(b, cv2.CV_32F, 2, 0, ksize=3)
            iyy = cv2.Sobel(b, cv2.CV_32F, 0, 2, ksize=3)
            ixy = cv2.Sobel(b, cv2.CV_32F, 1, 1, ksize=3)
            r = -(ixx * iyy - ixy * ixy) * sig ** 4
            R = r if R is None else np.maximum(R, r)
        mx = float(R.max())
        if mx <= 1e-4:
            return np.zeros((0, 2), np.float32), np.zeros(0, np.float32)
        nms = (R == cv2.dilate(R, np.ones((7, 7), np.uint8))) & (R > thr_rel * mx)
        ys, xs = np.nonzero(nms)
        return np.stack([xs, ys], 1).astype(np.float32), R[ys, xs]

    def _grow_lattice(self, P: np.ndarray):
        """Grow the largest regular lattice (integer coords) from X-corner candidates.
        Only the lattice STRUCTURE is used (5 cm spacing, both axes) - the board's own labelling
        is irrelevant because the BEV is built relative to the camera, not to the board."""
        n = len(P)
        if n < 9:
            return None
        D = np.sqrt(np.sum((P[:, None, :] - P[None, :, :]) ** 2, axis=2)) + np.eye(n) * 1e9
        best = None
        order = np.argsort(np.sum(np.sort(D, axis=1)[:, :4], axis=1))      # tight neighbourhoods first
        for s in order[:30]:
            nb = np.argsort(D[s])[:6]
            vecs = [P[k] - P[s] for k in nb]
            # lattice basis: most horizontal & most vertical short neighbour vectors
            hv = sorted(vecs, key=lambda v: abs(v[1]) / (abs(v[0]) + 1e-6))
            a = hv[0] if hv[0][0] > 0 else -hv[0]
            vv_ = sorted(vecs, key=lambda v: abs(v[0]) / (abs(v[1]) + 1e-6))
            b = vv_[0] if vv_[0][1] < 0 else -vv_[0]
            if np.linalg.norm(a) < 4 or np.linalg.norm(b) < 4:
                continue
            if abs(float(a[0] * b[1] - a[1] * b[0])) < 0.3 * np.linalg.norm(a) * np.linalg.norm(b):
                continue
            grid = {(0, 0): int(s)}
            used = {int(s)}
            frontier = [(0, 0)]
            while frontier:
                i, j = frontier.pop()
                p = P[grid[(i, j)]]
                for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    q = (i + di, j + dj)
                    if q in grid:
                        continue
                    prev = (i - di, j - dj)                         # extrapolate the local step
                    if prev in grid:
                        step = p - P[grid[prev]]
                    else:
                        step = (a if di else b) * (di + dj)
                        step = np.asarray(step, np.float32)
                    pred = p + step
                    tol = 0.32 * float(np.linalg.norm(step))
                    d = np.linalg.norm(P - pred, axis=1)
                    k = int(np.argmin(d))
                    if d[k] <= tol and k not in used:
                        grid[q] = k; used.add(k); frontier.append(q)
            if best is None or len(grid) > len(best):
                best = grid
        if best is None or len(best) < 12:
            return None
        ii = [k[0] for k in best]; jj = [k[1] for k in best]
        if max(ii) - min(ii) < 3 or max(jj) - min(jj) < 3:
            return None
        best = self._refine_lattice(P, best)
        if best is None:
            return None
        return self._board_window(best)

    def _board_window(self, grid: dict):
        """Real board = cols x rows inner corners. A lattice that spans more is contaminated by
        false saddles (lane-line junctions, road texture): keep only the densest board-sized window."""
        wi, wj = self.cols + 1, self.rows + 1                     # +1 slack for an outer corner
        ii = [k[0] for k in grid]; jj = [k[1] for k in grid]
        if max(ii) - min(ii) + 1 <= wi and max(jj) - min(jj) + 1 <= wj:
            return grid
        best = None
        for i0 in range(min(ii), max(ii) - wi + 2 if max(ii) - min(ii) + 1 > wi else min(ii) + 1):
            for j0 in range(min(jj), max(jj) - wj + 2 if max(jj) - min(jj) + 1 > wj else min(jj) + 1):
                sub = {k: v for k, v in grid.items() if i0 <= k[0] < i0 + wi and j0 <= k[1] < j0 + wj}
                if best is None or len(sub) > len(best):
                    best = sub
        if best is None or len(best) < 12:
            return None
        return best

    @staticmethod
    def _refine_lattice(P: np.ndarray, grid: dict):
        """The local-extrapolation growth tolerates ~1/3 square of drift. Re-fit a homography
        (lattice coords -> image) and re-assign every node from the PREDICTION with a tight gate:
        drops false saddles (line/board junctions), keeps the true X-corners."""
        keys = list(grid.keys())
        for _ in range(4):
            src = np.array(keys, np.float64)
            dst = np.array([P[grid[k]] for k in keys], np.float64)
            if len(src) < 8:
                return grid if len(grid) >= 12 else None
            Hl, inl = cv2.findHomography(src, dst, cv2.RANSAC, 2.0)
            if Hl is None:
                return None
            ii = [k[0] for k in keys]; jj = [k[1] for k in keys]
            new = {}
            used = set()
            for i in range(min(ii) - 1, max(ii) + 2):
                for j in range(min(jj) - 1, max(jj) + 2):
                    p = cv2.perspectiveTransform(np.array([[[i, j]]], np.float64), Hl)[0, 0]
                    pe = cv2.perspectiveTransform(np.array([[[i + 1, j]]], np.float64), Hl)[0, 0]
                    pf = cv2.perspectiveTransform(np.array([[[i, j + 1]]], np.float64), Hl)[0, 0]
                    step = min(np.linalg.norm(pe - p), np.linalg.norm(pf - p))
                    d = np.linalg.norm(P - p, axis=1)
                    k = int(np.argmin(d))
                    if d[k] <= 0.14 * step and k not in used:
                        new[(i, j)] = k; used.add(k)
            if len(new) < 12:
                return grid if len(grid) >= 12 else None
            if set(new.keys()) == set(keys):
                grid = new
                break
            grid, keys = new, list(new.keys())
        return grid

    def _find_saddle_board(self, gray: np.ndarray):
        """Fallback for a board printed on a BLACK road (no white quiet zone, so the classic
        corner detectors fail). A wrong lattice cannot pass the residual check => safe failure.
        Small/far boards (squares ~10 px) are also tried at 2x so the saddle filter has room."""
        thr = (0.20, 0.12, 0.30, 0.08)[self.attempts % 4]                # vary per attempt
        best = None
        for scale in (1.0, 2.0, 3.0):
            g = gray if scale == 1.0 else cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
            P, w = self._saddles(g, thr)
            grid = self._grow_lattice(P)
            if grid is None:
                continue
            if scale != 1.0:
                P = (P + 0.5) / scale - 0.5
            if best is None or len(grid) > len(best[1]):
                best = (P, grid)
        if best is None:
            return None, None
        P, grid = best
        img = np.array([P[k] for k in grid.values()], np.float32).reshape(-1, 1, 2)
        try:
            img = cv2.cornerSubPix(gray, img, (3, 3), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.02))
        except Exception:
            pass
        obj = np.array([[i * self.sq, j * self.sq] for (i, j) in grid.keys()], np.float64)
        return img.reshape(-1, 2).astype(np.float64), obj

    def _pose_homography(self, img, obj, W, H):
        """Image->ground homography from a PnP pose with the intrinsics taken from camera.hfov_deg."""
        try:
            hf = float(self.cfg["camera"]["hfov_deg"])
            f = (W / 2.0) / math.tan(math.radians(hf / 2.0))
            K = np.array([[f, 0, W / 2.0], [0, f, H / 2.0], [0, 0, 1.0]])
            obj3 = np.hstack([obj, np.zeros((len(obj), 1))]).astype(np.float64)
            ok, rv, tv = cv2.solvePnP(obj3, img.astype(np.float64).reshape(-1, 1, 2), K, None,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                return None
            R, _ = cv2.Rodrigues(rv)
            Hm = K @ np.column_stack([R[:, 0], R[:, 1], tv.reshape(3)])
            Hg = np.linalg.inv(Hm)
            return Hg / Hg[2, 2]
        except Exception:
            return None

    # ---- solve ---------------------------------------------------------- #
    def solve(self, frame_bgr: np.ndarray) -> CalibResult:
        self.attempts += 1
        H_img, W_img = frame_bgr.shape[:2]
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        pat, c = self._find(gray)
        if pat is not None:
            g = self._grid(c, pat)
            n_x, n_y = pat
            # ground coordinates (metres): X to the right, Y forward, origin = near-left inner corner
            obj = np.array([[i * self.sq, j * self.sq] for j in range(n_y) for i in range(n_x)], np.float64)
            img = g.reshape(-1, 2).astype(np.float64)
            how = "corners"
        else:
            img, obj = self._find_saddle_board(gray)
            if img is None:
                return CalibResult(False, msg="board not found", frame_wh=(W_img, H_img))
            pat, c, how = (self.cols, self.rows), None, "saddles"
        Hg, inl = cv2.findHomography(img, obj, cv2.RANSAC, 0.012)       # 12 mm gate: drops mislabelled points
        if Hg is None or inl is None or int(inl.sum()) < 12:
            return CalibResult(False, msg="homography failed", frame_wh=(W_img, H_img))
        keep = inl.ravel().astype(bool)
        img, obj = img[keep], obj[keep]
        Hg, _ = cv2.findHomography(img, obj, 0)
        pr = cv2.perspectiveTransform(img.reshape(-1, 1, 2), Hg).reshape(-1, 2)
        rms_mm = float(np.sqrt(np.mean(np.sum((pr - obj) ** 2, axis=1)))) * 1000.0
        # trimmed refit: corners next to the lane lines / board edge are the least accurate - drop
        # the worst ones while the fit is poor and enough points remain
        for _ in range(8):
            if rms_mm <= 1.5 or len(img) <= 14:
                break
            res_ = np.linalg.norm(pr - obj, axis=1)
            keep2 = res_ <= np.sort(res_)[int(0.8 * len(res_)) - 1]
            if keep2.all():
                break
            img, obj = img[keep2], obj[keep2]
            Hg, _ = cv2.findHomography(img, obj, 0)
            pr = cv2.perspectiveTransform(img.reshape(-1, 1, 2), Hg).reshape(-1, 2)
            rms_mm = float(np.sqrt(np.mean(np.sum((pr - obj) ** 2, axis=1)))) * 1000.0
        span = np.ptp(obj, axis=0)
        if rms_mm < 0.05 or span[0] < 3 * self.sq or span[1] < 3 * self.sq:
            return CalibResult(False, msg="degenerate point set", frame_wh=(W_img, H_img))
        if self.cc.get("use_intrinsics", True):
            # A free 8-DOF homography fitted to a SMALL board is noise-sensitive when extrapolated
            # to the whole lane. With the camera's field of view known, the plane pose has only
            # ~4 real DOF (pitch, roll, height + board position) -> far better conditioned.
            Hp = self._pose_homography(img, obj, W_img, H_img)
            if Hp is not None:
                pp = cv2.perspectiveTransform(img.reshape(-1, 1, 2), Hp).reshape(-1, 2)
                rms_p = float(np.sqrt(np.mean(np.sum((pp - obj) ** 2, axis=1)))) * 1000.0
                if rms_p <= max(3.0 * rms_mm, 3.0):
                    Hg, rms_mm, how = Hp, rms_p, how + "+pose"
        if rms_mm > self.cc["max_rms_mm"]:
            return CalibResult(False, rms_mm=rms_mm, pattern=pat, msg=f"fit too poor ({rms_mm:.1f} mm)",
                               frame_wh=(W_img, H_img))

        def ground(u, v):
            p = cv2.perspectiveTransform(np.array([[[u, v]]], np.float64), Hg)[0, 0]
            return p

        p_bot = ground(W_img / 2.0, H_img - 1.0)
        p_mid = ground(W_img / 2.0, 0.55 * H_img)
        f = p_mid - p_bot
        nf = float(np.linalg.norm(f))
        if nf < 1e-3:
            return CalibResult(False, msg="degenerate geometry", frame_wh=(W_img, H_img))
        f /= nf                                         # camera forward direction on the ground
        r = np.array([f[1], -f[0]])                     # right-hand side
        # board must be ahead of the camera's bottom edge and roughly where we expect
        board_c = obj.mean(axis=0)
        if float(np.dot(board_c - p_bot, f)) < 0.0:
            return CalibResult(False, msg="board behind image bottom?", frame_wh=(W_img, H_img))
        Wb, Hb = self.out_w, self.out_h
        Hinv = np.linalg.inv(Hg)
        margin = self.cc["fov_margin_px"]

        def to_img(G):
            p = Hinv @ np.array([G[0], G[1], 1.0])
            return p[:2] / p[2]

        def inside(p):
            return (margin <= p[0] <= W_img - margin) and (margin <= p[1] <= H_img - margin)

        # BEV bottom row: nearest ground distance where the lane (+/- lat_need) is fully in view
        need = self.cc["lat_need_m"]
        d0 = None
        for d in np.arange(0.0, 1.5, 0.01):
            base = p_bot + d * f
            if inside(to_img(base - need * r)) and inside(to_img(base + need * r)):
                d0 = float(d)
                break
        if d0 is None:
            return CalibResult(False, rms_mm=rms_mm, pattern=pat, msg="lane not visible near the car "
                               "(camera too low / too narrow)", frame_wh=(W_img, H_img))
        if d0 > float(self.cc.get("max_d0_m", 0.65)):
            return CalibResult(False, rms_mm=rms_mm, pattern=pat, frame_wh=(W_img, H_img),
                               msg=f"implausible geometry (BEV would start {d0:.2f} m ahead)")
        p0 = p_bot + d0 * f
        # ground (X,Y) -> BEV px  (3x3 affine)
        A = np.array([
            [self.ppm * r[0], self.ppm * r[1], Wb / 2.0 - self.ppm * float(np.dot(r, p0))],
            [-self.ppm * f[0], -self.ppm * f[1], (Hb - 1.0) + self.ppm * float(np.dot(f, p0))],
            [0.0, 0.0, 1.0]])
        M = A @ Hg
        top = to_img(p0 + (Hb - 1.0) / self.ppm * f)
        top_v = float(top[1] / H_img)
        if not (0.0 <= top[0] <= W_img) or top_v < self.cc["min_top_v_frac"]:
            return CalibResult(False, rms_mm=rms_mm, pattern=pat, msg="BEV far end too close to the horizon "
                               f"(row {top_v:.2f}H): lower the BEV height or tilt the camera down", frame_wh=(W_img, H_img))
        return CalibResult(True, M=M, rms_mm=rms_mm, pattern=pat, msg=f"ok ({how})", frame_wh=(W_img, H_img),
                           top_v_frac=top_v, corners=c, d0_m=d0)

    def try_frame(self, frame_bgr: np.ndarray) -> CalibResult:
        res = self.solve(frame_bgr)
        if res.ok:
            self.result = res
        return res

    # ---- persistence ---------------------------------------------------- #
    @staticmethod
    def save(path: str, res: CalibResult) -> bool:
        try:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            with open(path, "w") as f:
                json.dump({"M": res.M.tolist(), "frame_wh": list(res.frame_wh), "rms_mm": res.rms_mm,
                           "pattern": list(res.pattern), "top_v_frac": res.top_v_frac, "d0_m": res.d0_m,
                           "saved": time.strftime("%Y-%m-%d %H:%M:%S")}, f, indent=1)
            return True
        except Exception:
            return False

    @staticmethod
    def load(path: str, frame_wh: Tuple[int, int]) -> Optional[CalibResult]:
        try:
            with open(path) as f:
                d = json.load(f)
            if tuple(d["frame_wh"]) != tuple(frame_wh):
                return None
            return CalibResult(True, np.array(d["M"], np.float64), d.get("rms_mm", 0.0),
                               tuple(d.get("pattern", (0, 0))), "loaded " + d.get("saved", ""),
                               tuple(d["frame_wh"]), d.get("top_v_frac", 1.0), float(d.get("d0_m", 0.0)), None)
        except Exception:
            return None
