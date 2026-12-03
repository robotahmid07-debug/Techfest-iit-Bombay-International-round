"""Pinhole-camera ground renderer for calibration / full-pipeline tests."""
import math, numpy as np, cv2

RES = 0.002   # ground texture metres/pixel

class Ground:
    def __init__(self, x_range=(-0.9, 0.9), y_range=(-0.2, 3.5), road=48):
        self.x0, self.x1 = x_range; self.y0, self.y1 = y_range
        self.W = int((self.x1 - self.x0) / RES); self.H = int((self.y1 - self.y0) / RES)
        self.img = np.full((self.H, self.W, 3), road, np.uint8)
    def px(self, X, Y):
        return int((X - self.x0) / RES), int((self.y1 - Y) / RES)
    def rect(self, xa, ya, xb, yb, col):
        a = self.px(xa, yb); b = self.px(xb, ya)
        cv2.rectangle(self.img, a, b, col, -1)
    def hline(self, y, xa, xb, thick, col=(235, 235, 235)):
        self.rect(xa, y - thick / 2, xb, y + thick / 2, col)
    def vline(self, x, ya, yb, thick, col=(235, 235, 235), dash=None):
        if dash is None:
            self.rect(x - thick / 2, ya, x + thick / 2, yb, col)
        else:
            y = ya
            while y < yb:
                self.rect(x - thick / 2, y, x + thick / 2, min(yb, y + dash), col); y += 2 * dash
    def chessboard(self, y_near, cols=7, rows=6, sq=0.05):
        x_start = -cols * sq / 2
        for j in range(rows):
            for i in range(cols):
                if (i + j) % 2 == 0:
                    self.rect(x_start + i * sq, y_near + j * sq, x_start + (i + 1) * sq, y_near + (j + 1) * sq, (240, 240, 240))
    def circle_arc(self, cx, cy, r, a0, a1, thick, col=(235, 235, 235)):
        a = np.linspace(a0, a1, 400)
        pts = np.array([self.px(cx + r * math.cos(t), cy + r * math.sin(t)) for t in a], np.int32)
        cv2.polylines(self.img, [pts.reshape(-1, 1, 2)], False, col, max(1, int(thick / RES)), cv2.LINE_AA)

class Cam:
    def __init__(self, f=520.0, W=640, H=480, h=0.14, pitch_deg=20.0, x=0.0, y=0.0, yaw_deg=0.0):
        self.f, self.W, self.H, self.h = f, W, H, h
        self.th = math.radians(pitch_deg); self.x, self.y = x, y; self.psi = math.radians(yaw_deg)
    def render(self, ground: Ground, sky=(150, 150, 150)):
        W, H, f = self.W, self.H, self.f
        u, v = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
        xc, yc = (u - W / 2) / f, (v - H / 2) / f
        th = self.th
        # ray = xc*right + yc*down + forward  (yaw 0)
        rx = xc
        ry = yc * (-math.sin(th)) + math.cos(th)
        rz = yc * (-math.cos(th)) - math.sin(th)
        c, s = math.cos(self.psi), math.sin(self.psi)             # yaw: rotate in XY (ccw positive)
        wx = c * rx - s * ry; wy = s * rx + c * ry
        ok = rz < -1e-6
        t = np.where(ok, self.h / -np.where(ok, rz, -1), 0)
        X = self.x + t * wx; Y = self.y + t * wy
        mx = ((X - ground.x0) / RES).astype(np.float32)
        my = ((ground.y1 - Y) / RES).astype(np.float32)
        out = cv2.remap(ground.img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(48, 48, 48))
        out[~ok] = sky
        return out
