#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
（從專案根目錄的 red_dot_switch.py 複製過來給 vacuum_vision 用；改動只有 Dot 多一個 bbox 欄位，
  用來判斷紅色區塊有沒有被畫面邊緣切到。改辨識演算法時兩邊要一起改。）

red_dot_switch.py — 辨識紅色圓點，「夠近」時關閉開關（樹莓派 GPIO）

方法（不需要訓練資料）：
  1. 縮圖 + 模糊去雜訊 → 轉 HSV，取紅色範圍（H 軸頭尾兩段：0~10 與 165~179）
  2. 形態學開/閉運算清雜點、補小洞
  3. 每個紅色區塊做檢查：像不像橢圓、短長軸比、凸度、實心、平均飽和度、相對亮度
     （斜看的圓會變橢圓，所以用橢圓擬合；黑板上的暗紅反光靠相對亮度排除）
  4. 紅點大小 = 橢圓長軸 ÷ 畫面寬度。超過 trigger_size 才算「夠近」
  5. 最近 5 幀中有 3 幀「夠近」才觸發，避免單幀誤判
  6. 觸發後透過 gpiozero 把 GPIO 腳位關掉（接繼電器 / MOSFET / 馬達驅動 STBY 等）
  7. 紅點離開（看不到、或退到太遠）超過 release_sec 秒 → 開關自動恢復 ON

用法：
  python3 red_dot_switch.py --image a.jpg b.jpg  # 用照片測試，輸出標註結果圖
  python3 red_dot_switch.py --list-cameras       # 列出可用相機（各存一張預覽圖）
  python3 red_dot_switch.py                      # 正式執行（無螢幕也可）
  python3 red_dot_switch.py --show               # OpenCV 視窗顯示（空白鍵拍照）
  python3 red_dot_switch.py --tune               # 滑桿調門檻
  python3 red_dot_switch.py --trigger 0.18       # 觸發大小（紅點直徑佔畫面寬度比例）
  網頁介面請用 red_dot_ui.py（放在同一個資料夾）

需要的套件：
  樹莓派：sudo apt install python3-opencv python3-picamera2 python3-gpiozero
  Mac  ：pip install opencv-python
"""

import argparse
import collections
import os
import sys
import time
from dataclasses import dataclass, field
from typing import List, Optional

import cv2
import numpy as np


# =====================================================================
# 參數
# =====================================================================
@dataclass
class Params:
    # ---- 相機 ----
    camera: str = "auto"            # "auto" | "picamera2" | "usb"
    usb_index: int = 0
    frame_size: tuple = (640, 480)
    proc_width: int = 480           # 處理前縮到這個寬度（越小越快，但遠處紅點會糊在一起）

    # ---- 紅色 HSV 範圍（OpenCV：H 0~179，S/V 0~255）----
    h_low_max: int = 10             # 紅色區段 1：H = 0 ~ h_low_max
    h_high_min: int = 165           # 紅色區段 2：H = h_high_min ~ 179
    s_min: int = 90                 # 飽和度下限：畫面偏灰/過曝時調低（太低白板會被當紅色）
    v_min: int = 40                 # 亮度下限：環境暗時調低

    # ---- 雜訊處理 ----
    open_k: int = 3                 # 開運算 kernel（去小雜點）
    close_k: int = 3                # 閉運算 kernel（補小洞）；太大會讓相鄰兩個紅點黏在一起
    close_iter: int = 1

    # ---- 形狀 / 顏色過濾 ----
    min_area_ratio: float = 0.001   # 紅色區塊至少佔畫面多少比例
    min_axis_ratio: float = 0.45    # 短軸/長軸，越小代表允許越斜的視角
    ellipse_fit_min: float = 0.75   # 輪廓面積 / 擬合橢圓面積
    ellipse_fit_max: float = 1.20
    min_solidity: float = 0.85      # 輪廓面積 / 凸包面積
    min_fill: float = 0.75          # 輪廓內部真的是紅色的比例（排除空心紅圈）
    min_mean_s: int = 140           # 區塊平均飽和度下限（偏色的地板、椅子較淡）
    min_rel_v: float = 0.35         # 區塊平均亮度 / 畫面亮部亮度（黑板上的暗紅反光很低）

    # ---- 距離（用大小判斷）----
    trigger_size: float = 0.18      # 紅點直徑 ≥ 畫面寬度的 18% 才算夠近

    # ---- 觸發邏輯 ----
    confirm_window: int = 5         # 看最近幾幀
    confirm_hits: int = 3           # 其中幾幀「夠近」才觸發
    latch: bool = False             # False：紅點離開後自動恢復 ON；True：關掉後一直保持關閉
    release_sec: float = 3.0        # 連續幾秒沒看到「夠近的紅點」才把開關打開（避免閃爍）

    # ---- 開關（GPIO）----
    switch_pin: int = 17            # BCM 編號（GPIO17 = 實體第 11 腳）
    active_high: bool = True        # 低電位觸發的繼電器模組請設 False（或 --active-low）


@dataclass
class Dot:
    center: tuple                   # (x, y)，原始影像座標
    axes: tuple                     # fitEllipse 的 (寬, 高)，原始影像座標（與 angle 搭配畫圖用）
    angle: float
    size: float                     # 長軸 / 畫面寬度（≈ 紅點直徑佔畫面寬度比例）
    area_ratio: float
    axis_ratio: float
    ellipse_fit: float
    solidity: float
    fill: float
    mean_s: float
    rel_v: float
    ok: bool = False
    near: bool = False
    reason: str = ""
    bbox: tuple = (0, 0, 0, 0)      # (x, y, w, h)，原始影像座標


@dataclass
class Result:
    state: str                      # "none" 沒紅點 | "far" 有紅點但太遠 | "near" 夠近
    best: Optional[Dot]             # 最大的紅點
    dots: List[Dot]                 # 通過檢查的紅點（大到小）
    cands: List[Dot]                # 所有候選（含被排除的）
    mask: np.ndarray = field(repr=False)


# =====================================================================
# 影像處理
# =====================================================================
def make_red_mask(bgr, p: Params):
    """回傳 (紅色二值遮罩, HSV 影像)。"""
    blur = cv2.GaussianBlur(bgr, (5, 5), 0)
    hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
    m1 = cv2.inRange(hsv, (0, p.s_min, p.v_min), (p.h_low_max, 255, 255))
    m2 = cv2.inRange(hsv, (p.h_high_min, p.s_min, p.v_min), (179, 255, 255))
    mask = cv2.bitwise_or(m1, m2)
    if p.open_k > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.open_k, p.open_k))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    if p.close_k > 1 and p.close_iter > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.close_k, p.close_k))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=p.close_iter)
    return mask, hsv


def analyze(bgr, p: Params) -> Result:
    """找紅色圓點並判斷距離狀態。"""
    h, w = bgr.shape[:2]
    scale = min(1.0, p.proc_width / w)
    small = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else bgr
    mask, hsv = make_red_mask(small, p)

    sh, sw = mask.shape
    min_area = p.min_area_ratio * sh * sw
    v_ref = max(1.0, float(np.percentile(hsv[::4, ::4, 2], 95)))   # 畫面亮部亮度
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

    cands = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or len(c) < 5:
            continue
        (ex, ey), (d1, d2), ang = cv2.fitEllipse(c)
        major, minor = max(d1, d2), min(d1, d2)
        if major <= 1 or minor <= 1:
            continue
        axis_ratio = minor / major
        ellipse_fit = area / (np.pi * major * minor / 4.0)
        hull_area = cv2.contourArea(cv2.convexHull(c))
        solidity = area / hull_area if hull_area > 0 else 0.0

        x, y, bw, bh = cv2.boundingRect(c)
        roi = np.zeros((bh, bw), np.uint8)
        cv2.drawContours(roi, [c - [x, y]], -1, 255, thickness=-1)
        inside = cv2.countNonZero(roi)
        fill = cv2.countNonZero(cv2.bitwise_and(mask[y:y + bh, x:x + bw], roi)) / inside if inside else 0.0
        mean_s, mean_v = cv2.mean(hsv[y:y + bh, x:x + bw], mask=roi)[1:3]
        rel_v = mean_v / v_ref

        reasons = []
        if axis_ratio < p.min_axis_ratio:
            reasons.append("thin")
        if not (p.ellipse_fit_min <= ellipse_fit <= p.ellipse_fit_max):
            reasons.append("not-ellipse")
        if solidity < p.min_solidity:
            reasons.append("concave")
        if fill < p.min_fill:
            reasons.append("hollow")
        if mean_s < p.min_mean_s:
            reasons.append("pale")
        if rel_v < p.min_rel_v:
            reasons.append("dark")

        size = major / sw
        ok = not reasons
        cands.append(Dot(
            center=(ex / scale, ey / scale), axes=(d1 / scale, d2 / scale), angle=ang,
            size=size, area_ratio=area / (sh * sw), axis_ratio=axis_ratio,
            ellipse_fit=ellipse_fit, solidity=solidity, fill=fill,
            mean_s=mean_s, rel_v=rel_v, ok=ok, near=ok and size >= p.trigger_size,
            reason=",".join(reasons), bbox=(x / scale, y / scale, bw / scale, bh / scale)))

    dots = sorted([d for d in cands if d.ok], key=lambda d: d.size, reverse=True)
    best = dots[0] if dots else None
    state = "none" if best is None else ("near" if best.near else "far")
    return Result(state, best, dots, cands, mask)


# 舊版相容
def find_red_dots(bgr, p: Params):
    r = analyze(bgr, p)
    return r.dots, r.cands, r.mask, None


# =====================================================================
# 畫圖
# =====================================================================
COLOR_NEAR = (0, 220, 0)
COLOR_FAR = (0, 210, 255)
COLOR_REJ = (170, 170, 170)


def _dashed_circle(img, center, r, color, thick):
    for a in range(0, 360, 20):
        cv2.ellipse(img, center, (r, r), 0, a, a + 11, color, thick, cv2.LINE_AA)


def draw_result(bgr, res: Result, p: Params, out_w=None, switch_on=None, fps=None,
                show_rejected=True, banner=True):
    h, w = bgr.shape[:2]
    k = (out_w / w) if out_w else 1.0
    out = cv2.resize(bgr, (int(round(w * k)), int(round(h * k))), interpolation=cv2.INTER_AREA) \
        if k != 1.0 else bgr.copy()
    W = out.shape[1]
    t = max(1, round(W / 480))
    fs = max(0.4, W / 1100)

    for d in res.cands:
        if not d.ok and not show_rejected:
            continue
        c = (int(d.center[0] * k), int(d.center[1] * k))
        axes = (max(1, int(d.axes[0] * k / 2)), max(1, int(d.axes[1] * k / 2)))
        if d.ok:
            color = COLOR_NEAR if d.near else COLOR_FAR
            cv2.ellipse(out, c, axes, d.angle, 0, 360, color, 2 * t + (1 if d.near else 0), cv2.LINE_AA)
            label = f"{'NEAR' if d.near else 'FAR'} {d.size * 100:.1f}%"
            if not d.near and d is res.best:
                # 虛線圓：紅點要長到這麼大才會觸發
                _dashed_circle(out, c, int(p.trigger_size * W / 2), COLOR_FAR, t)
        else:
            color = COLOR_REJ
            cv2.ellipse(out, c, axes, d.angle, 0, 360, color, t, cv2.LINE_AA)
            label = f"x {d.reason}"
        ty = max(int(18 * fs * 1.5), c[1] - max(axes) - 6)
        cv2.putText(out, label, (c[0] - max(axes), ty), cv2.FONT_HERSHEY_SIMPLEX, fs, (0, 0, 0), t + 2, cv2.LINE_AA)
        cv2.putText(out, label, (c[0] - max(axes), ty), cv2.FONT_HERSHEY_SIMPLEX, fs, color, t, cv2.LINE_AA)

    if banner:
        txt = {"none": "NO RED DOT", "far": "RED DOT: TOO FAR", "near": "RED DOT: CLOSE"}[res.state]
        col = {"none": (90, 90, 90), "far": (0, 150, 220), "near": (0, 0, 210)}[res.state]
        lines = [txt]
        if res.best is not None:
            lines.append(f"size {res.best.size * 100:.1f}% / trigger {p.trigger_size * 100:.1f}%")
        if switch_on is not None:
            lines.append("SWITCH ON" if switch_on else "SWITCH OFF")
        if fps is not None:
            lines.append(f"{fps:.1f} fps")
        lh = int(32 * fs * 1.6)
        cv2.rectangle(out, (0, 0), (int(W * 0.45), lh * len(lines) + 10), col, -1)
        for i, s in enumerate(lines):
            cv2.putText(out, s, (8, lh * (i + 1)), cv2.FONT_HERSHEY_SIMPLEX, fs * (1.3 if i == 0 else 1.0),
                        (255, 255, 255), t + (1 if i == 0 else 0), cv2.LINE_AA)
    return out


def side_by_side(view, mask):
    m = cv2.resize(cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR), (view.shape[1], view.shape[0]),
                   interpolation=cv2.INTER_NEAREST)
    return np.hstack([view, m])


# =====================================================================
# 相機
# =====================================================================
class Camera:
    def __init__(self, p: Params):
        self.picam = None
        self.cap = None
        if p.camera in ("auto", "picamera2"):
            try:
                from picamera2 import Picamera2
                self.picam = Picamera2()
                # Picamera2 的 "RGB888" 實際排列是 B,G,R，剛好就是 OpenCV 要的
                cfg = self.picam.create_preview_configuration(
                    main={"size": tuple(p.frame_size), "format": "RGB888"})
                self.picam.configure(cfg)
                self.picam.start()
                time.sleep(1.0)  # 等自動曝光 / 白平衡穩定
                print("[相機] 使用 Picamera2（CSI 相機模組）")
                return
            except Exception as e:
                self.picam = None
                if p.camera == "picamera2":
                    raise
                print(f"[相機] Picamera2 無法使用（{e}），改用 USB 相機")
        self.cap = cv2.VideoCapture(p.usb_index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, p.frame_size[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, p.frame_size[1])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f"打不開 USB 相機 index {p.usb_index}")
        print(f"[相機] 使用 USB 相機 index {p.usb_index}")

    def read(self):
        if self.picam is not None:
            f = self.picam.capture_array()
            return f[:, :, :3] if f.ndim == 3 and f.shape[2] == 4 else f
        ok, f = self.cap.read()
        return f if ok else None

    def close(self):
        if self.picam is not None:
            self.picam.stop()
        if self.cap is not None:
            self.cap.release()


# =====================================================================
# 開關（GPIO）與觸發邏輯
# =====================================================================
class Switch:
    """啟動時為 ON，偵測到夠近的紅點後 OFF。沒有 GPIO 時自動變成模擬模式。"""

    def __init__(self, pin, active_high=True, simulate=False):
        self.dev = None
        self.is_on = True
        if not simulate:
            try:
                from gpiozero import OutputDevice
                self.dev = OutputDevice(pin, active_high=active_high, initial_value=True)
                print(f"[開關] GPIO{pin}（BCM）已設為 ON，active_high={active_high}")
            except Exception as e:
                print(f"[開關] GPIO 無法使用（{e}），改為模擬模式，只印訊息")
        if self.dev is None:
            print("[開關] 模擬模式：ON")

    @property
    def simulated(self):
        return self.dev is None

    def on(self):
        if self.dev is not None:
            self.dev.on()
        self.is_on = True
        print(f"[開關] ON   {time.strftime('%H:%M:%S')}")

    def off(self):
        if self.dev is not None:
            self.dev.off()
        self.is_on = False
        print(f"[開關] OFF  {time.strftime('%H:%M:%S')}")

    def close(self):
        if self.dev is not None:
            self.dev.close()


class Trigger:
    """最近 confirm_window 幀中有 confirm_hits 幀「夠近」→ 關開關。"""

    def __init__(self, p: Params, switch: Switch):
        self.p, self.sw = p, switch
        self.history = collections.deque(maxlen=p.confirm_window)
        self.tripped = False
        self.last_near = 0.0

    def update(self, near: bool, now=None):
        """回傳 "off" / "on" / None。"""
        now = time.monotonic() if now is None else now
        self.history.append(bool(near))
        if near:
            self.last_near = now
        if not self.tripped and sum(self.history) >= self.p.confirm_hits:
            self.sw.off()
            self.tripped = True
            return "off"
        if self.tripped and not self.p.latch and now - self.last_near > self.p.release_sec:
            self.sw.on()
            self.tripped = False
            self.history.clear()
            return "on"
        return None

    def reset(self):
        self.sw.on()
        self.tripped = False
        self.history.clear()


# =====================================================================
# 列出相機
# =====================================================================
def list_cameras(save_dir, max_index=6):
    os.makedirs(save_dir, exist_ok=True)
    found = 0
    for i in range(max_index):
        cap = cv2.VideoCapture(i)
        if not cap.isOpened():
            cap.release()
            continue
        f = None
        for _ in range(10):          # 前幾幀可能是黑的，多讀幾次
            ok, f = cap.read()
        cap.release()
        if f is None:
            print(f"  index {i}: 打得開但讀不到畫面（可能沒給相機權限）")
            continue
        path = os.path.join(save_dir, f"cam_index_{i}.jpg")
        cv2.imwrite(path, f)
        print(f"  index {i}: {f.shape[1]}x{f.shape[0]}，預覽圖 {path}")
        found += 1
    if not found:
        print("找不到相機。macOS 請到「系統設定 → 隱私權與安全性 → 相機」允許終端機 / VS Code 使用相機")


# =====================================================================
# 調參滑桿（OpenCV 視窗）
# =====================================================================
TUNE_WIN = "tune"
_TUNE_KEYS = [("h_low_max", 30), ("h_high_min", 179), ("s_min", 255), ("v_min", 255),
              ("min_mean_s", 255), ("trigger_x1000", 600), ("min_axis_x100", 100)]


def setup_tuner(p: Params):
    cv2.namedWindow(TUNE_WIN, cv2.WINDOW_NORMAL)
    init = {"h_low_max": p.h_low_max, "h_high_min": p.h_high_min, "s_min": p.s_min,
            "v_min": p.v_min, "min_mean_s": p.min_mean_s,
            "trigger_x1000": int(p.trigger_size * 1000), "min_axis_x100": int(p.min_axis_ratio * 100)}
    for k, mx in _TUNE_KEYS:
        cv2.createTrackbar(k, TUNE_WIN, init[k], mx, lambda v: None)


def read_tuner(p: Params):
    g = lambda k: cv2.getTrackbarPos(k, TUNE_WIN)
    p.h_low_max, p.h_high_min = g("h_low_max"), g("h_high_min")
    p.s_min, p.v_min, p.min_mean_s = g("s_min"), g("v_min"), g("min_mean_s")
    p.trigger_size = max(1, g("trigger_x1000")) / 1000.0
    p.min_axis_ratio = g("min_axis_x100") / 100.0


def print_params(p: Params):
    print("\n=== 目前門檻（可貼回程式上方 Params 預設值）===")
    for k in ("h_low_max", "h_high_min", "s_min", "v_min", "min_mean_s", "trigger_size", "min_axis_ratio"):
        print(f"    {k} = {getattr(p, k)}")


# =====================================================================
# 模式 1：照片測試
# =====================================================================
STATE_ZH = {"none": "沒有紅點", "far": "有紅點但太遠", "near": "紅點夠近 → 會關開關"}


def run_images(paths, p: Params, out_dir, tune=False):
    if tune:
        img = cv2.imread(paths[0])
        if img is None:
            sys.exit(f"讀不到 {paths[0]}")
        setup_tuner(p)
        print("調整滑桿，按 q 結束並印出參數")
        while True:
            read_tuner(p)
            res = analyze(img, p)
            view = side_by_side(draw_result(img, res, p, out_w=640), res.mask)
            cv2.imshow(TUNE_WIN + " view", view)
            if (cv2.waitKey(50) & 0xFF) == ord("q"):
                break
        cv2.destroyAllWindows()
        print_params(p)
        return

    os.makedirs(out_dir, exist_ok=True)
    for path in paths:
        img = cv2.imread(path)
        if img is None:
            print(f"[略過] 讀不到 {path}")
            continue
        t0 = time.perf_counter()
        res = analyze(img, p)
        ms = (time.perf_counter() - t0) * 1000
        name = os.path.splitext(os.path.basename(path))[0]
        size = f"，大小 {res.best.size * 100:.1f}%" if res.best else ""
        print(f"{name}: {STATE_ZH[res.state]}{size}（門檻 {p.trigger_size * 100:.1f}%，{ms:.1f} ms）")
        for d in res.cands:
            tag = "  ✔" if d.ok else f"  ✘ ({d.reason})"
            print(f"{tag} 中心=({d.center[0]:.0f},{d.center[1]:.0f}) 大小={d.size * 100:.1f}% "
                  f"短長軸比={d.axis_ratio:.2f} 橢圓吻合={d.ellipse_fit:.2f} 凸度={d.solidity:.2f} "
                  f"實心={d.fill:.2f} 平均S={d.mean_s:.0f} 相對亮度={d.rel_v:.2f}")
        view = side_by_side(draw_result(img, res, p, out_w=960), res.mask)
        cv2.imwrite(os.path.join(out_dir, f"{name}_result.jpg"), view)
    print(f"結果圖存在 {out_dir}/")


# =====================================================================
# 模式 2：相機即時偵測 + 開關（終端機 / OpenCV 視窗）
# =====================================================================
def save_capture(frame, save_dir, state):
    os.makedirs(save_dir, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}"
    path = os.path.join(save_dir, f"cap_{ts}_{state}.jpg")
    cv2.imwrite(path, frame)
    return path


def run_camera(p: Params, show=False, tune=False, simulate=False, save_dir="captures"):
    cam = Camera(p)
    sw = Switch(p.switch_pin, p.active_high, simulate=simulate)
    trig = Trigger(p, sw)
    fps, n, t_fps = 0.0, 0, time.monotonic()
    saved_until = 0.0
    if tune:
        show = True
        setup_tuner(p)

    print("開始偵測，Ctrl+C 結束" + ("（視窗中：空白鍵拍照、q 結束、r 重置開關）" if show else ""))
    try:
        while True:
            frame = cam.read()
            if frame is None:
                time.sleep(0.01)
                continue
            if tune:
                read_tuner(p)

            res = analyze(frame, p)
            now = time.monotonic()
            ev = trig.update(res.state == "near", now)
            if ev == "off":
                print(f"[偵測] 紅點夠近：大小 {res.best.size * 100:.1f}% ≥ {p.trigger_size * 100:.1f}%")
            elif ev == "on":
                print(f"[偵測] 紅點已離開 {p.release_sec} 秒")

            n += 1
            if now - t_fps >= 2.0:
                fps = n / (now - t_fps)
                n, t_fps = 0, now
                if not show:
                    size = f"{res.best.size * 100:.1f}%" if res.best else "-"
                    print(f"[狀態] {fps:.1f} fps，{STATE_ZH[res.state]}（{size}），開關 {'ON' if sw.is_on else 'OFF'}")

            if show:
                view = side_by_side(draw_result(frame, res, p, out_w=640, switch_on=sw.is_on, fps=fps), res.mask)
                if now < saved_until:
                    cv2.putText(view, "SAVED", (650, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
                cv2.imshow("red dot", view)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("r"):
                    trig.reset()
                if key in (ord(" "), ord("s")):
                    path = save_capture(frame, save_dir, res.state)
                    saved_until = now + 0.8
                    print(f"[拍照] {path}")
    except KeyboardInterrupt:
        pass
    finally:
        if tune:
            print_params(p)
        cam.close()
        sw.close()
        if show:
            cv2.destroyAllWindows()


# =====================================================================
def add_common_args(ap, p: Params):
    ap.add_argument("--camera", choices=["auto", "picamera2", "usb"], default=p.camera)
    ap.add_argument("--usb-index", type=int, default=p.usb_index)
    ap.add_argument("--size", type=int, nargs=2, metavar=("W", "H"), default=p.frame_size,
                    help="相機解析度，預設 640 480")
    ap.add_argument("--trigger", type=float, default=p.trigger_size,
                    help="觸發大小：紅點直徑佔畫面寬度比例，預設 0.18")
    ap.add_argument("--pin", type=int, default=p.switch_pin, help="開關 GPIO 腳位（BCM 編號）")
    ap.add_argument("--active-low", action="store_true", help="低電位觸發的繼電器模組")
    ap.add_argument("--latch", action="store_true", help="關掉後保持關閉，不自動恢復")
    ap.add_argument("--release", type=float, default=p.release_sec,
                    help="紅點離開幾秒後把開關打開，預設 3.0")
    ap.add_argument("--no-latch", action="store_true", help=argparse.SUPPRESS)  # 舊參數，相容用
    ap.add_argument("--simulate", action="store_true", help="不動 GPIO，只印訊息")
    ap.add_argument("--save-dir", default="captures", help="拍照存放資料夾")


def apply_common_args(args, p: Params):
    p.camera, p.usb_index, p.switch_pin = args.camera, args.usb_index, args.pin
    p.frame_size = tuple(args.size)
    p.trigger_size = args.trigger
    if args.active_low:
        p.active_high = False
    p.latch = bool(args.latch)
    p.release_sec = args.release


def main():
    p = Params()
    ap = argparse.ArgumentParser(description="辨識紅色圓點，夠近時關閉開關")
    add_common_args(ap, p)
    ap.add_argument("--image", nargs="+", help="用照片測試（不開相機、不動 GPIO）")
    ap.add_argument("--out", default="results", help="--image 模式的輸出資料夾")
    ap.add_argument("--show", action="store_true", help="OpenCV 視窗顯示（需要螢幕/VNC）")
    ap.add_argument("--tune", action="store_true", help="開滑桿調門檻")
    ap.add_argument("--list-cameras", action="store_true", help="列出可用相機並各存一張預覽圖")
    args = ap.parse_args()
    apply_common_args(args, p)

    if args.list_cameras:
        list_cameras(args.save_dir)
    elif args.image:
        run_images(args.image, p, args.out, tune=args.tune)
    else:
        run_camera(p, show=args.show, tune=args.tune, simulate=args.simulate, save_dir=args.save_dir)


if __name__ == "__main__":
    main()
