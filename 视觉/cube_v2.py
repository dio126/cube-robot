# -*- coding: utf-8 -*-
"""
魔方视觉识别 v2（单文件）

流程：四路取帧 -> 每个色块开窗口取 LAB 特征 -> 以六个中心块为原型分类
      -> 以"魔方状态合法"为准改判少数色块 -> kociemba 求解 -> 串口发送

离线用法：
    python cube_v2.py --images 1003.jpg 1002.jpg 1004.jpg 1001.jpg   # 按 CAM_IDS 顺序给四张图
    python cube_v2.py --images ... --check-points                    # 同时报告每个采样点离色块边缘的余量
    python cube_v2.py --selftest                                      # 校验器与分类器自检
实机用法：
    python cube_v2.py
"""
import argparse
import itertools
import math
import os
import queue
import sys
import threading
import time
from collections import Counter

import cv2
import numpy as np

try:
    import kociemba
except Exception:
    kociemba = None
try:
    import serial
except Exception:
    serial = None
try:
    import tkinter as tk
    from tkinter import ttk, messagebox
    from PIL import Image, ImageTk
except Exception:
    tk = None


# ============================== 配置 ==============================
CAM_IDS = [1, 2, 3, 4]
FRAME_W, FRAME_H = 640, 480
USE_DSHOW = True            # Windows 下手动曝光/白平衡只有 DSHOW 后端能设进去

# 采样点按摄像头分组，组内按面分组、每面 9 个点；四组首尾相接依次是 U R F D L B 六个槽位。
# 坐标是 640x480 画面上的像素。顺序必须和下位机的面约定一致。
CAMERA_POINTS = [
    [  # 摄像头 1（CAM_IDS[0]）：画面右侧的面 = U，左侧的面 = R
        # U
        (484, 323), (425, 331), (352, 342),
        (484, 220), (426, 219), (357, 211),
        (485, 119), (424, 106), (349, 84),
        # R
        (262, 78), (259, 211), (260, 339),
        (182, 102), (184, 218), (187, 332),
        (125, 121), (126, 219), (128, 320),
    ],
    [  # 摄像头 2（CAM_IDS[1]）：F
        (96, 270), (183, 181), (270, 91),
        (170, 358), (272, 261), (358, 174),
        (272, 439), (351, 356), (447, 262),
    ],
    [  # 摄像头 3（CAM_IDS[2]）：画面下半 = D，上半（较扁）= L
        # D
        (352, 218), (341, 263), (339, 303),
        (288, 217), (281, 261), (281, 301),
        (224, 215), (230, 258), (226, 299),
        # L
        (234, 100), (289, 101), (344, 102),
        (234, 131), (288, 132), (344, 135),
        (226, 170), (291, 169), (352, 172),
    ],
    [  # 摄像头 4（CAM_IDS[3]）：B
        (370, 116), (449, 196), (531, 277),
        (285, 193), (377, 275), (464, 363),
        (208, 278), (305, 380), (382, 432),
    ],
]

FACE_SLOTS = "URFDLB"
CENTER_IDX = [4, 13, 22, 31, 40, 49]
DISPLAY_RGB = {"U": (255, 255, 255), "R": (255, 0, 0), "F": (0, 255, 0),
               "D": (255, 255, 0), "L": (255, 165, 0), "B": (0, 0, 255)}

# 取色
WINDOW_FRACTION = 0.25       # 窗口边长 = 该面色块间距 × 此比例
MIN_WINDOW, MAX_WINDOW = 7, 31
TRIM_FRACTION = 0.10         # 窗口内每通道剔除最高/最低的比例后取均值
MAX_SPREAD = 12.0            # 窗口内 L/a/b 稳健离散度（中位绝对偏差）的上限，超过说明压到黑边或高光

# 分类
L_WEIGHT = 0.5               # 距离里 L 的权重；亮度最易受光照影响，压到 1 以下
PROTO_ITERS = 2              # 用已分类的块重估原型的轮数
MIN_CENTER_DIST = 15.0       # 六个中心块两两距离的最小值，太小判光照异常
MIN_MARGIN = 3.0             # 单块"最近与次近原型距离差"的下限
MAX_CORRECTIONS = 2          # 以状态合法为准最多允许改判的块数
MAX_MOVED = 2                # 改判块数超过它则判失败
AMBIGUITY_TOL = 0.30         # 代价第二小的合法方案与最小者相差不到 30% 时视为歧义，判失败
AMBIGUITY_ABS = 2.0

# 多帧
FRAMES_PER_READ = 3
FRAME_GAP_S = 0.03

# 自动触发（帧差）
AUTO_MOTION_ON = 3.0         # 运动量超过它判"画面在动"
AUTO_MOTION_QUIET = 0.8      # 运动量低于它算"静止"
AUTO_QUIET_FRAMES = 3        # 连续静止帧数
AUTO_MAX_RETRY = 5           # 识别失败后同一画面重试次数
AUTO_RETRY_GAP = 2           # 两次重试之间隔的帧数
THUMB_SIZE = (80, 60)

# 串口
USE_SERIAL = False
SERIAL_PORT = "COM9"
SERIAL_BAUDRATE = 9600
TRIGGER_FROM_SERIAL = False  # 收到下位机发来的 TRIGGER_TOKENS 就立即识别
TRIGGER_TOKENS = ("READY", "0")

# 相机参数。None 表示不动相机；也可以写成 {"exposure": -6, "wb": 4600, "gain": 0}，
# 数值用界面上的"锁定曝光"按钮读回来再填。曝光单位是 log2 秒，负数越小越暗。
CAMERA_PARAMS = None

SAVE_FAILS = True
FAIL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fails")
PREVIEW_SCALE = 0.5


# ============================== 基础工具 ==============================
def imread_unicode(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite_unicode(path, image):
    ok, buf = cv2.imencode(".jpg", image)
    if ok:
        buf.tofile(path)
    return ok


def format_solution(solution):
    formatted = []
    for move in solution.split():
        if len(move) == 1:
            formatted.append(move + "1")
        elif len(move) == 2 and move[1] == "'":
            formatted.append(move[0] + "0")
        else:
            formatted.append(move)
    return "".join(formatted)


def _face_pitch(pts9):
    def d(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    within = [d(pts9[r * 3 + c], pts9[r * 3 + c + 1]) for r in range(3) for c in (0, 1)]
    across = [d(pts9[r * 3 + c], pts9[(r + 1) * 3 + c]) for r in (0, 1) for c in range(3)]
    return min(float(np.median(within)), float(np.median(across)))


def build_windows(points):
    wins = []
    for pts in points:
        for f in range(len(pts) // 9):
            w = int(round(_face_pitch(pts[f * 9:(f + 1) * 9]) * WINDOW_FRACTION))
            w = max(MIN_WINDOW, min(MAX_WINDOW, w))
            if w % 2 == 0:
                w += 1
            wins.extend([w] * 9)
    return wins


POINTS = [list(p) for p in CAMERA_POINTS]
WINDOWS = build_windows(POINTS)
N_POINTS = len(WINDOWS)
SLOT_OF_POINT = [i // 9 for i in range(N_POINTS)]
CHECK_STEP, CHECK_LIMIT = 2, 40     # 检测采样点时每步挪动的像素数、最远探测距离


# ============================== 取色 ==============================
def _patch_stats(frame, x, y, w):
    h, wd = frame.shape[:2]
    half = w // 2
    x1, x2 = max(0, x - half), min(wd, x + half + 1)
    y1, y2 = max(0, y - half), min(h, y + half + 1)
    if x1 >= x2 or y1 >= y2:
        return np.zeros(3, np.float32), float("inf")
    lab = cv2.cvtColor(frame[y1:y2, x1:x2].astype(np.float32) / 255.0,
                       cv2.COLOR_BGR2LAB).reshape(-1, 3)
    k = int(len(lab) * TRIM_FRACTION)
    if k:
        lab_sorted = np.sort(lab, axis=0)
        feat = lab_sorted[k:len(lab) - k].mean(axis=0)
    else:
        feat = lab.mean(axis=0)
    spread = 1.4826 * np.median(np.abs(lab - np.median(lab, axis=0)), axis=0)
    return feat.astype(np.float32), float(spread.max())


def patch_feature(frame, x, y, w):
    """窗口不均匀（压到邻块、边缘或遮挡物）时以采样点为中心逐级缩小，最小到 MIN_WINDOW。"""
    while True:
        feat, spread = _patch_stats(frame, x, y, w)
        if spread <= MAX_SPREAD or w <= MIN_WINDOW:
            return feat, spread
        w = max(MIN_WINDOW, (w * 3) // 4 | 1)


def extract_features(frames):
    """frames: 每个摄像头一帧。返回特征 (N,3) 和窗口内离散度 (N,)。"""
    feats = np.zeros((N_POINTS, 3), np.float32)
    spreads = np.zeros(N_POINTS, np.float32)
    i = 0
    for cam, pts in enumerate(POINTS):
        for (x, y) in pts:
            feats[i], spreads[i] = patch_feature(frames[cam], x, y, WINDOWS[i])
            i += 1
    return feats, spreads


# ============================== 采样点检测 ==============================
_DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))


def _edge_margin(frame, x, y, w, dx, dy):
    """沿一个方向逐级挪窗口，返回压到色块边缘之前能挪多少像素；采样点本身就不干净时返回 None。"""
    last = None
    for s in range(0, CHECK_LIMIT + 1, CHECK_STEP):
        if _patch_stats(frame, x + dx * s, y + dy * s, w)[1] > MAX_SPREAD:
            break
        last = s
    return last


def tolerance_report(frames):
    """量每个采样点离色块边缘还有多少余量（魔方放歪时能撑多少像素）。只报告，不改动采样点。"""
    rows = []
    i = 0
    for cam, pts in enumerate(POINTS):
        for (x, y) in pts:
            m = [_edge_margin(frames[cam], x, y, WINDOWS[i], dx, dy) for dx, dy in _DIRS]
            rows.append((i, m, -1 if None in m else min(m)))
            i += 1
    good = [t for _, _, t in rows if t >= 0]
    weak = [r for r in rows if r[2] < WINDOWS[r[0]]]
    lines = ["采样点检测：54 个点的容错余量中位数 %d 像素，最小 %d 像素；离边缘不到一个窗口的脆弱点 %d 个" % (
        int(np.median(good)) if good else -1, min(good) if good else -1, len(weak))]
    for i, m, t in weak:
        where = "右/左/下/上 %s" % m if t >= 0 else "已经压着边缘或遮挡物"
        lines.append("  #%d %s 面（窗口 %d 像素）%s" % (i, FACE_SLOTS[i // 9], WINDOWS[i], where))
    return "\n".join(lines)


# ============================== 分类 ==============================
_W = np.array([L_WEIGHT, 1.0, 1.0], np.float32)


def dist_matrix(feats, protos):
    return np.sqrt((((feats[:, None, :] - protos[None, :, :]) ** 2) * _W).sum(axis=2))


def state_of(labels):
    return "".join(FACE_SLOTS[int(c)] for c in labels)


def classify(feats):
    """以六个中心块为原型做最近邻分类，并用已分类的块重估原型。"""
    protos = feats[CENTER_IDX].copy()
    pd = dist_matrix(protos, protos)
    np.fill_diagonal(pd, np.inf)
    min_center = float(pd.min())
    nearest = margins = None
    for _ in range(PROTO_ITERS):
        d = dist_matrix(feats, protos)
        nearest = d.argmin(axis=1)
        srt = np.sort(d, axis=1)
        margins = srt[:, 1] - srt[:, 0]
        new_protos = protos.copy()
        for c in range(6):
            m = nearest == c
            if m.any():
                new_protos[c] = np.median(feats[m], axis=0)
        if np.allclose(new_protos, protos, atol=1e-3):
            break
        protos = new_protos
    return {"nearest": nearest, "margins": margins, "protos": protos,
            "min_center_dist": min_center}


# ============================== 魔方状态校验 ==============================
_CORNER_NAMES = ["URF", "UFL", "ULB", "UBR", "DFR", "DLF", "DBL", "DRB"]
_CORNERS = [(8, 9, 20), (6, 18, 38), (0, 36, 47), (2, 45, 11),
            (29, 26, 15), (27, 44, 24), (33, 53, 42), (35, 17, 51)]
_EDGE_NAMES = ["UR", "UF", "UL", "UB", "DR", "DF", "DL", "DB", "FR", "FL", "BL", "BR"]
_EDGES = [(5, 10), (7, 19), (3, 37), (1, 46), (32, 16), (28, 25), (30, 43), (34, 52),
          (23, 12), (21, 41), (50, 39), (48, 14)]


def _parity(p):
    p = list(p)
    return sum(p[i] > p[j] for i in range(len(p)) for j in range(i + 1, len(p))) % 2


def cube_state_problem(state):
    """合法返回 None，否则返回原因。与 kociemba 对状态字符串的检查等价。"""
    if len(state) != 54:
        return "长度不是 54"
    counts = Counter(state)
    if set(counts) != set(FACE_SLOTS) or any(v != 9 for v in counts.values()):
        return "每色数量不是 9"
    center = {f: state[i] for f, i in zip(FACE_SLOTS, CENTER_IDX)}
    if len(set(center.values())) != 6:
        return "中心块重复"
    cp, co = [], 0
    for tri in _CORNERS:
        colors = tuple(state[i] for i in tri)
        hit = None
        for j, n in enumerate(_CORNER_NAMES):
            ref = tuple(center[f] for f in n)
            for ori in range(3):
                if colors == ref[ori:] + ref[:ori]:
                    hit = (j, ori)
                    break
            if hit:
                break
        if hit is None:
            # 颜色对但环绕顺序不对，是这个角块的镜像，真实魔方不存在
            return "角块不存在或颜色顺序错误"
        cp.append(hit[0])
        co += hit[1]
    if len(set(cp)) != 8:
        return "角块重复"
    if co % 3:
        return "角块朝向错误"
    ep, eo = [], 0
    for a, b in _EDGES:
        colors = [state[a], state[b]]
        hit = [j for j, n in enumerate(_EDGE_NAMES)
               if {center[f] for f in n} == set(colors)]
        if not hit:
            return "棱块不存在"
        ep.append(hit[0])
        for prim_face in "UDFB":
            if prim_face in _EDGE_NAMES[hit[0]]:
                eo += 0 if colors[0] == center[prim_face] else 1
                break
    if len(set(ep)) != 12:
        return "棱块重复"
    if eo % 2:
        return "棱块朝向错误"
    if _parity(cp) != _parity(ep):
        return "奇偶性错误"
    return None


def correct_labels(feats, res):
    """最近邻结果不构成合法魔方时，在非中心块里找"改判后合法"的方案。

    先取改判块数最少的方案（读错的块越少越可信），块数相同再取颜色代价最小的。
    代价第二小的方案若与之接近，说明颜色上分不出谁对，宁可判失败。
    返回 (labels, 改判的下标列表, 是否有歧义)；没有合法方案或有歧义时列表为 None。
    """
    nearest = res["nearest"]
    if cube_state_problem(state_of(nearest)) is None:
        return nearest, [], False
    d = dist_matrix(feats, res["protos"])
    counts = np.bincount(nearest, minlength=6)
    dev = int(np.abs(counts - 9).sum() // 2)
    if dev > MAX_CORRECTIONS:
        return nearest, None, False
    movable = [i for i in range(N_POINTS) if i not in CENTER_IDX]
    over = [i for i in movable if counts[nearest[i]] > 9]
    under = [c for c in range(6) if counts[c] < 9]
    best = {1: None, 2: None}
    second = {1: None, 2: None}

    def consider(trial):
        if cube_state_problem(state_of(trial)) is not None:
            return
        changed = np.where(trial != nearest)[0]
        n = len(changed)
        c = float(sum(d[i, trial[i]] - d[i, nearest[i]] for i in changed))
        if best[n] is None or c < best[n][0]:
            second[n] = None if best[n] is None else best[n][0]
            best[n] = (c, trial)
        elif second[n] is None or c < second[n]:
            second[n] = c

    if dev == 0:
        for i, j in itertools.combinations(movable, 2):
            if nearest[i] == nearest[j]:
                continue
            trial = nearest.copy()
            trial[i], trial[j] = trial[j], trial[i]
            consider(trial)
    else:
        for i in over:
            for u in under:
                trial = nearest.copy()
                trial[i] = u
                consider(trial)
        for i in over:
            for j in movable:
                if j == i or (j in over and j < i):
                    continue
                for u in range(6):
                    for v in range(6):
                        if u == nearest[i] or v == nearest[j]:
                            continue
                        trial = nearest.copy()
                        trial[i], trial[j] = u, v
                        if (np.bincount(trial, minlength=6) != 9).any():
                            continue
                        consider(trial)
    for n in (1, 2):
        if best[n] is None:
            continue
        if second[n] is not None and second[n] <= best[n][0] * (1 + AMBIGUITY_TOL) + AMBIGUITY_ABS:
            return nearest, None, True
        trial = best[n][1]
        return trial, [int(i) for i in np.where(trial != nearest)[0]], False
    return nearest, None, False


def solve_state(state):
    if kociemba is None:
        return None
    return kociemba.solve(state)


# ============================== 识别流程 ==============================
def _fail(reason, **extra):
    out = {"ok": False, "reason": reason, "state": None, "solution": None, "cmd": None,
           "labels": None, "margins": None, "spreads": None, "warn": None,
           "corrections": [], "elapsed": 0.0}
    out.update(extra)
    return out


def _warn_mask(margins=None, corrections=(), bad_idx=()):
    warn = np.zeros(N_POINTS, dtype=bool)
    if bad_idx is not None and len(bad_idx):
        warn[list(bad_idx)] = True
    if margins is not None:
        warn[margins < MIN_MARGIN * 2] = True
    if corrections:
        warn[list(corrections)] = True
    return warn


def recognize(frames_per_cam):
    """frames_per_cam: 每个摄像头一个帧列表（长度相同）。返回结果字典。"""
    t0 = time.time()
    n_frames = min(len(f) for f in frames_per_cam)
    if n_frames == 0:
        return _fail("没有画面")
    per_frame_f, per_frame_s = [], []
    for k in range(n_frames):
        f, s = extract_features([frames[k] for frames in frames_per_cam])
        per_frame_f.append(f)
        per_frame_s.append(s)
    feats = np.median(np.stack(per_frame_f), axis=0)
    spreads = np.max(np.stack(per_frame_s), axis=0)

    bad = np.where(spreads > MAX_SPREAD)[0]
    if len(bad):
        return _fail("色块窗口不均匀（压到黑边或高光）", spreads=spreads, feats=feats,
                     warn=_warn_mask(bad_idx=bad))

    res = classify(feats)
    if res["min_center_dist"] < MIN_CENTER_DIST:
        return _fail("中心块颜色太接近（光照异常）", spreads=spreads, feats=feats,
                     warn=_warn_mask(res["margins"]))

    labels, corrections, ambiguous = correct_labels(feats, res)
    margins = res["margins"].copy()
    if corrections:
        margins[list(corrections)] = -1.0
    warn = _warn_mask(margins, corrections or [])
    problem = cube_state_problem(state_of(labels))
    if corrections is None or problem:
        why = "改判方案有歧义" if ambiguous else (problem or "找不到合法改判")
        return _fail("状态非法：" + why, spreads=spreads, feats=feats,
                     labels=labels, margins=margins, corrections=corrections or [], warn=warn)
    if len(corrections) > MAX_MOVED:
        return _fail("改判的色块过多（%d 块）" % len(corrections), spreads=spreads, feats=feats,
                     labels=labels, margins=margins, corrections=corrections, warn=warn)
    kept = np.ones(N_POINTS, dtype=bool)
    kept[list(corrections)] = False
    if float(margins[kept].min()) < MIN_MARGIN:
        return _fail("置信度低", spreads=spreads, feats=feats, labels=labels, margins=margins,
                     corrections=corrections, warn=warn)

    state = state_of(labels)
    solution = solve_state(state)
    if solution is not None and not verify_solution(state, solution):
        return _fail("解法验证失败（状态可能有误）", spreads=spreads, feats=feats, labels=labels,
                     margins=margins, corrections=corrections, warn=warn)
    return {"ok": True, "reason": "" if solution is not None else "kociemba 未安装，未求解",
            "state": state, "solution": solution,
            "cmd": None if solution is None else "@" + format_solution(solution) + "\r\n",
            "labels": labels, "margins": margins, "spreads": spreads, "feats": feats,
            "protos": res["protos"], "corrections": corrections, "warn": warn,
            "elapsed": time.time() - t0}


def save_failure(frames_per_cam, reason):
    if not SAVE_FAILS:
        return
    os.makedirs(FAIL_DIR, exist_ok=True)
    tag = time.strftime("%Y%m%d_%H%M%S")
    for i, frames in enumerate(frames_per_cam):
        if frames:
            imwrite_unicode(os.path.join(FAIL_DIR, "%s_cam%d.jpg" % (tag, i + 1)), frames[-1])
    with open(os.path.join(FAIL_DIR, "%s_reason.txt" % tag), "w", encoding="utf-8") as fh:
        fh.write(reason + "\n")


# ============================== 摄像头 ==============================
class Camera:
    def __init__(self, cam_id, width, height, use_dshow=True):
        self.cam_id = cam_id
        self.cap = None
        self.backend = "默认后端"
        if use_dshow:
            self.cap = cv2.VideoCapture(cam_id, cv2.CAP_DSHOW)
            if self.cap.isOpened():
                self.backend = "DSHOW"
            else:
                self.cap.release()
                self.cap = None
        if self.cap is None:
            self.cap = cv2.VideoCapture(cam_id)
        if not self.cap.isOpened():
            raise RuntimeError("无法打开摄像头 %d" % cam_id)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self._lock = threading.Lock()
        self._frame = None
        self._thumb = None
        self._seq = 0
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            thumb = cv2.resize(frame, THUMB_SIZE, interpolation=cv2.INTER_AREA)
            thumb = cv2.GaussianBlur(cv2.cvtColor(thumb, cv2.COLOR_BGR2GRAY), (5, 5), 0)
            with self._lock:
                self._frame = frame
                self._thumb = thumb
                self._seq += 1

    def seq(self):
        """帧序号，用来等新帧。"""
        with self._lock:
            return self._seq

    def latest(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def latest_thumb(self):
        with self._lock:
            return None if self._thumb is None else self._thumb.copy()

    def read_params(self):
        return {"exposure": self.cap.get(cv2.CAP_PROP_EXPOSURE),
                "wb": self.cap.get(cv2.CAP_PROP_WB_TEMPERATURE),
                "gain": self.cap.get(cv2.CAP_PROP_GAIN)}

    def apply_manual(self, exposure=None, wb=None, gain=None):
        cap, notes = self.cap, []
        if exposure is not None:
            # 两个 Windows 后端里只有 0 都表示"手动"；1 或 0.25 在 MSMF 上反而是自动
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0)
            cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
            notes.append("曝光 %.0f->%.0f" % (exposure, cap.get(cv2.CAP_PROP_EXPOSURE)))
        if wb is not None:
            cap.set(cv2.CAP_PROP_AUTO_WB, 0)
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, wb)
            notes.append("白平衡 %.0f->%.0f" % (wb, cap.get(cv2.CAP_PROP_WB_TEMPERATURE)))
        if gain is not None:
            cap.set(cv2.CAP_PROP_GAIN, gain)
            notes.append("增益 %.0f->%.0f" % (gain, cap.get(cv2.CAP_PROP_GAIN)))
        return notes

    def restore_auto(self):
        self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        self.cap.set(cv2.CAP_PROP_AUTO_WB, 1)

    def release(self):
        self._running = False
        self._thread.join(timeout=2.0)
        self.cap.release()


def learn_and_lock(cameras):
    """读回各相机当前（自动模式）的参数，取中位数，四路统一写成手动。"""
    vals = {"exposure": [], "wb": [], "gain": []}
    for cam in cameras:
        for k, v in cam.read_params().items():
            if v is not None and v > -0.5 and not math.isnan(v):
                vals[k].append(v)
    params = {k: (float(np.median(v)) if v else None) for k, v in vals.items()}
    lines = ["摄像头 %d：%s" % (cam.cam_id, "，".join(cam.apply_manual(**params)) or "驱动不支持")
             for cam in cameras]
    return params, lines


def grab_frames(cameras, n=FRAMES_PER_READ, gap=FRAME_GAP_S):
    out = [[] for _ in cameras]
    for _ in range(n):
        for i, cam in enumerate(cameras):
            f = cam.latest()
            if f is not None:
                out[i].append(f)
        if gap:
            time.sleep(gap)
    return out


# ============================== 串口 ==============================
class SerialLink:
    def __init__(self):
        self.ser = None
        self._lock = threading.Lock()
        self.trigger = threading.Event()
        if USE_SERIAL and serial is not None:
            try:
                self.ser = serial.Serial(port=SERIAL_PORT, baudrate=SERIAL_BAUDRATE,
                                         bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                                         stopbits=serial.STOPBITS_ONE, timeout=0.05)
                threading.Thread(target=self._loop, daemon=True).start()
            except Exception as e:
                print("串口打开失败：%s" % e)
                self.ser = None

    def _loop(self):
        buf = b""
        while True:
            try:
                chunk = self.ser.read(64)
            except Exception:
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if TRIGGER_FROM_SERIAL and line.decode("ascii", "ignore").strip() in TRIGGER_TOKENS:
                    self.trigger.set()

    def send(self, cmd):
        if self.ser is None:
            return False
        try:
            with self._lock:
                self.ser.write(cmd.encode("ascii"))
            return True
        except Exception as e:
            print("串口发送失败：%s" % e)
            return False

    def close(self):
        if self.ser is not None:
            self.ser.close()


# ============================== 自动触发 ==============================
class AutoTrigger:
    """逐帧跑"空闲 -> 画面在动 -> 静止 -> 识别"的状态机；失败在同一画面上重试，成功后自动关闭。"""

    def __init__(self, cameras, on_event, serial_link=None):
        self.cameras = cameras
        self.on_event = on_event      # on_event(kind, payload)
        self.serial_link = serial_link
        self.enabled = threading.Event()
        self.force = threading.Event()
        self.prev = None
        self.mode = "idle"
        self.quiet = 0
        self.retries = 0
        self.gap = 0
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        last_seq = None
        while True:
            time.sleep(0.003)
            if not self.enabled.is_set():
                self.prev, self.quiet, last_seq = None, 0, None
                continue
            if self.force.is_set() or (self.serial_link and self.serial_link.trigger.is_set()):
                self.force.clear()
                if self.serial_link:
                    self.serial_link.trigger.clear()
                self.retries, self.gap, self.mode = 0, 0, "try"
                self.on_event("status", "收到触发信号，开始识别")
            else:
                seq = [c.seq() for c in self.cameras]
                if seq == last_seq:
                    continue
                last_seq = seq
                thumbs = [c.latest_thumb() for c in self.cameras]
                if any(t is None for t in thumbs):
                    continue
                motion = 0.0
                if self.prev is not None:
                    motion = float(np.mean([np.mean(np.abs(a.astype(np.float32) - b.astype(np.float32)))
                                            for a, b in zip(thumbs, self.prev)]))
                self.prev = thumbs
                self.on_event("motion", motion)
                if self.mode == "idle":
                    if motion > AUTO_MOTION_ON:
                        self.quiet, self.mode = 0, "moving"
                        self.on_event("status", "画面在动")
                    continue
                if self.mode == "moving":
                    self.quiet = 0 if motion > AUTO_MOTION_QUIET else self.quiet + 1
                    if self.quiet < AUTO_QUIET_FRAMES:
                        continue
                    self.retries, self.gap, self.mode = 0, 0, "try"
                    self.on_event("status", "静止，开始识别")
                elif motion > AUTO_MOTION_ON:
                    self.quiet, self.mode = 0, "moving"
                    self.on_event("status", "画面在动")
                    continue
                elif self.gap > 0:
                    self.gap -= 1
                    continue

            self._attempt()

    def _attempt(self):
        frames = grab_frames(self.cameras)
        result = recognize(frames)
        if result["ok"]:
            self.mode = "idle"
            self.on_event("status", "识别成功，自动识别已关闭")
            self.on_event("result", result)
            self.enabled.clear()
            self.on_event("disarm", None)
        else:
            self.retries += 1
            save_failure(frames, result["reason"])
            if self.retries >= AUTO_MAX_RETRY:
                self.mode = "idle"
                self.on_event("status", "识别失败，等待重新放置")
                self.on_event("log", "连续 %d 次失败：%s" % (self.retries, result["reason"]))
                self.retries = 0
            else:
                self.gap = AUTO_RETRY_GAP
                self.on_event("log", "第 %d 次失败：%s" % (self.retries, result["reason"]))


# ============================== 界面 ==============================
class App:
    def __init__(self, root):
        self.root = root
        self.root.title("魔方视觉识别 v2")
        self.cameras = []
        self.link = None
        self.trigger = None
        self.auto_var = tk.BooleanVar(value=False)
        self.events = queue.Queue()
        self.last_warn = np.zeros(N_POINTS, dtype=bool)
        self.build_widgets()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self.update_preview)
        self.root.after(30, self.poll_events)
        self.start()

    def build_widgets(self):
        main = ttk.Frame(self.root, padding=10)
        main.pack(fill=tk.BOTH, expand=True)
        left = ttk.Frame(main)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.preview = ttk.Label(left, relief=tk.SUNKEN)
        self.preview.pack(pady=5)
        bar = ttk.Frame(left)
        bar.pack(pady=8)
        self.btn_manual = ttk.Button(bar, text="手动识别", command=self.on_manual)
        self.btn_manual.pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(bar, text="自动识别（放上魔方后自动触发）", variable=self.auto_var,
                        command=self.on_toggle_auto).pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="锁定曝光", command=self.on_lock).pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="恢复自动曝光", command=self.on_unlock).pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="检测采样点", command=self.on_check_points).pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="退出", command=self.on_close).pack(side=tk.LEFT, padx=4)
        right = ttk.Frame(main, width=430)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        right.pack_propagate(False)

        self.cell, self.gap, self.margin = 20, 5, 10
        cw = 12 * self.cell + 4 * self.gap + 2 * self.margin
        ch = 9 * self.cell + 2 * self.gap + 2 * self.margin
        box = ttk.LabelFrame(right, text="魔方展开图（红框 = 可疑色块）", padding=5)
        box.pack(fill=tk.BOTH, expand=True, pady=5)
        self.canvas = tk.Canvas(box, bg="gray", width=cw, height=ch)
        self.canvas.pack()
        self.draw_cube(["?"] * N_POINTS, self.last_warn)

        info = ttk.LabelFrame(right, text="识别信息", padding=5)
        info.pack(fill=tk.BOTH, expand=True, pady=5)
        self.vars = {}
        for row, (key, label) in enumerate([("state", "状态字符串"), ("sol", "解法步骤"),
                                            ("time", "耗时"), ("conf", "最小 margin"),
                                            ("auto", "自动状态"), ("motion", "运动量")]):
            ttk.Label(info, text=label + "：").grid(row=row, column=0, sticky="w", pady=2)
            self.vars[key] = tk.StringVar()
            ttk.Entry(info, textvariable=self.vars[key], width=42, state="readonly").grid(
                row=row, column=1, pady=2)
        self.log = tk.Text(info, height=6, width=52)
        self.log.grid(row=6, column=0, columnspan=2, pady=4)

    def start(self):
        try:
            for cam_id in CAM_IDS:
                self.cameras.append(Camera(cam_id, FRAME_W, FRAME_H, USE_DSHOW))
        except Exception as e:
            messagebox.showerror("摄像头错误", str(e))
            self.root.destroy()
            return
        for cam in self.cameras:
            self.append_log("摄像头 %d：%d×%d（%s）" % (cam.cam_id, cam.width, cam.height, cam.backend))
        if CAMERA_PARAMS:
            for cam in self.cameras:
                self.append_log("摄像头 %d：%s" % (cam.cam_id, "，".join(cam.apply_manual(**CAMERA_PARAMS))))
        self.link = SerialLink()
        self.trigger = AutoTrigger(self.cameras, self.post, self.link)
        if kociemba is not None:
            threading.Thread(target=solve_state, args=("U" * 9 + "R" * 9 + "F" * 9 + "D" * 9 + "L" * 9 + "B" * 9,),
                             daemon=True).start()
        else:
            self.append_log("未安装 kociemba：只输出状态字符串，不求解")

    def append_log(self, text):
        self.log.insert("end", time.strftime("%H:%M:%S ") + text + "\n")
        self.log.see("end")

    def update_preview(self):
        frames = [c.latest() for c in self.cameras]
        if frames and all(f is not None for f in frames):
            size = (int(FRAME_W * PREVIEW_SCALE), int(FRAME_H * PREVIEW_SCALE))
            tiles = [cv2.resize(f, size) for f in frames]
            merged = np.zeros((size[1] * 2, size[0] * 2, 3), np.uint8)
            merged[:size[1], :size[0]] = tiles[0]
            merged[:size[1], size[0]:] = tiles[1]
            merged[size[1]:, :size[0]] = tiles[2]
            merged[size[1]:, size[0]:] = tiles[3]
            i = 0
            for cam, pts in enumerate(POINTS):
                ox, oy = (cam % 2) * size[0], (cam // 2) * size[1]
                for (x, y) in pts:
                    half = max(1, int(WINDOWS[i] * PREVIEW_SCALE / 2))
                    cx, cy = int(x * PREVIEW_SCALE) + ox, int(y * PREVIEW_SCALE) + oy
                    cv2.rectangle(merged, (cx - half, cy - half), (cx + half, cy + half),
                                  (0, 0, 255) if self.last_warn[i] else (0, 255, 255), 1)
                    i += 1
            img = Image.fromarray(cv2.cvtColor(merged, cv2.COLOR_BGR2RGB))
            self._imgtk = ImageTk.PhotoImage(image=img)
            self.preview.configure(image=self._imgtk)
        self.root.after(50, self.update_preview)

    def draw_cube(self, state_list, warn):
        self.canvas.delete("all")
        c, g, m = self.cell, self.gap, self.margin
        fx, fy = m + 3 * c + g, m + 3 * c + g
        pos = {"U": (fx, fy - 3 * c - g), "R": (fx + 3 * c + g, fy), "F": (fx, fy),
               "D": (fx, fy + 3 * c + g), "L": (fx - 3 * c - g, fy), "B": (fx + 6 * c + 2 * g, fy)}
        for slot, face in enumerate(FACE_SLOTS):
            ox, oy = pos[face]
            for r in range(3):
                for col in range(3):
                    idx = slot * 9 + r * 3 + col
                    rgb = DISPLAY_RGB.get(state_list[idx], (128, 128, 128))
                    x1, y1 = ox + col * c, oy + r * c
                    self.canvas.create_rectangle(
                        x1, y1, x1 + c, y1 + c, fill="#%02x%02x%02x" % rgb,
                        outline="red" if warn[idx] else "black", width=2 if warn[idx] else 1)

    # 工作线程只往队列里放事件，界面只由主线程在这里更新
    def post(self, kind, payload=None):
        self.events.put((kind, payload))

    def poll_events(self):
        try:
            while True:
                kind, payload = self.events.get_nowait()
                if kind == "status":
                    self.vars["auto"].set(payload)
                elif kind == "motion":
                    self.vars["motion"].set("%.2f" % payload)
                elif kind == "log":
                    self.append_log(payload)
                elif kind == "result":
                    self.show_result(payload)
                elif kind == "disarm":
                    self.auto_var.set(False)
        except queue.Empty:
            pass
        self.root.after(30, self.poll_events)

    def on_toggle_auto(self):
        if self.auto_var.get():
            self.trigger.enabled.set()
            self.vars["auto"].set("等待画面变化")
        else:
            self.trigger.enabled.clear()
            self.vars["auto"].set("已关闭")

    def on_manual(self):
        self.btn_manual.config(state="disabled")
        self.vars["state"].set("识别中...")

        def work():
            frames = grab_frames(self.cameras)
            result = recognize(frames)
            if not result["ok"]:
                save_failure(frames, result["reason"])
            self.post("result", result)

        threading.Thread(target=work, daemon=True).start()

    def show_result(self, result):
        self.btn_manual.config(state="normal")
        if not result["ok"]:
            self.append_log("识别失败：" + result["reason"])
            if result["warn"] is not None:
                self.last_warn = result["warn"]
                labels = result["labels"]
                self.draw_cube(list(state_of(labels)) if labels is not None else ["?"] * N_POINTS,
                               self.last_warn)
            return
        self.last_warn = result["warn"]
        self.draw_cube(list(result["state"]), self.last_warn)
        self.vars["state"].set(result["state"])
        self.vars["sol"].set(result["solution"] or result["reason"])
        self.vars["time"].set("%.0f ms" % (result["elapsed"] * 1000))
        self.vars["conf"].set("%.1f" % float(result["margins"].min()))
        self.append_log("识别成功：margin 最小 %.1f，改判 %d 块%s，耗时 %.0f ms" % (
            float(result["margins"].min()), len(result["corrections"]),
            ("（下标 %s）" % (result["corrections"],)) if result["corrections"] else "",
            result["elapsed"] * 1000))
        if result["cmd"]:
            self.append_log("解法已验证可还原：" + result["solution"])
            if self.link is not None and self.link.send(result["cmd"]):
                self.append_log("已发送：" + result["cmd"].strip())

    def on_lock(self):
        def work():
            params, lines = learn_and_lock(self.cameras)
            self.post("log", "\n".join(lines) + "\n可粘贴到配置里：CAMERA_PARAMS = %s" % (params,))

        threading.Thread(target=work, daemon=True).start()

    def on_unlock(self):
        for cam in self.cameras:
            cam.restore_auto()
        self.append_log("已恢复自动曝光/白平衡")

    def on_check_points(self):
        def work():
            frames = [c.latest() for c in self.cameras]
            if any(f is None for f in frames):
                self.post("log", "还没有画面，无法检测采样点")
            else:
                self.post("log", tolerance_report(frames))

        threading.Thread(target=work, daemon=True).start()

    def on_close(self):
        if self.trigger:
            self.trigger.enabled.clear()
        for cam in self.cameras:
            cam.release()
        if self.link:
            self.link.close()
        self.root.destroy()


# ============================== 离线与自检 ==============================
def print_result(result):
    if not result["ok"]:
        print("识别失败：" + result["reason"])
        if result.get("spreads") is not None:
            for i in np.where(result["spreads"] > MAX_SPREAD)[0]:
                print("  色块 %d（%s 面）窗口离散度 %.1f" % (i, FACE_SLOTS[SLOT_OF_POINT[i]], result["spreads"][i]))
        if result.get("labels") is not None:
            print("  读到的状态：" + state_of(result["labels"]))
        return 1
    print("状态：" + result["state"])
    print("校验：" + (cube_state_problem(result["state"]) or "合法"))
    print("解法：" + (result["solution"] or result["reason"]))
    if result["solution"]:
        print("解法验证：" + ("按解法转动后还原" if verify_solution(result["state"], result["solution"]) else "失败"))
    if result["cmd"]:
        print("发送：" + result["cmd"].strip())
    print("margin 最小 %.2f，改判 %s，窗口离散度最大 %.1f，耗时 %.0f ms" % (
        float(result["margins"].min()), result["corrections"] or "无",
        float(result["spreads"].max()), result["elapsed"] * 1000))
    for slot in range(6):
        print("  原型 %s: L=%5.1f a=%6.1f b=%6.1f" % (FACE_SLOTS[slot], *result["protos"][slot]))
    for slot in range(6):
        rows = []
        for r in range(3):
            rows.append(" ".join(
                "%s%5.1f/%4.1f" % (result["state"][slot * 9 + r * 3 + c],
                                  result["margins"][slot * 9 + r * 3 + c],
                                  result["spreads"][slot * 9 + r * 3 + c])
                for c in range(3)))
        print("  %s 面  %s" % (FACE_SLOTS[slot], " | ".join(rows)))
    print("  （每格：颜色字母/margin/窗口离散度）")
    return 0


def run_images(paths, check=False):
    frames = []
    for p in paths:
        img = imread_unicode(p)
        if img is None:
            print("无法读取图片：" + p)
            return 2
        frames.append([img])
    if check:
        print(tolerance_report([f[0] for f in frames]))
    return print_result(recognize(frames))


# ---- 3D 面片模型：用于自检和解法验证 ----
_NORM = {"U": (0, 1, 0), "R": (1, 0, 0), "F": (0, 0, 1), "D": (0, -1, 0), "L": (-1, 0, 0), "B": (0, 0, -1)}
_GRID = {"U": ((0, 0, 1), (1, 0, 0)), "R": ((0, -1, 0), (0, 0, -1)), "F": ((0, -1, 0), (1, 0, 0)),
         "D": ((0, 0, -1), (1, 0, 0)), "L": ((0, -1, 0), (0, 0, 1)), "B": ((0, -1, 0), (-1, 0, 0))}
_ORIGIN = {"U": (-1, 1, -1), "R": (1, 1, 1), "F": (-1, 1, 1), "D": (-1, -1, 1), "L": (-1, 1, -1), "B": (1, 1, -1)}


def _build_geo():
    geo = {}
    for fi, f in enumerate(FACE_SLOTS):
        dr, dc = _GRID[f]
        o = _ORIGIN[f]
        for r in range(3):
            for c in range(3):
                geo[fi * 9 + r * 3 + c] = (tuple(o[k] + r * dr[k] + c * dc[k] for k in range(3)), _NORM[f])
    return geo


_GEO = _build_geo()
_LOOKUP = {v: k for k, v in _GEO.items()}


def _rot_cw(v, ax):
    v = np.array(v, dtype=float)
    a = np.array(ax, dtype=float)
    par = (v @ a) * a
    return tuple(int(round(x)) for x in (par + np.cross(v - par, a)))


def face_move(state, face):
    ax = _NORM[face]
    out = list(state)
    for i, (pos, nrm) in _GEO.items():
        if sum(p * q for p, q in zip(pos, ax)) == 1:
            out[_LOOKUP[(_rot_cw(pos, ax), _rot_cw(nrm, ax))]] = state[i]
    return "".join(out)


def apply_solution(state, solution):
    for move in solution.split():
        turns = 1 if len(move) == 1 else (3 if move[1] == "'" else 2)
        for _ in range(turns):
            state = face_move(state, move[0])
    return state


def verify_solution(state, solution):
    """kociemba 会放过一部分非法状态并给出错的解法，所以解法要在三维模型上真的转一遍。"""
    return apply_solution(state, solution) == "".join(f * 9 for f in FACE_SLOTS)


def selftest():
    rng = np.random.default_rng(1)
    solved = "".join(f * 9 for f in FACE_SLOTS)

    def scramble():
        s = solved
        for _ in range(int(rng.integers(1, 30))):
            s = face_move(s, FACE_SLOTS[int(rng.integers(6))])
        return s

    bad = sum(cube_state_problem(scramble()) is not None for _ in range(3000))
    print("校验器：3000 个随机打乱的状态，误判 %d 个" % bad)

    # 镜像角块：U/D 色不在首位时，把同一角块的另外两色对调，必须被拦下
    mirror_total = mirror_caught = 0
    for _ in range(200):
        s = scramble()
        center = {f: s[i] for f, i in zip(FACE_SLOTS, CENTER_IDX)}
        for tri in _CORNERS:
            ud = [k for k in range(3) if s[tri[k]] in (center["U"], center["D"])]
            if len(ud) != 1 or ud[0] == 0:
                continue
            a, b = [k for k in range(3) if k != ud[0]]
            t = list(s)
            t[tri[a]], t[tri[b]] = t[tri[b]], t[tri[a]]
            mirror_total += 1
            mirror_caught += cube_state_problem("".join(t)) is not None
    print("校验器：%d 个镜像角块，拦下 %d 个" % (mirror_total, mirror_caught))

    base = np.array([[96, -20, 57], [40, 50, 45], [45, 2, -45], [85, -1.5, 0], [68, 41, 66], [69, -54, 33]],
                    np.float32)
    non_center = [i for i in range(N_POINTS) if i not in CENTER_IDX]
    trials = 300
    stat = Counter()

    def corrupt(feats, truth, pool, n):
        out = feats.copy()
        for i in rng.choice(pool, size=n, replace=False):
            out[i] = base[(truth[i] + 1 + int(rng.integers(5))) % 6] + rng.normal(0, 1.0, 3)
        return out

    for _ in range(trials):
        truth = np.array([FACE_SLOTS.index(ch) for ch in scramble()])
        feats = base[truth] + rng.normal(0, 3.0, (N_POINTS, 3)).astype(np.float32)
        for name, n in (("无错", 0), ("错 1 块", 1), ("错 2 块", 2)):
            wrong = feats if n == 0 else corrupt(feats, truth, non_center, n)
            labels, corr, _ = correct_labels(wrong, classify(wrong))
            if corr is None:
                stat[name + "：判失败"] += 1
            elif (labels == truth).all():
                stat[name + "：全对"] += 1
            else:
                stat[name + "：改错"] += 1
        broken_center = corrupt(feats, truth, CENTER_IDX, 1)
        stat["中心块读错：被识别为光照异常"] += classify(broken_center)["min_center_dist"] < MIN_CENTER_DIST
    print("分类与纠错（%d 次，噪声 σ=3，被改错的块不是中心块）：" % trials)
    for name in ("无错", "错 1 块", "错 2 块"):
        print("  %s：全对 %d，判失败 %d，改错 %d" % (
            name, stat[name + "：全对"], stat[name + "：判失败"], stat[name + "：改错"]))
    print("  中心块读错 %d 次：被判为光照异常 %d 次" % (trials, stat["中心块读错：被识别为光照异常"]))
    solved_n = 0
    if kociemba is not None:
        for _ in range(20):
            s = scramble()
            solved_n += verify_solution(s, kociemba.solve(s))
        print("kociemba：随机 20 个状态求解后，在三维模型上转一遍能还原 %d 个" % solved_n)
    else:
        print("kociemba：未安装，跳过求解验证")
    # 错 2 块时若两块错读的颜色恰好互相补偿数量，又碰巧存在合法的单块改判，会改错；
    # 这是原理上的盲区，只要求它足够少见。
    ok = (bad == 0 and mirror_caught == mirror_total
          and stat["无错：全对"] == trials and stat["错 1 块：全对"] == trials
          and stat["错 2 块：改错"] * 20 <= trials
          and stat["中心块读错：被识别为光照异常"] == trials
          and solved_n == (20 if kociemba is not None else 0))
    return 0 if ok else 1


def main():
    parser = argparse.ArgumentParser(description="魔方视觉识别 v2")
    parser.add_argument("--images", nargs="+", metavar="JPG", help="离线：按摄像头顺序给四张图")
    parser.add_argument("--check-points", action="store_true", help="配合 --images：报告每个采样点离色块边缘的余量")
    parser.add_argument("--selftest", action="store_true", help="运行自检")
    args = parser.parse_args()
    if args.selftest:
        return selftest()
    if args.images:
        if len(args.images) != len(CAM_IDS):
            print("需要按摄像头顺序给 %d 张图" % len(CAM_IDS))
            return 2
        return run_images(args.images, args.check_points)
    if tk is None:
        print("没有 tkinter/PIL，无法启动界面；可用 --images 离线识别")
        return 2
    root = tk.Tk()
    App(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
