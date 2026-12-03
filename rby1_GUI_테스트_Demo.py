# RB-Y1 GUI 컨트롤러
# 레인보우로보틱스 RB-Y1 (A / M / UB) 로봇을 GUI로 자유롭게 조작하는 프로그램.
# 같은 폴더의 예제(00_helper.py, rby1_zero.py, rby1_demomotion.py, rby1_wingle.py)를 참고해 작성.
#
# 기능
#   1) 연결 / 전원 / 서보 / 컨트롤 매니저 초기화, 폴트 리셋
#   2) 관절 제어 : 몸통·오른팔·왼팔·머리 슬라이더(deg) → 이동
#   3) 포즈 & 시퀀스 : 프리셋 포즈, 현재 자세 저장, 저장 포즈를 순서대로 자동 실행(반복)
#   4) 카테시안 조그 : 오른손/왼손 끝점을 X/Y/Z 방향으로 mm 단위 이동
#   5) 주행 : 모바일 베이스 전/후/좌/우/회전 (버튼 누르고 있는 동안, 키보드 W/A/S/D/Q/E)
#   6) 비상 정지(STOP) : 모든 동작 즉시 취소 (Space 키)
#
# 실행 (rby1-sdk 가 설치된 comPy310Env 사용)
#   C:\KONG_2027Prg\comPy310Env\Scripts\python.exe rby1_gui_controller.py
#
# 주의 : 실제 로봇에서는 주변에 충분한 공간을 확보한 뒤 사용하세요.

import contextlib
import importlib
import io
import json
import logging
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

import numpy as np
import rby1_sdk as rby

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

# 00_helper.py 의 기본 주소/모델을 그대로 사용 (없으면 기본값)
try:
    _helper = importlib.import_module("00_helper")
    DEFAULT_ADDRESS = getattr(_helper, "ip_address_port", "192.168.21.128:50051")
    DEFAULT_MODEL = getattr(_helper, "robot_type", "m")
except Exception:
    DEFAULT_ADDRESS = "192.168.21.128:50051"
    DEFAULT_MODEL = "m"

POSE_FILE = os.path.join(HERE, "rby1_gui_poses.json")
PARTS = ["torso", "right_arm", "left_arm", "head"]
PART_LABEL = {"torso": "몸통", "right_arm": "오른팔", "left_arm": "왼팔", "head": "머리"}

# 프리셋 포즈 (deg). 몸통 DOF 가 다른 모델(UB: 2축)은 길이가 안 맞으면 0 으로 채움
PRESETS = {
    "제로 자세": {"torso": [0] * 6, "right_arm": [0] * 7, "left_arm": [0] * 7, "head": [0, 0]},
    "준비 자세": {
        "torso": [0, 45, -90, 45, 0, 0],
        "right_arm": [0, -5, 0, -120, 0, 30, 0],
        "left_arm": [0, 5, 0, -120, 0, 30, 0],
        "head": [0, 0],
    },
    "제어 전 자세": {
        "torso": np.rad2deg([0.0, 0.1, -0.2, 0.1, 0.0, 0.0]).tolist(),
        "right_arm": np.rad2deg([0.2, -0.2, 0.0, -1.0, 0, 0.7, 0.0]).tolist(),
        "left_arm": np.rad2deg([0.2, 0.2, 0.0, -1.0, 0, 0.7, 0.0]).tolist(),
        "head": [0, 0],
    },
    "데모 자세": {
        "torso": [0, 30, -60, 30, 0, 0],
        "right_arm": [-45, -30, 0, -90, 0, 45, 0],
        "left_arm": [-45, 30, 0, -90, 0, 45, 0],
        "head": [0, 0],
    },
    "양팔 앞으로": {
        "torso": [0, 30, -60, 30, 0, 0],
        "right_arm": [-90, -10, 0, -10, 0, 0, 0],
        "left_arm": [-90, 10, 0, -10, 0, 0, 0],
        "head": [0, 15],
    },
}

# 기본 자동 시퀀스 (손 흔들기 데모)
DEMO_SEQUENCE = [
    {"name": "준비", "pose": PRESETS["준비 자세"], "time": 3.0, "wait": 0.5},
    {"name": "오른손 들기", "pose": {**PRESETS["준비 자세"], "right_arm": [-150, -20, 0, -60, 0, 0, 0]}, "time": 2.0, "wait": 0.2},
    {"name": "흔들기 1", "pose": {**PRESETS["준비 자세"], "right_arm": [-150, -20, 30, -60, 0, 0, 0], "head": [20, 0]}, "time": 0.8, "wait": 0.0},
    {"name": "흔들기 2", "pose": {**PRESETS["준비 자세"], "right_arm": [-150, -20, -30, -60, 0, 0, 0], "head": [-20, 0]}, "time": 0.8, "wait": 0.0},
    {"name": "흔들기 3", "pose": {**PRESETS["준비 자세"], "right_arm": [-150, -20, 30, -60, 0, 0, 0], "head": [20, 0]}, "time": 0.8, "wait": 0.0},
    {"name": "준비 복귀", "pose": PRESETS["준비 자세"], "time": 2.0, "wait": 0.5},
]


# ── 추가 데모 시퀀스 (관절 방향은 시뮬레이터 FK 로 확인함) ─────────────
#   torso_3 + : 상체 앞으로 숙임 / arm_0 -170 : 팔 위로 / arm_1 ∓90 : 팔 옆으로
#   head_0 : 좌우 회전 / head_1 : 상하 / torso_5 : 허리 좌우 회전
def _pose(**kw):
    return {**PRESETS["준비 자세"], **kw}


def _step(name, pose, t, wait=0.0):
    return {"name": name, "pose": pose, "time": t, "wait": wait}


_READY = PRESETS["준비 자세"]
EXTRA_SEQUENCES = {
    "머리 둘러보기": [
        _step("준비", _READY, 2.0, 0.3),
        _step("왼쪽 보기", _pose(head=[45, 0]), 1.2, 0.3),
        _step("왼쪽 아래", _pose(head=[45, 20]), 0.8, 0.2),
        _step("오른쪽 아래", _pose(head=[-45, 20]), 2.0, 0.3),
        _step("오른쪽 위", _pose(head=[-45, -15]), 0.8, 0.2),
        _step("정면", _READY, 1.2, 0.3),
    ],
    "인사하기": [
        _step("준비", _READY, 2.0, 0.3),
        _step("숙이기", _pose(torso=[0, 45, -90, 85, 0, 0], head=[0, 15]), 1.5, 1.0),
        _step("펴기", _READY, 1.5, 0.3),
    ],
    "만세": [
        _step("준비", _READY, 2.0, 0.3),
        _step("만세 1", _pose(right_arm=[-170, -25, 0, -10, 0, 0, 0], left_arm=[-170, 25, 0, -10, 0, 0, 0]), 1.8, 0.6),
        _step("내리기", _READY, 1.5, 0.2),
        _step("만세 2", _pose(right_arm=[-170, -25, 0, -10, 0, 0, 0], left_arm=[-170, 25, 0, -10, 0, 0, 0]), 1.5, 0.6),
        _step("준비 복귀", _READY, 1.8, 0.3),
    ],
    "양팔 스트레칭": [
        _step("준비", _READY, 2.0, 0.3),
        _step("양팔 벌리기", _pose(right_arm=[0, -90, 0, -10, 0, 0, 0], left_arm=[0, 90, 0, -10, 0, 0, 0]), 2.0, 0.5),
        _step("양팔 위로", _pose(right_arm=[-170, -25, 0, -10, 0, 0, 0], left_arm=[-170, 25, 0, -10, 0, 0, 0]), 2.0, 0.5),
        _step("양팔 벌리기", _pose(right_arm=[0, -90, 0, -10, 0, 0, 0], left_arm=[0, 90, 0, -10, 0, 0, 0]), 2.0, 0.5),
        _step("준비 복귀", _READY, 2.0, 0.3),
    ],
    "허리 비틀기": [
        _step("준비", _READY, 2.0, 0.3),
        _step("왼쪽", _pose(torso=[0, 45, -90, 45, 0, 45], head=[20, 0]), 1.5, 0.3),
        _step("오른쪽", _pose(torso=[0, 45, -90, 45, 0, -45], head=[-20, 0]), 2.5, 0.3),
        _step("왼쪽", _pose(torso=[0, 45, -90, 45, 0, 45], head=[20, 0]), 2.5, 0.3),
        _step("정면", _READY, 1.5, 0.3),
    ],
    "손 흔들기": DEMO_SEQUENCE,
}

# 데모 메뉴: (표시 이름, 종류, 인자). 종류 None = 구분선
DEMO_MENU = [
    ("── 모션 데모 (rby1_demomotion) ──", None, None),
    ("★ 전체 데모 연속 실행", "dm_all", None),
    ("제어 전 자세", "dm", "move_to_pre_control_pose"),
    ("관절 위치 1 (팔꿈치 90°)", "dm", "example_joint_position_command_1"),
    ("관절 위치 2 (전신 자세)", "dm", "example_joint_position_command_2"),
    ("관절 위치 3 (전신 한 번에)", "dm", "example_joint_position_command_3"),
    ("카테시안 1 (양손 앞으로)", "dm", "example_cartesian_command_1"),
    ("카테시안 2 (몸통+양손)", "dm", "example_cartesian_command_2"),
    ("카테시안 3", "dm", "example_cartesian_command_3"),
    ("임피던스 제어 1", "dm", "example_impedance_control_command_1"),
    ("상대 명령 1 (양손 간격 유지)", "dm", "example_relative_command_1"),
    ("최적 제어 1", "dm", "example_optimal_control_1"),
    ("최적 제어 2", "dm", "example_optimal_control_2"),
    ("최적 제어 3 (무게중심)", "dm", "example_optimal_control_3"),
    ("혼합 명령 1 (몸통 최적+오른팔)", "dm", "example_mixed_command_1"),
    ("혼합 명령 2 (+왼팔 중력보상)", "dm", "example_mixed_command_2"),
    ("홈 자세 1 (팔 내림)", "dm", "go_to_home_pose_1"),
    ("홈 자세 2 (전체 0°)", "dm", "go_to_home_pose_2"),
    ("── 위글 (rby1_wingle) ──", None, None),
    ("몸통 원형 위글", "wiggle", None),
    ("── 추가 데모 ──", None, None),
    ("머리 둘러보기", "seq", "머리 둘러보기"),
    ("인사하기", "seq", "인사하기"),
    ("만세", "seq", "만세"),
    ("양팔 스트레칭", "seq", "양팔 스트레칭"),
    ("허리 비틀기", "seq", "허리 비틀기"),
    ("제자리 한 바퀴 회전 (주행)", "spin", None),
]

# 각 모션 데모가 하는 동작 설명 (화면 표시용)
DM_DESC = {
    "move_to_pre_control_pose": "몸통·양팔을 살짝 굽힌 '제어 전 자세'로 이동",
    "example_joint_position_command_1": "몸통을 펴고 양팔 팔꿈치를 90° 굽힘 (부위별 관절 위치)",
    "example_joint_position_command_2": "몸통을 숙이고 양팔을 앞으로 모음 (전신 관절 위치)",
    "example_joint_position_command_3": "같은 전신 자세를 20축 한 번에 명령",
    "example_cartesian_command_1": "양손을 앞 0.5m·높이 1.0m로, 손목 45° (카테시안)",
    "example_cartesian_command_2": "몸통 30° 기울이고 양손을 높이 1.2m로 (전신 카테시안)",
    "example_cartesian_command_3": "몸통 기울인 채 양손을 몸통 기준 아래로 (카테시안)",
    "example_impedance_control_command_1": "같은 목표를 부드럽게 따라감 (임피던스 제어)",
    "example_relative_command_1": "오른손 이동, 왼손은 오른손 옆 0.8m를 유지하며 따라감",
    "example_optimal_control_1": "몸통·양손 목표 + 팔 회전을 최적화로 풀어 이동",
    "example_optimal_control_2": "양손을 0.4m 앞으로 모음 (최적 제어)",
    "example_optimal_control_3": "무게중심을 낮춰 상체를 숙임 (최적 제어)",
    "example_mixed_command_1": "몸통은 최적 제어로 숙이고, 오른팔은 관절 위치",
    "example_mixed_command_2": "몸통 30° 회전 + 오른팔 이동, 왼팔은 중력보상(힘 뺌)",
    "go_to_home_pose_1": "몸통 펴고 양팔을 옆으로 내림 (홈 자세 1)",
    "go_to_home_pose_2": "모든 관절을 0°로 (홈 자세 2)",
}

# rby1_demomotion.main() 의 실행 순서
DM_ALL_ORDER = [
    "move_to_pre_control_pose", "example_joint_position_command_1", "example_joint_position_command_2",
    "example_cartesian_command_1", "example_cartesian_command_2", "example_cartesian_command_3",
    "example_impedance_control_command_1", "example_relative_command_1", "example_joint_position_command_3",
    "example_optimal_control_1", "example_optimal_control_2", "example_optimal_control_3",
    "example_mixed_command_1", "example_mixed_command_2", "go_to_home_pose_2",
]
# 함수 이름 → 메뉴 표시 이름 / 메뉴 줄 번호 (진행 표시·목록 강조용)
DM_LABEL = {arg: label for label, kind, arg in DEMO_MENU if kind == "dm"}
DM_ITEM = {arg: i for i, (label, kind, arg) in enumerate(DEMO_MENU) if kind == "dm"}

logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s")


# 테마 팔레트 (다크)
C = {
    "bg": "#1e1f24",      # 창 배경
    "bg2": "#26282e",     # 선택된 탭
    "panel": "#2d3038",   # 버튼/헤더
    "hover": "#3a3e48",
    "field": "#15161a",   # 입력칸/로그/슬라이더 홈
    "border": "#3c404a",
    "sel": "#2f4a6d",
    "fg": "#e3e5ea",
    "muted": "#8b909c",
    "accent": "#64b5f6",  # 파랑 (현재값, 제목)
    "target": "#ffb74d",  # 주황 (목표값)
    "ok": "#81c784",
    "err": "#ef5350",
    "sdk": "#ce93d8",
    "trough": "#3a3e48",  # 슬라이더 홈 (레버 = accent)
    "line": "#353841",    # 구역(묶음 상자) 테두리 — 옅게
}


LOG_FONT = ("Consolas", 11)  # 로그 글꼴 (터미널과 비슷한 크기)
UI_FAMILY, UI_SIZE = "맑은 고딕", 11  # 메인 화면 글꼴


class _LogWriter(io.TextIOBase):
    """print() 출력을 줄 단위로 GUI 로그에 전달 (rby1_demomotion 예제 출력용)."""

    def __init__(self, log):
        self._log, self._buf = log, ""

    def write(self, s):
        self._buf += s
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            if line.strip():
                self._log(f"   ({line.strip()})")
        return len(s)


class RoundStopButton(tk.Canvas):
    """둥근 비상 정지 버튼 (Canvas 로 직접 그림). 납작한 원 + 어두운 테두리, 버튼 위에서 떼야 실행."""

    FACE, HOVER, PRESS = "#c8594b", "#d46759", "#ad4a3e"   # 버튼 면 (평소 / 마우스 올림 / 누름)
    RING = "#4f2e2c"                                      # 바깥 테두리

    def __init__(self, master, command, size=108, bg=None):
        super().__init__(master, width=size, height=size, bg=bg or C["bg"],
                         highlightthickness=0, bd=0, cursor="hand2")
        self.command, self.size = command, size
        self._hover = self._pressed = False
        self.bind("<Enter>", lambda e: self._set(hover=True))
        self.bind("<Leave>", lambda e: self._set(hover=False, pressed=False))
        self.bind("<ButtonPress-1>", lambda e: self._set(pressed=True))
        self.bind("<ButtonRelease-1>", self._release)
        self._draw()

    def _set(self, hover=None, pressed=None):
        if hover is not None:
            self._hover = hover
        if pressed is not None:
            self._pressed = pressed
        self._draw()

    def _release(self, e):
        fire = self._pressed and 0 <= e.x <= self.winfo_width() and 0 <= e.y <= self.winfo_height()
        self._set(pressed=False)
        if fire:
            self.command()

    def _draw(self):
        self.delete("all")
        s = self.size
        ring = max(6, round(s * 0.08))                      # 테두리 두께
        self.create_oval(1, 1, s - 1, s - 1, fill=self.RING, outline="")
        face = self.PRESS if self._pressed else (self.HOVER if self._hover else self.FACE)
        self.create_oval(1 + ring, 1 + ring, s - 1 - ring, s - 1 - ring, fill=face, outline="")
        cx, cy = s / 2, s / 2
        self.create_text(cx, cy - s * 0.06, text="STOP", fill="white", font=(UI_FAMILY, int(s * 0.2), "bold"))
        self.create_text(cx, cy + s * 0.2, text="Space", fill="white", font=(UI_FAMILY, int(s * 0.085), "bold"))


class RobotPreview(tk.Canvas):
    """관절 각도로 그린 단순화 로봇 그림 (위: 정면, 아래: 측면).
    목표(슬라이더 값) = 회색 몸체로 진하게, 현재(로봇에서 받은 값) = 파란 윤곽선으로 겹쳐 그림.
    좌표: X 앞, Y 왼쪽, Z 위 (m). 길이는 대략값이고, 손목(arm_4~6)은 그리지 않는 단순화 모델."""

    BASE_TOP, LA, LB = 0.20, 0.33, 0.33          # 바퀴 베이스 윗면 / 몸통 아래 링크 2개
    SW, SH, NECK = 0.20, 0.38, 0.47               # 어깨 반폭 / 어깨 높이 / 목 높이 (상체 기준)
    L1, L2 = 0.27, 0.25                           # 위팔 / 아래팔
    METAL, METAL2, DARK, EYE = "#5a6170", "#7b869a", "#111317", "#64b5f6"

    def __init__(self, master, width=230, height=520):
        super().__init__(master, width=width, height=height, bg=C["bg"], highlightthickness=0)
        self.target = self.current = None
        self.bind("<Configure>", lambda e: self.redraw())

    def set_target(self, pose):
        self.target = pose
        self.redraw()

    def set_current(self, pose):
        self.current = pose
        self.redraw()

    # ── 기구학 (단순화) ──
    @staticmethod
    def _rx(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

    @staticmethod
    def _ry(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    @staticmethod
    def _rz(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def _skeleton(self, pose):
        def q(part, n):
            v = pose.get(part)
            v = [] if v is None else list(v)   # 로봇 현재값은 numpy 배열 → 'or' 로 검사하면 오류
            return np.deg2rad(v if len(v) == n else [0.0] * n)   # DOF 가 다르면(UB 등) 0° 로
        t, ra, la, hd = q("torso", 6), q("right_arm", 7), q("left_arm", 7), q("head", 2)
        rx, ry, rz = self._rx, self._ry, self._rz
        P = np.array([0.0, 0.0, self.BASE_TOP])
        R1 = rx(t[0]) @ ry(t[1])                         # torso_0 roll, torso_1 pitch
        knee = P + R1 @ [0, 0, self.LA]
        R2 = R1 @ ry(t[2])                               # torso_2 pitch
        hip = knee + R2 @ [0, 0, self.LB]
        U = R2 @ ry(t[3]) @ rx(t[4]) @ rz(t[5])          # torso_3 pitch(+ 앞으로 숙임), torso_4 roll, torso_5 yaw

        def arm(side, a):                                # arm_0 pitch(- 앞/위로), arm_1 roll(오른팔 - 바깥), arm_2 yaw, arm_3 팔꿈치
            S = hip + U @ [0, side * self.SW, self.SH]
            Ra = U @ ry(a[0]) @ rx(a[1]) @ rz(a[2])
            E = S + Ra @ [0, 0, -self.L1]
            W = E + Ra @ ry(a[3]) @ [0, 0, -self.L2]
            return S, E, W

        neck = hip + U @ [0, 0, self.NECK]
        Rh = U @ rz(hd[0]) @ ry(hd[1])                   # head_0 좌우, head_1 상하(+ 아래)
        return {"P": P, "knee": knee, "hip": hip, "U": U, "neck": neck, "Rh": Rh,
                "head": neck + Rh @ [0, 0, 0.10], "right": arm(-1, ra), "left": arm(1, la)}

    # ── 그리기 ──
    def redraw(self):
        self.delete("all")
        w, h = max(self.winfo_width(), 50), max(self.winfo_height(), 100)
        ph = h / 2
        for k, (view, label) in enumerate((("front", "정면"), ("side", "측면 (오른쪽에서)"))):
            y0 = k * ph
            if k:
                self.create_line(8, y0, w - 8, y0, fill=C["line"])
            self.create_text(8, y0 + 6, text=label, anchor="nw", fill=C["muted"], font=(UI_FAMILY, UI_SIZE - 2, "bold"))
            s = min((w - 10) / 1.5, (ph - 26) / 2.05)                   # 화면 배율 (px/m)
            cx, by = w / 2, y0 + ph - 10                                  # 원점(바닥)의 화면 위치
            if view == "front":
                proj = lambda p, cx=cx, by=by, s=s: (cx + p[1] * s, by - p[2] * s, p[0])     # (화면x, 화면y, 깊이)
            else:
                proj = lambda p, cx=cx, by=by, s=s: (cx + p[0] * s, by - p[2] * s, -p[1])
            if self.target is not None:
                self._draw_robot(self._skeleton(self.target), proj, s, view, ghost=False)
            if self.current is not None:
                self._draw_robot(self._skeleton(self.current), proj, s, view, ghost=True)
        self.create_text(w - 8, 6, anchor="ne", fill=C["muted"], font=(UI_FAMILY, UI_SIZE - 3),
                         text="■ 목표   □ 현재" if self.current is not None else "■ 목표 (슬라이더)")

    @staticmethod
    def _hull(pts):
        pts = sorted(set(pts))
        if len(pts) < 3:
            return pts

        def cross(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        lo, up = [], []
        for p in pts:
            while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
                lo.pop()
            lo.append(p)
        for p in reversed(pts):
            while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
                up.pop()
            up.append(p)
        return lo[:-1] + up[:-1]

    def _draw_robot(self, sk, proj, s, view, ghost):
        acc = C["accent"]
        fill = "" if ghost else self.METAL
        edge = acc if ghost else self.METAL2

        def box(center, R, size, col=None):
            hx, hy, hz = np.asarray(size) / 2
            pts = [proj(center + R @ [sx * hx, sy * hy, sz * hz])[:2]
                   for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
            poly = [round(c, 1) for p in self._hull([(round(x, 1), round(y, 1)) for x, y in pts]) for c in p]
            self.create_polygon(poly, fill="" if ghost else (col or fill), outline=edge, width=2 if ghost else 1)

        def line(a, b, width):
            (x1, y1, _), (x2, y2, _) = proj(a), proj(b)
            if ghost:
                self.create_line(x1, y1, x2, y2, fill=acc, width=2, capstyle="round")
            else:
                self.create_line(x1, y1, x2, y2, fill=self.METAL, width=max(3, width * s), capstyle="round")

        def dot(p, r):
            x, y, _ = proj(p)
            rr = max(2, r * s)
            self.create_oval(x - rr, y - rr, x + rr, y + rr, fill="" if ghost else self.METAL2, outline=edge)

        def draw_arm(a):
            S, E, W = a
            line(S, E, 0.075)
            line(E, W, 0.065)
            for p, r in ((S, 0.05), (E, 0.04), (W, 0.045)):
                dot(p, r)

        # 바퀴 베이스 (고정)
        I3 = np.eye(3)
        box(np.array([0, 0, 0.11]), I3, (0.55, 0.50, 0.18))
        if not ghost:
            for wy in ((-0.2, 0.2) if view == "front" else (-0.17, 0.17)):
                p = [0, wy, 0.05] if view == "front" else [wy, 0, 0.05]
                x, y, _ = proj(np.array(p))
                r = 0.055 * s
                self.create_oval(x - r, y - r, x + r, y + r, fill=self.DARK, outline="")
        # 앞뒤 순서: 화면에서 먼 팔 → 몸 → 가까운 팔
        arms = sorted((sk["right"], sk["left"]), key=lambda a: proj(a[0])[2])
        draw_arm(arms[0])
        line(sk["P"], sk["knee"], 0.11)
        line(sk["knee"], sk["hip"], 0.10)
        dot(sk["knee"], 0.05)
        dot(sk["hip"], 0.05)
        U = sk["U"]
        box(sk["hip"] + U @ [0, 0, 0.22], U, (0.20, 0.36, 0.40))         # 가슴
        line(sk["hip"] + U @ [0, 0, 0.40], sk["neck"], 0.05)              # 목
        Rh = sk["Rh"]
        box(sk["head"], Rh, (0.16, 0.20, 0.16))                            # 머리
        # 눈: 얼굴(앞면)이 보이는 쪽이면 표시
        fwd = Rh @ [1, 0, 0]
        if fwd[0] > 0.2:   # 얼굴이 앞(+X)을 향할 때만 (정면: 보는 사람 쪽, 측면: 오른쪽)
            for ey in ((-0.045, 0.045) if view == "front" else (0.0,)):
                x, y, _ = proj(sk["head"] + Rh @ [0.081, ey, 0.01])
                r = 0.022 * s
                self.create_oval(x - r, y - r, x + r, y + r, fill="" if ghost else self.EYE, outline=acc if ghost else "")
        draw_arm(arms[1])


def fmt_deg(v):
    return "[" + ", ".join(f"{x:.1f}" for x in v) + "]"


def fmt_mm(v_m):
    x, y, z = np.asarray(v_m, dtype=float) * 1000
    return f"X {x:+8.1f}  Y {y:+8.1f}  Z {z:+8.1f}"


# ════════════════════════════════════════════════════════════════════
#  로봇 제어 (GUI 와 분리)
# ════════════════════════════════════════════════════════════════════
class RobotController:
    LIN_VEL, ANG_VEL, ACC = 0.5, np.pi * 0.5, 1.0

    def __init__(self, log):
        self.log = log
        self.robot = None
        self.model = None
        self.idx = {}
        self.dyn = None
        self.dyn_state = None
        self.limits = {}  # part -> (lower_deg, upper_deg)
        self._state_lock = threading.Lock()
        self._state = None
        self._cm_state = None
        self.stop_event = threading.Event()   # STOP (즉시 정지)
        self.soft_stop = threading.Event()    # 데모 멈춤 (현재 동작 마치고 / 위글은 감속 후 정지)
        self._drive_stream = None
        self._demo_params_done = False
        # 화면 표시용 진행 상태: {"title", "step", "desc", "i", "n", "item"} 또는 None
        self.progress = None

    def set_progress(self, title, step, i=1, n=1, desc="", item=None):
        self.progress = {"title": title, "step": step, "i": i, "n": n, "desc": desc,
                         "item": item, "t0": time.monotonic()}

    # ── 연결 ────────────────────────────────────────────────
    @property
    def connected(self):
        return self.robot is not None and self.robot.is_connected()

    def connect(self, address, model):
        self.robot = rby.create_robot(address, model)
        if not self.robot.connect():
            self.robot = None
            raise RuntimeError(f"연결 실패: {address}")
        self.model = self.robot.model()
        self.idx = {
            "torso": list(self.model.torso_idx),
            "right_arm": list(self.model.right_arm_idx),
            "left_arm": list(self.model.left_arm_idx),
            "head": list(self.model.head_idx),
            "mobility": list(self.model.mobility_idx),
        }
        self._load_dynamics()
        self.robot.start_state_update(self._on_state, 20.0)
        self.log(f"연결됨: {address} / 모델 {self.model.model_name}")

    def disconnect(self):
        if self.robot is None:
            return
        try:
            self.drive_stop()
            self.robot.stop_state_update()
            self.robot.disconnect()
        finally:
            self.robot = None
            self.log("연결 해제")

    def _load_dynamics(self):
        """관절 한계·FK 계산용 동역학 모델. 실패해도 나머지 기능은 동작."""
        names = list(self.model.robot_joint_names)
        try:
            self.dyn = self.robot.get_dynamics()
            self.dyn_state = self.dyn.make_state(["base", "ee_right", "ee_left"], names)
            with np.errstate(over="ignore"):  # 바퀴 관절은 한계가 inf
                lo = np.rad2deg(self.dyn.get_limit_q_lower(self.dyn_state))
                hi = np.rad2deg(self.dyn.get_limit_q_upper(self.dyn_state))
            for p in PARTS:
                self.limits[p] = (lo[self.idx[p]], hi[self.idx[p]])
        except Exception as e:
            self.dyn = None
            self.log(f"동역학 모델 로드 실패 (카테시안 조그 비활성): {e}")
            for p in PARTS:
                n = len(self.idx[p])
                self.limits[p] = (np.full(n, -180.0), np.full(n, 180.0))

    def _on_state(self, robot_state, cm_state=None):
        with self._state_lock:
            self._state = robot_state
            self._cm_state = cm_state
            self._state_time = time.monotonic()

    def snapshot(self):
        with self._state_lock:
            return self._state, self._cm_state

    def state_age(self):
        """마지막 상태 수신 후 경과 시간(s). 시뮬레이터 재시작 등으로 상태 스트림이 끊기면 커짐."""
        t = getattr(self, "_state_time", None)
        return float("inf") if t is None else time.monotonic() - t

    def restart_state_update(self):
        """끊긴 상태 수신 스트림을 다시 시작."""
        try:
            self.robot.stop_state_update()
        except Exception:
            pass
        self.robot.start_state_update(self._on_state, 20.0)
        self.log("   SDK: stop_state_update() → start_state_update(20Hz) — 상태 수신 재시작")

    def fresh_state(self):
        """로봇에게 직접 현재 상태를 요청 (저장처럼 정확해야 할 때). 받은 값으로 스냅샷도 갱신."""
        st = self.robot.get_state()
        with self._state_lock:
            self._state = st
        return st

    def current_deg(self, part, fresh=False):
        st = self.fresh_state() if fresh else self.snapshot()[0]
        if st is None:
            return None
        return np.rad2deg(np.array([st.position[i] for i in self.idx[part]]))

    # ── 전원 / 서보 / 컨트롤 매니저 ────────────────────────
    def _call(self, text, fn, *args):
        """SDK 호출 + 로그 (호출문과 반환값 표시)."""
        rv = fn(*args)
        self.log(f"   SDK: {text} → {rv}")
        return rv

    def initialize(self):
        r = self.robot
        if not self._call('is_power_on(".*")', r.is_power_on, ".*"):
            if not self._call('power_on(".*")', r.power_on, ".*"):
                raise RuntimeError("전원 ON 실패")
        if not self._call('is_servo_on(".*")', r.is_servo_on, ".*"):
            if not self._call('servo_on(".*")', r.servo_on, ".*"):
                raise RuntimeError("서보 ON 실패")
        self.reset_fault()
        if not self._call("enable_control_manager()", r.enable_control_manager):
            raise RuntimeError("컨트롤 매니저 활성화 실패")
        self.log("   조작 준비 완료")

    def reset_fault(self):
        st = self._call("get_control_manager_state().state", lambda: self.robot.get_control_manager_state().state)
        if st in (rby.ControlManagerState.State.MajorFault, rby.ControlManagerState.State.MinorFault):
            if not self._call("reset_fault_control_manager()", self.robot.reset_fault_control_manager):
                raise RuntimeError("폴트 리셋 실패")

    def power_off(self):
        self._call("disable_control_manager()", self.robot.disable_control_manager)
        self._call('servo_off(".*")', self.robot.servo_off, ".*")
        self._call('power_off(".*")', self.robot.power_off, ".*")

    # ── 관절 이동 ──────────────────────────────────────────
    def _fit(self, part, values_deg):
        """길이가 DOF 와 맞으면 관절 한계로 클램핑한 rad 배열, 아니면 None."""
        n = len(self.idx[part])
        v = list(values_deg) if values_deg is not None else []
        if len(v) != n:
            return None
        lo, hi = self.limits[part]
        v = np.asarray(v, dtype=float)
        clipped = np.clip(v, lo, hi)
        if not np.allclose(v, clipped):
            self.log(f"  {PART_LABEL[part]}: 관절 한계를 넘는 값은 한계값으로 조정했습니다")
        return np.deg2rad(clipped)

    def move_joints(self, pose_deg, minimum_time):
        """pose_deg: {part: [deg...]} — 포함된 부위만 이동. 완료까지 대기."""
        body = rby.BodyComponentBasedCommandBuilder()
        has_body = False
        for part, setter in (("torso", body.set_torso_command),
                             ("right_arm", body.set_right_arm_command),
                             ("left_arm", body.set_left_arm_command)):
            q = self._fit(part, pose_deg.get(part))
            if q is None and part == "torso" and part in pose_deg:
                q = np.zeros(len(self.idx[part]))  # DOF 다른 모델(UB) 대비
            if q is not None:
                setter(rby.JointPositionCommandBuilder().set_minimum_time(minimum_time).set_position(q))
                has_body = True

        comp = rby.ComponentBasedCommandBuilder()
        if has_body:
            comp.set_body_command(body)
        q_head = self._fit("head", pose_deg.get("head")) if self.idx["head"] else None
        if q_head is not None:
            comp.set_head_command(rby.HeadCommandBuilder().set_command(
                rby.JointPositionCommandBuilder().set_minimum_time(minimum_time).set_position(q_head)))
        if not has_body and q_head is None:
            raise RuntimeError("이동할 관절 값이 없습니다")

        # 실행할 명령 내용을 로그로 표시
        sent = []
        for part in ("torso", "right_arm", "left_arm", "head"):
            if part in pose_deg and (part != "head" or q_head is not None):
                q = q_head if part == "head" else self._fit(part, pose_deg[part])
                if q is None:
                    q = np.zeros(len(self.idx[part]))
                sent.append(part)
                self.log(f"   · {PART_LABEL[part]:<4} 목표[deg] = {fmt_deg(np.rad2deg(q))}")
        body_parts = [p for p in sent if p != "head"]
        desc = []
        if body_parts:
            desc.append("body{" + ", ".join(body_parts) + "}")
        if "head" in sent:
            desc.append("head")
        self.log(f"   SDK: send_command(JointPositionCommand → {' + '.join(desc)}, "
                 f"minimum_time={minimum_time:.1f}s, priority=10)")

        t0 = time.monotonic()
        rv = self.robot.send_command(rby.RobotCommandBuilder().set_command(comp), 10).get()
        self.log(f"   결과: finish_code={rv.finish_code.name}  ({time.monotonic() - t0:.2f}s)")
        if rv.finish_code != rby.RobotCommandFeedback.FinishCode.Ok:
            raise RuntimeError(f"관절 이동 실패: {rv.finish_code.name}")

    # ── 카테시안 조그 ──────────────────────────────────────
    def ee_transform(self, arm):
        st, _ = self.snapshot()
        if self.dyn is None or st is None:
            return None
        self.dyn_state.set_q(np.asarray(st.position))
        self.dyn.compute_forward_kinematics(self.dyn_state)
        link = 1 if arm == "right_arm" else 2
        return self.dyn.compute_transformation(self.dyn_state, 0, link)

    def move_ee_relative(self, arm, delta_m, minimum_time):
        T = self.ee_transform(arm)
        if T is None:
            raise RuntimeError("카테시안 조그 불가 (동역학 모델/상태 없음)")
        T = T.copy()
        p0 = T[:3, 3].copy()
        T[:3, 3] += np.asarray(delta_m)
        ee = "ee_right" if arm == "right_arm" else "ee_left"
        self.log(f"   · 현재[mm] = {fmt_mm(p0)}")
        self.log(f"   · 목표[mm] = {fmt_mm(T[:3, 3])}  (Δ {fmt_mm(delta_m)})")
        self.log(f"   SDK: send_command(CartesianCommand add_target('base', '{ee}', T), "
                 f"minimum_time={minimum_time:.1f}s, priority=10)")
        t0 = time.monotonic()
        cart = (rby.CartesianCommandBuilder()
                .add_target("base", ee, T, self.LIN_VEL, self.ANG_VEL, self.ACC)
                .set_minimum_time(minimum_time)
                .set_stop_position_tracking_error(1e-3)
                .set_stop_orientation_tracking_error(1e-4))
        body = rby.BodyComponentBasedCommandBuilder()
        (body.set_right_arm_command if arm == "right_arm" else body.set_left_arm_command)(cart)
        rv = self.robot.send_command(rby.RobotCommandBuilder().set_command(
            rby.ComponentBasedCommandBuilder().set_body_command(body)), 10).get()
        self.log(f"   결과: finish_code={rv.finish_code.name}  ({time.monotonic() - t0:.2f}s)")
        if rv.finish_code != rby.RobotCommandFeedback.FinishCode.Ok:
            raise RuntimeError(f"카테시안 이동 실패 (작업영역 밖일 수 있음): {rv.finish_code.name}")

    # ── 주행 (모바일 베이스) ───────────────────────────────
    def drive(self, vx, vy, wz):
        if not self.idx.get("mobility"):
            return
        if self._drive_stream is None:
            self._drive_stream = self.robot.create_command_stream(10)
            self._last_drive = None
            self.log("   SDK: create_command_stream(priority=10) — 주행 스트림 시작 (10Hz 전송)")
        v = (round(vx, 3), round(vy, 3), round(wz, 3))
        if v != self._last_drive:  # 속도가 바뀔 때만 로그
            self._last_drive = v
            self.log(f"   SDK: stream.send_command(SE2VelocityCommand vx={vx:+.2f} m/s, vy={vy:+.2f} m/s, "
                     f"wz={np.rad2deg(wz):+.1f} deg/s, hold=0.4s)")
        cmd =(rby.SE2VelocityCommandBuilder()
               .set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(0.4))
               .set_velocity(np.array([vx, vy], dtype=float), float(wz))
               .set_minimum_time(0.1))
        rc = rby.RobotCommandBuilder().set_command(
            rby.ComponentBasedCommandBuilder().set_mobility_command(
                rby.MobilityCommandBuilder().set_command(cmd)))
        try:
            self._drive_stream.send_command(rc)
        except RuntimeError as e:  # 스트림 만료(다른 명령에 선점 등) → 새로 만들어 한 번 재시도
            if "expired" not in str(e):
                raise
            self.log("   주행 스트림 만료 → 새 스트림으로 재시도")
            self._drive_stream = self.robot.create_command_stream(10)
            self._drive_stream.send_command(rc)

    def drive_stop(self):
        if self._drive_stream is not None:
            s = self._drive_stream
            try:
                self.drive(0.0, 0.0, 0.0)
                s.cancel()
                self.log("   SDK: stream.cancel() — 주행 정지")
                # 취소 완료 전에 새 스트림/명령을 보내면 그것까지 취소되므로 잠시 대기
                t_end = time.monotonic() + 1.5
                while not s.is_done() and time.monotonic() < t_end:
                    time.sleep(0.05)
                time.sleep(0.2)
            except Exception:
                pass
            self._drive_stream = None

    # ── 데모 ───────────────────────────────────────────────
    def should_stop(self):
        return self.stop_event.is_set() or self.soft_stop.is_set()

    def _demo_module(self):
        """rby1_demomotion.py 를 모듈로 불러와 그 예제 함수를 그대로 사용."""
        if self.model.model_name == "UB":
            raise RuntimeError("rby1_demomotion 데모는 A/M 모델(몸통 6축) 전용입니다")
        return importlib.import_module("rby1_demomotion")

    def apply_demo_params(self):
        """rby1_demomotion.main() 과 같은 제어 파라미터 설정 (연결당 1회)."""
        if self._demo_params_done:
            return
        for k, v in (("default.acceleration_limit_scaling", "1.0"),
                     ("joint_position_command.cutoff_frequency", "5"),
                     ("cartesian_command.cutoff_frequency", "5"),
                     ("default.linear_acceleration_limit", "20"),
                     ("default.angular_acceleration_limit", "10"),
                     ("manipulability_threshold", "1e4")):
            self._call(f'set_parameter("{k}", "{v}")', self.robot.set_parameter, k, v)
        self._demo_params_done = True

    def run_demo_func(self, fn_name):
        dm = self._demo_module()
        self.apply_demo_params()
        self.log(f"   SDK: rby1_demomotion.{fn_name}(robot)")
        t0 = time.monotonic()
        with contextlib.redirect_stdout(_LogWriter(self.log)):  # 예제의 print → 로그
            try:
                rv = getattr(dm, fn_name)(self.robot)
            except SystemExit:  # 예제의 exit(1)
                rv = 1
        self.log(f"   결과: {'Ok' if rv in (None, 0) else '실패'}  ({time.monotonic() - t0:.2f}s)")
        if rv not in (None, 0):
            raise RuntimeError(f"{fn_name} 실패 (finish_code != Ok)")

    def run_demo_all(self):
        n = len(DM_ALL_ORDER)
        for i, fn in enumerate(DM_ALL_ORDER, 1):
            if self.should_stop():
                self.log("데모 중단됨")
                return
            label = DM_LABEL.get(fn, fn)
            self.set_progress("전체 데모", label, i, n, DM_DESC.get(fn, ""), item=DM_ITEM.get(fn))
            self.log(f"  [{i}/{n}] {label} — {DM_DESC.get(fn, '')}")
            try:
                self.run_demo_func(fn)
            except RuntimeError as e:
                if self.stop_event.is_set():
                    self.log("데모 중단됨 (STOP)")
                    return
                self.log(f"✖ {e} — 다음 데모로 계속")

    def wiggle(self, amplitude, period, duration):
        """rby1_wingle.py 의 몸통 원형 위글 (관절 임피던스 + 커맨드 스트림).
        '데모 멈춤' → 감속 후 정지, STOP → 즉시 정지, duration>0 이면 그 시간 후 감속 정지."""
        wg = importlib.import_module("rby1_wingle")
        if len(self.idx["torso"]) != 6:
            raise RuntimeError("위글은 몸통 6축 모델(A/M) 전용입니다")
        amplitude = float(np.clip(amplitude, 0.0, 0.15))
        period = max(1.5, float(period))
        omega = 2.0 * np.pi / period
        self.log(f"   위글: 진폭 {amplitude:.2f} rad, 주기 {period:.1f} s, "
                 f"{'시간 ' + format(duration, '.0f') + ' s' if duration > 0 else '멈출 때까지'}")

        self._call("reset_fault_control_manager()", self.robot.reset_fault_control_manager)
        self._call("enable_control_manager()", self.robot.enable_control_manager)
        ready = {"torso": [0, 45, -90, 45, 0, 0],
                 "right_arm": np.rad2deg(wg._RIGHT_READY).tolist(),
                 "left_arm": np.rad2deg(wg._LEFT_READY).tolist()}
        self.log("   위글 준비 자세로 이동")
        self.move_joints(ready, 4.0)

        st, _ = self.snapshot()
        torso0 = np.array([st.position[i] for i in self.idx["torso"]])
        right0 = [st.position[i] for i in self.idx["right_arm"]]
        left0 = [st.position[i] for i in self.idx["left_arm"]]

        def imp(q, stiff, damp, tlim):
            return (rby.JointImpedanceControlCommandBuilder()
                    .set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(wg._HOLD_TIME))
                    .set_position(q).set_minimum_time(wg._MIN_TIME)
                    .set_stiffness(stiff).set_damping_ratio(damp).set_torque_limit(tlim))

        stream = self.robot.create_command_stream(10)
        self.log("   SDK: create_command_stream(10) + JointImpedanceControlCommand 100Hz 전송")
        t_start = time.monotonic()
        t_stop = None
        try:
            while True:
                now = time.monotonic()
                el = now - t_start
                if self.stop_event.is_set():
                    self.log("   STOP — 위글 즉시 정지")
                    break
                if t_stop is None and (self.soft_stop.is_set() or (duration > 0 and el >= duration)):
                    t_stop = now
                    self.log(f"   감속 시작 ({wg._DECEL_TIME:.1f}s)")
                if t_stop is not None:
                    k = max(0.0, 1.0 - (now - t_stop) / wg._DECEL_TIME)
                else:
                    k = min(1.0, el / wg._ACCEL_TIME)
                a = amplitude * k
                s, c = a * np.sin(omega * el), a * np.cos(omega * el)
                q = torso0.copy()
                q[0] += c; q[1] += s; q[2] += s; q[3] += s; q[4] += c
                stream.send_command(rby.RobotCommandBuilder().set_command(
                    rby.ComponentBasedCommandBuilder().set_body_command(
                        rby.BodyComponentBasedCommandBuilder()
                        .set_torso_command(imp(q.tolist(), wg._TORSO_STIFFNESS, wg._TORSO_DAMPING, wg._TORSO_TORQUE_LIM))
                        .set_right_arm_command(imp(right0, wg._ARM_STIFFNESS, wg._ARM_DAMPING, wg._ARM_TORQUE_LIM))
                        .set_left_arm_command(imp(left0, wg._ARM_STIFFNESS, wg._ARM_DAMPING, wg._ARM_TORQUE_LIM)))))
                if t_stop is not None and now - t_stop >= wg._DECEL_TIME:
                    break
                time.sleep(wg._DT)
        finally:
            stream.cancel()
            self.log("   SDK: stream.cancel() — 위글 종료")
            # 취소는 비동기 → 끝나기 전에 다음 명령을 보내면 그 명령까지 Canceled 되므로 완료 대기
            t_end = time.monotonic() + 3.0
            while not stream.is_done() and time.monotonic() < t_end:
                time.sleep(0.05)
            time.sleep(0.5)
            if not self.stop_event.is_set():
                self._settle_after_stream()

    def _settle_after_stream(self):
        """스트림 종료 직후 컨트롤 매니저를 다시 활성화해 다음 명령을 받을 준비."""
        try:
            self.reset_fault()
            self._call("enable_control_manager()", self.robot.enable_control_manager)
        except Exception as e:
            self.log(f"   컨트롤 매니저 재활성화 실패: {e}")

    def spin_in_place(self, deg_per_s=30.0, turns=1.0):
        """제자리 회전 (모바일 베이스). 데모 멈춤/STOP 으로 중단."""
        if not self.idx.get("mobility"):
            raise RuntimeError("이 모델은 모바일 베이스가 없습니다")
        target = 360.0 * turns

        def yaw():
            o = np.asarray(self.snapshot()[0].odometry)
            return np.rad2deg(np.arctan2(o[1, 0], o[0, 0]))

        # 가속 구간 때문에 시간으로는 덜 돌기 때문에 오도메트리 각도를 누적해 목표까지 회전
        self.log(f"   제자리 회전: 목표 {target:.0f}°, {deg_per_s:.0f} deg/s (오도메트리 기준)")
        prev, turned = yaw(), 0.0
        t_end = time.monotonic() + 3.0 * target / deg_per_s + 5.0
        try:
            while turned < target - 2.0:
                if self.should_stop():
                    self.log("   회전 중단")
                    break
                if time.monotonic() > t_end:
                    self.log("   회전 시간 초과 — 정지")
                    break
                remain = target - turned
                speed = deg_per_s if remain > 30 else max(8.0, deg_per_s * remain / 30)  # 끝에서 감속
                self.drive(0.0, 0.0, np.deg2rad(speed))
                time.sleep(0.05)
                cur = yaw()
                turned += (cur - prev + 180.0) % 360.0 - 180.0
                prev = cur
        finally:
            self.drive_stop()
            self.log(f"   회전한 각도: {turned:.1f}°")

    # ── 비상 정지 ──────────────────────────────────────────
    def emergency_stop(self):
        self.stop_event.set()
        self.drive_stop()
        if self.robot is not None:
            self.log("■ 비상 정지 — 모든 동작 취소")
            try:
                self.robot.send_command(rby.RobotCommandBuilder().set_command(
                    rby.WholeBodyCommandBuilder().set_command(rby.StopCommandBuilder())), 100)
                self.log("   SDK: send_command(WholeBody StopCommand, priority=100)")
            except Exception:
                pass
            ok = self.robot.cancel_control()
            self.log(f"   SDK: cancel_control() → {ok}")


# ════════════════════════════════════════════════════════════════════
#  GUI
# ════════════════════════════════════════════════════════════════════
class App:
    def __init__(self, root):
        self.root = root
        root.title("RB-Y1 GUI 컨트롤러")
        # 창 크기: 메인:로그 = 50:50 이라 넓게 (화면이 작으면 화면에 맞춤)
        w = min(1910, root.winfo_screenwidth() - 20)
        h = min(1000, root.winfo_screenheight() - 80)
        root.geometry(f"{w}x{h}+5+5")
        root.minsize(1200, 700)
        self._dark_title_bar()

        self.log_q = queue.Queue()
        self.rc = RobotController(self.log)
        self.busy = threading.Lock()
        self.sliders = {}       # part -> [tk.Scale]
        self.cur_labels = {}    # part -> [ttk.Label]
        self.preview = None     # 관절 탭의 자세 미리보기 (RobotPreview)
        self.saved_poses = self._load_poses()
        self.drive_keys = set()

        self._build_style()
        # 좌: 연결/상태 + 탭,  우: 실행 명령 로그(전체 높이). 경계선은 마우스로 조절
        self.hpaned = ttk.PanedWindow(self.root, orient="horizontal")
        self.hpaned.pack(fill="both", expand=True, padx=6, pady=6)
        self.left = ttk.Frame(self.hpaned)
        self.hpaned.add(self.left, weight=1)   # 창 크기를 바꿔도 50:50 유지
        self._build_top()
        self._build_body()
        self._build_log()
        self._bind_keys()
        self._set_enabled(False)
        self.root.after(50, self._place_sash)
        self.root.after(100, self._tick)
        root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ── 공통 유틸 ──────────────────────────────────────────
    def log(self, msg):
        self.log_q.put(f"[{time.strftime('%H:%M:%S')}] {msg}")

    def run_task(self, name, fn, *args):
        """로봇 명령은 백그라운드 스레드에서 1개씩 실행 (GUI 멈춤 방지)."""
        if not self.rc.connected and name != "연결":
            self.log("먼저 로봇에 연결하세요")
            return
        if not self.busy.acquire(blocking=False):
            self.log(f"다른 동작 실행 중 — '{name}' 무시 (STOP 으로 중단 가능)")
            return

        def worker():
            self.rc.stop_event.clear()
            self.rc.soft_stop.clear()
            t0 = time.monotonic()
            try:
                self.log(f"▶ {name}")
                fn(*args)
                self.log(f"✔ {name} 완료 ({time.monotonic() - t0:.2f}s)")
            except Exception as e:
                self.log(f"✖ {name}: {e}")
            finally:
                self.rc.progress = None
                self.busy.release()
        threading.Thread(target=worker, daemon=True).start()

    MAIN_RATIO = 0.5  # 메인(왼쪽) : 로그(오른쪽) = 50 : 50

    def _place_sash(self):
        """좌:우 경계를 메인:로그 = 50:50 위치로 (경계선은 마우스로 계속 조절 가능)."""
        self.root.update_idletasks()
        total = self.hpaned.winfo_width()
        if total > 200:
            self.hpaned.sashpos(0, int(total * self.MAIN_RATIO))

    def _dark_title_bar(self):
        """Windows 10/11 제목 표시줄을 다크 모드로 (다른 OS 에선 무시)."""
        if sys.platform != "win32":
            return
        try:
            import ctypes
            self.root.update_idletasks()
            hwnd = ctypes.windll.user32.GetParent(self.root.winfo_id())
            val = ctypes.c_int(1)
            for attr in (20, 19):  # DWMWA_USE_IMMERSIVE_DARK_MODE (신/구 빌드)
                if ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(val), ctypes.sizeof(val)) == 0:
                    break
        except Exception:
            pass

    def _build_style(self):
        """테마 (ttk clam 기반 + 클래식 tk 위젯 기본값). 색은 팔레트 C 에서."""
        c = C
        self.root.configure(bg=c["bg"])
        st = ttk.Style()
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        font = (UI_FAMILY, UI_SIZE)
        # tk 기본 글꼴(Entry, Spinbox, Combobox, 대화상자 등)도 같은 크기로
        import tkinter.font as tkfont
        for name in ("TkDefaultFont", "TkTextFont", "TkHeadingFont", "TkMenuFont", "TkCaptionFont"):
            try:
                tkfont.nametofont(name).configure(family=UI_FAMILY, size=UI_SIZE)
            except tk.TclError:
                pass
        # 심플(플랫) 테마: 테두리 선을 없애고 면(색)으로만 구분.
        #   clam 은 bordercolor/lightcolor/darkcolor 로 테두리·입체감을 그리므로, 이 세 색을 위젯 자기 면 색과 같게 둠.
        def flat(face):
            return {"bordercolor": face, "lightcolor": face, "darkcolor": face}

        st.configure(".", background=c["bg"], foreground=c["fg"], fieldbackground=c["field"],
                     troughcolor=c["field"], focuscolor=c["bg"], selectbackground=c["sel"],
                     selectforeground=c["fg"], insertcolor=c["fg"], arrowcolor=c["muted"], font=font,
                     relief="flat", **flat(c["bg"]))
        st.map(".", foreground=[("disabled", c["muted"])], background=[("disabled", c["bg"])])
        st.configure("TFrame", background=c["bg"])
        st.configure("TLabel", background=c["bg"], foreground=c["fg"])
        # 묶음 상자: 옅은 선 하나 + 파란 제목 (버튼·입력칸은 테두리 없이 두고, 구역만 묶어 줌)
        st.configure("TLabelframe", background=c["bg"], borderwidth=1, relief="solid", **flat(c["line"]))
        st.configure("TLabelframe.Label", background=c["bg"], foreground=c["accent"], font=(UI_FAMILY, UI_SIZE, "bold"))
        # 버튼: 테두리 없는 납작한 면, 마우스 올리면 한 단계 밝게
        st.configure("TButton", background=c["panel"], foreground=c["fg"], padding=(10, 5), relief="flat",
                     borderwidth=0, focusthickness=0, **flat(c["panel"]))
        st.map("TButton", background=[("pressed", c["sel"]), ("active", c["hover"]), ("disabled", c["bg2"])],
               bordercolor=[("pressed", c["sel"]), ("active", c["hover"]), ("disabled", c["bg2"])],
               lightcolor=[("pressed", c["sel"]), ("active", c["hover"]), ("disabled", c["bg2"])],
               darkcolor=[("pressed", c["sel"]), ("active", c["hover"]), ("disabled", c["bg2"])],
               foreground=[("disabled", c["muted"])])
        # 입력칸: 어두운 면만, 포커스일 때만 파란 테두리
        for w in ("TEntry", "TSpinbox", "TCombobox"):
            st.configure(w, fieldbackground=c["field"], foreground=c["fg"], background=c["field"],
                         arrowsize=12, padding=(4, 2), **flat(c["field"]))
            st.map(w, fieldbackground=[("readonly", c["field"]), ("disabled", c["bg"])],
                   foreground=[("readonly", c["fg"])], selectbackground=[("readonly", c["field"])],
                   bordercolor=[("focus", c["accent"])], background=[("active", c["field"])])
        for w in ("TCheckbutton", "TRadiobutton"):
            st.configure(w, background=c["bg"], foreground=c["fg"], indicatorbackground=c["field"],
                         indicatorforeground=c["accent"], **flat(c["bg"]))
            st.map(w, background=[("active", c["bg"])], indicatorbackground=[("selected", c["field"])])
        # 탭 메뉴: 탭마다 옅은 테두리의 칸, 선택된 탭은 본문과 이어지는 색 + 위쪽 파란 선 + 파란 굵은 글자,
        #          본문 영역도 같은 옅은 선으로 둘러 '폴더 탭'처럼 보이게
        st.configure("TNotebook", background=c["bg"], tabmargins=(2, 6, 2, 0), borderwidth=1,
                     bordercolor=c["line"], lightcolor=c["bg"], darkcolor=c["bg"])
        st.configure("TNotebook.Tab", background=c["panel"], foreground=c["muted"], padding=(18, 7),
                     borderwidth=1, bordercolor=c["line"], lightcolor=c["panel"], darkcolor=c["panel"],
                     font=(UI_FAMILY, UI_SIZE))
        st.map("TNotebook.Tab",
               background=[("selected", c["bg"]), ("active", c["hover"])],
               foreground=[("selected", c["accent"]), ("active", c["fg"])],
               lightcolor=[("selected", c["accent"]), ("active", c["hover"])],    # 선택 탭 위쪽 파란 선
               darkcolor=[("selected", c["bg"]), ("active", c["hover"])],
               font=[("selected", (UI_FAMILY, UI_SIZE, "bold"))],
               expand=[("selected", (1, 3, 1, 0))])                               # 선택 탭을 살짝 높게
        st.configure("TPanedwindow", background=c["bg"])
        st.configure("Sash", sashthickness=6, gripcount=0, background=c["bg"], **flat(c["bg"]))
        # 표: 바깥 테두리·머리글 칸막이 없이
        st.configure("Treeview", background=c["field"], fieldbackground=c["field"], foreground=c["fg"],
                     rowheight=30, borderwidth=0, **flat(c["field"]))
        st.layout("Treeview", [("Treeview.treearea", {"sticky": "nswe"})])
        st.map("Treeview", background=[("selected", c["sel"])])
        st.configure("Treeview.Heading", background=c["field"], foreground=c["muted"], relief="flat",
                     borderwidth=0, padding=(4, 4), **flat(c["field"]))
        st.map("Treeview.Heading", background=[("active", c["field"])])
        # 스크롤바: 화살표 없이 가는 막대
        for orient in ("Vertical", "Horizontal"):
            st.configure(f"{orient}.TScrollbar", background=c["panel"], troughcolor=c["field"],
                         borderwidth=0, arrowsize=10, **flat(c["panel"]))
            st.map(f"{orient}.TScrollbar", background=[("active", c["hover"])])
        st.layout("Vertical.TScrollbar", [("Vertical.Scrollbar.trough", {"sticky": "ns", "children": [
            ("Vertical.Scrollbar.thumb", {"expand": "1", "sticky": "nswe"})]})])
        st.layout("Horizontal.TScrollbar", [("Horizontal.Scrollbar.trough", {"sticky": "we", "children": [
            ("Horizontal.Scrollbar.thumb", {"expand": "1", "sticky": "nswe"})]})])
        st.configure("TSeparator", background=c["border"])
        st.configure("Demo.Horizontal.TProgressbar", background=c["target"], troughcolor=c["field"],
                     thickness=10, bordercolor=c["field"], lightcolor=c["target"], darkcolor=c["target"])

        st.configure("Stop.TButton", font=(UI_FAMILY, 13, "bold"), foreground="white", background="#c62828", padding=(8, 4))
        st.map("Stop.TButton", background=[("pressed", "#8e0000"), ("active", "#e53935")])
        st.configure("Big.TButton", font=(UI_FAMILY, UI_SIZE, "bold"), padding=5)
        st.configure("Status.TLabel", font=(UI_FAMILY, UI_SIZE, "bold"), foreground=c["ok"])

        # 클래식 tk 위젯(Scale, Text, 콤보 드롭다운, 대화상자) 기본 색
        o = self.root.option_add
        o("*Scale.background", c["bg"])
        o("*Scale.troughColor", c["trough"])
        o("*Scale.foreground", c["fg"])
        o("*Scale.activeBackground", c["accent"])
        o("*Scale.highlightThickness", 0)
        o("*Scale.borderWidth", 0)
        o("*Scale.sliderRelief", "flat")
        o("*TCombobox*Listbox.background", c["field"])
        o("*TCombobox*Listbox.foreground", c["fg"])
        o("*TCombobox*Listbox.selectBackground", c["sel"])
        o("*Toplevel.background", c["bg"])
        o("*Label.background", c["bg"])
        o("*Label.foreground", c["fg"])
        o("*Entry.background", c["field"])
        o("*Entry.foreground", c["fg"])
        o("*Entry.insertBackground", c["fg"])
        o("*Button.background", c["panel"])
        o("*Button.foreground", c["fg"])
        o("*Frame.background", c["bg"])

    # ── 상단: 연결/상태/STOP ───────────────────────────────
    def _build_top(self):
        top = ttk.Frame(self.left, padding=(2, 0, 4, 6))
        top.pack(fill="x")

        # STOP 을 먼저 오른쪽에 배치 → 폭이 좁아져도 항상 보임
        RoundStopButton(top, command=self._stop).pack(side="right", padx=(6, 0))

        # 왼쪽: 1줄 = 연결 + 제어 버튼, 2줄 = 상태 (가로 한 줄)
        box = ttk.Frame(top)
        box.pack(side="left", fill="both", expand=True)

        conn = ttk.LabelFrame(box, text="연결 / 제어", padding=(6, 2, 6, 4))
        conn.pack(fill="x")
        self.addr_var = tk.StringVar(value=DEFAULT_ADDRESS)  # 로봇 주소 IP:포트
        ttk.Entry(conn, textvariable=self.addr_var, width=19).pack(side="left")
        self.model_var = tk.StringVar(value=DEFAULT_MODEL)
        ttk.Combobox(conn, textvariable=self.model_var, values=["a", "m", "ub"], width=3,
                     state="readonly").pack(side="left", padx=4)
        self.btn_conn = ttk.Button(conn, text="연결", command=self._toggle_connect, style="Big.TButton", width=8)
        self.btn_conn.pack(side="left", padx=(0, 8))
        self.ctrl_buttons = []
        for text, cmd in (("① 초기화", lambda: self.run_task("초기화", self.rc.initialize)),
                          ("폴트 리셋", lambda: self.run_task("폴트 리셋", self.rc.reset_fault)),
                          ("전원 OFF", self._power_off)):
            b = ttk.Button(conn, text=text, command=cmd)
            b.pack(side="left", padx=2)
            self.ctrl_buttons.append(b)

        stat = ttk.LabelFrame(box, text="상태", padding=(6, 2, 6, 4))
        stat.pack(fill="x", pady=(4, 0))
        self.status_vars = {k: tk.StringVar(value="-") for k in ("conn", "cm", "power", "battery", "busy")}
        for k, label in (("conn", "연결"), ("cm", "제어"), ("power", "전원/서보"), ("battery", "배터리"), ("busy", "동작")):
            ttk.Label(stat, text=label).pack(side="left", padx=(0, 3))
            ttk.Label(stat, textvariable=self.status_vars[k], style="Status.TLabel").pack(side="left", padx=(0, 12))

    # ── 본문 탭 ────────────────────────────────────────────
    def _build_body(self):
        # 본문(탭)과 로그 사이 경계를 마우스로 끌어 높이 조절 가능
        self.nb = ttk.Notebook(self.left)
        self.nb.pack(fill="both", expand=True, padx=(2, 4))
        self.tab_joint = ttk.Frame(self.nb, padding=6)
        self.tab_pose = ttk.Frame(self.nb, padding=6)
        self.tab_cart = ttk.Frame(self.nb, padding=6)
        self.tab_drive = ttk.Frame(self.nb, padding=6)
        self.nb.add(self.tab_joint, text="  관절 제어  ")
        self.nb.add(self.tab_pose, text="  포즈 & 자동 시퀀스  ")
        self.nb.add(self.tab_cart, text="  카테시안 조그  ")
        self.nb.add(self.tab_drive, text="  주행 (모바일)  ")
        self._build_pose_tab()
        self._build_cart_tab()
        self._build_drive_tab()
        # 관절 탭은 연결 후 모델 DOF 에 맞춰 생성
        ttk.Label(self.tab_joint, text="로봇에 연결하면 관절 슬라이더가 표시됩니다.").pack(pady=40)

    def _build_joint_tab(self):
        for w in self.tab_joint.winfo_children():
            w.destroy()
        self.sliders.clear()
        self.cur_labels.clear()
        self.preview = None

        bar = ttk.Frame(self.tab_joint)
        bar.pack(fill="x", pady=(0, 2))
        ttk.Button(bar, text="현재 자세 → 슬라이더", command=self._sliders_from_robot).pack(side="left", padx=2)
        ttk.Label(bar, text="  이동 시간(s)").pack(side="left")
        self.joint_time = tk.DoubleVar(value=2.0)
        ttk.Spinbox(bar, from_=0.5, to=10, increment=0.5, textvariable=self.joint_time, width=5).pack(side="left", padx=4)
        ttk.Button(bar, text="▶ 전체 이동", style="Big.TButton", command=lambda: self._apply_joints(PARTS)).pack(side="left", padx=6)
        self.live_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="슬라이더 놓으면 자동 이동", variable=self.live_var).pack(side="left", padx=10)

        grid = ttk.Frame(self.tab_joint)
        grid.pack(side="left", fill="both", expand=True, anchor="n")
        layout = {"torso": (0, 0), "head": (1, 0), "right_arm": (0, 1), "left_arm": (1, 1)}
        names = list(self.rc.model.robot_joint_names)
        for part in PARTS:
            idx = self.rc.idx[part]
            if not idx:
                continue
            r, c = layout[part]
            lf = ttk.LabelFrame(grid, text=PART_LABEL[part], padding=(4, 0, 4, 2))
            lf.grid(row=r, column=c, sticky="nsew", padx=4, pady=1)
            lo, hi = self.rc.limits[part]
            self.sliders[part], self.cur_labels[part] = [], []
            ttk.Label(lf, text="목표", foreground=C["target"]).grid(row=0, column=2)
            ttk.Label(lf, text="현재", foreground=C["accent"]).grid(row=0, column=3)
            for j, ji in enumerate(idx, start=1):
                k = j - 1
                ttk.Label(lf, text=names[ji], width=10).grid(row=j, column=0, sticky="w")
                tgt = ttk.Label(lf, text="-", width=6, anchor="e", foreground=C["target"])
                # 값 표시는 별도 라벨로 (showvalue=False → 줄 높이 절반)
                # 레버(손잡이) = 파란색, 홈 = 옅은 회색 → 어두운 배경에서도 잘 보이게
                # 슬라이더를 움직이면 목표값 라벨 + 오른쪽 로봇 그림이 함께 바뀜
                s = tk.Scale(lf, from_=float(lo[k]), to=float(hi[k]), orient="horizontal", resolution=0.5,
                             length=130, showvalue=False, width=12, sliderlength=18,
                             bg=C["accent"], activebackground="#90caf9", troughcolor=C["trough"],
                             bd=0, sliderrelief="flat", highlightthickness=0, cursor="hand2",
                             command=lambda v, t=tgt: (t.configure(text=f"{float(v):.1f}"), self._preview_target()))
                s.grid(row=j, column=1, pady=0)
                s.bind("<ButtonRelease-1>", lambda e, p=part: self.live_var.get() and self._apply_joints([p]))
                tgt.configure(text=f"{s.get():.1f}")  # 같은 값으로 set 하면 command 가 안 불리므로 초기값 직접 표시
                tgt.grid(row=j, column=2, padx=2)
                cur = ttk.Label(lf, text="-", width=6, anchor="e", foreground=C["accent"])
                cur.grid(row=j, column=3, padx=2)
                self.sliders[part].append(s)
                self.cur_labels[part].append(cur)
            ttk.Button(lf, text=f"▶ {PART_LABEL[part]} 이동",
                       command=lambda p=part: self._apply_joints([p])).grid(row=len(idx) + 1, column=0, columnspan=4, pady=(2, 0))
        for c in range(2):
            grid.columnconfigure(c, weight=1)
        # 자세 미리보기: 슬라이더 목표값(회색 몸체) + 로봇 현재값(파란 윤곽)
        #   탭 오른쪽에 세로로 길게 (탭 높이 전체를 써서 그림을 크게)
        pv = ttk.LabelFrame(self.tab_joint, text="자세 미리보기", padding=(4, 0, 4, 4))
        pv.pack(side="right", fill="y", padx=(4, 0), pady=1, before=grid)
        self.preview = RobotPreview(pv, width=240, height=500)
        self.preview.pack(fill="both", expand=True)
        self._preview_pending = False
        self._preview_target()
        self._sync_sliders_when_ready()

    def _preview_target(self):
        """슬라이더 값 → 미리보기 (드래그 중 과도한 다시 그리기를 막기 위해 한 번에 모아서)."""
        if getattr(self, "preview", None) is None or self._preview_pending:
            return
        self._preview_pending = True

        def run():
            self._preview_pending = False
            if self.preview is not None and self.preview.winfo_exists():
                self.preview.set_target(self._slider_pose(PARTS))
        self.root.after_idle(run)

    def _sync_sliders_when_ready(self, tries=50):
        """상태 수신 전에는 슬라이더가 0 이라 그대로 이동하면 위험 → 상태가 올 때까지 기다렸다 맞춤."""
        if self.rc.snapshot()[0] is not None:
            self._sliders_from_robot()
            self.log("관절 슬라이더를 현재 자세로 맞췄습니다")
        elif tries > 0:
            self.root.after(100, self._sync_sliders_when_ready, tries - 1)
        else:
            self.log("✖ 로봇 상태를 받지 못해 슬라이더를 맞추지 못했습니다 — '현재 자세 → 슬라이더'를 누르세요")

    def _build_pose_tab(self):
        left = ttk.LabelFrame(self.tab_pose, text="프리셋 포즈 (클릭하면 이동)", padding=(6, 2, 6, 6))
        left.pack(side="left", fill="y")
        self.pose_time = tk.DoubleVar(value=3.0)
        row = ttk.Frame(left)
        row.pack(fill="x", pady=(0, 4))
        ttk.Label(row, text="이동 시간(s)").pack(side="left")
        ttk.Spinbox(row, from_=0.5, to=10, increment=0.5, textvariable=self.pose_time, width=5).pack(side="left", padx=4)
        pg = ttk.Frame(left)  # 프리셋 버튼 2열
        pg.pack(fill="x")
        for i, (name, pose) in enumerate(PRESETS.items()):
            ttk.Button(pg, text=name, width=11, command=lambda n=name, p=pose: self.run_task(
                n, self.rc.move_joints, p, self.pose_time.get())).grid(row=i // 2, column=i % 2, padx=1, pady=1, sticky="ew")
        # 손 흔들기 데모: 프리셋 버튼 바로 다음 칸 (프리셋 5개면 '양팔 앞으로' 오른쪽)
        i = len(PRESETS)
        ttk.Button(pg, text="손 흔들기", width=11,
                   command=lambda: self._play_sequence(DEMO_SEQUENCE, 1, "손 흔들기 데모")).grid(
            row=i // 2, column=i % 2, padx=1, pady=1, sticky="ew")

        # ── 데모 메뉴 (rby1_demomotion / rby1_wingle / 추가 데모) ──
        demo = ttk.LabelFrame(left, text="데모 실행 (더블클릭)", padding=(4, 2, 4, 4))
        demo.pack(fill="both", expand=True, pady=(6, 0))
        lb_frame = ttk.Frame(demo)
        lb_frame.pack(fill="both", expand=True)
        self.demo_list = tk.Listbox(lb_frame, height=6, width=24, activestyle="none", exportselection=False,
                                    bg=C["field"], fg=C["fg"], selectbackground=C["sel"], selectforeground=C["fg"],
                                    highlightthickness=0,
                                    relief="flat", font=(UI_FAMILY, UI_SIZE - 1))
        sb = ttk.Scrollbar(lb_frame, orient="vertical", command=self.demo_list.yview)
        self.demo_list.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.demo_list.pack(side="left", fill="both", expand=True)
        for i, (label, kind, _) in enumerate(DEMO_MENU):
            self.demo_list.insert("end", label if kind is None else "  " + label)
            if kind is None:
                self.demo_list.itemconfigure(i, fg=C["accent"], selectbackground=C["field"], selectforeground=C["accent"])
        self.demo_list.bind("<Double-1>", lambda e: self._run_selected_demo())
        self.demo_list.bind("<Return>", lambda e: self._run_selected_demo())

        wrow = ttk.Frame(demo)  # 위글 설정
        wrow.pack(fill="x", pady=(3, 0))
        ttk.Label(wrow, text="위글 진폭").pack(side="left")
        self.wig_amp = tk.DoubleVar(value=0.13)
        ttk.Spinbox(wrow, from_=0.02, to=0.15, increment=0.01, textvariable=self.wig_amp, width=4).pack(side="left", padx=2)
        ttk.Label(wrow, text="주기").pack(side="left")
        self.wig_period = tk.DoubleVar(value=2.0)
        ttk.Spinbox(wrow, from_=1.5, to=6, increment=0.5, textvariable=self.wig_period, width=3).pack(side="left", padx=2)
        wrow2 = ttk.Frame(demo)
        wrow2.pack(fill="x")
        ttk.Label(wrow2, text="위글 시간(s, 0=계속)").pack(side="left")
        self.wig_dur = tk.DoubleVar(value=10)
        ttk.Spinbox(wrow2, from_=0, to=600, increment=5, textvariable=self.wig_dur, width=4).pack(side="left", padx=2)

        brow = ttk.Frame(demo)
        brow.pack(fill="x", pady=(3, 0))
        ttk.Button(brow, text="▶ 실행", style="Big.TButton", command=self._run_selected_demo).pack(side="left", fill="x", expand=True, padx=(0, 2))
        ttk.Button(brow, text="⏸ 데모 멈춤", command=self._soft_stop).pack(side="left", fill="x", expand=True)

        right = ttk.LabelFrame(self.tab_pose, text="내 포즈 / 자동 시퀀스 (위에서부터 순서대로 실행)", padding=6)
        right.pack(side="left", fill="both", expand=True, padx=8)
        cols = ("name", "time", "wait")
        self.seq_tree = ttk.Treeview(right, columns=cols, show="headings", height=8)
        for c, t, w in zip(cols, ("포즈 이름", "이동 시간(s)", "대기(s)"), (240, 100, 80)):
            self.seq_tree.heading(c, text=t)
            self.seq_tree.column(c, width=w, anchor="center")
        self.seq_tree.pack(fill="both", expand=True)
        self.seq_tree.tag_configure("running", background="#4e3a12", foreground=C["target"])
        self.seq_tree.bind("<Double-1>", lambda e: self._goto_selected_pose())

        btns = ttk.Frame(right)
        btns.pack(fill="x", pady=6)
        for text, cmd, w in (("+ 현재 자세 저장", self._save_current_pose, 0), ("이동", self._goto_selected_pose, 6),
                             ("수정", self._edit_selected_pose, 6), ("▲", lambda: self._move_selected(-1), 3),
                             ("▼", lambda: self._move_selected(1), 3), ("삭제", self._delete_selected_pose, 6)):
            ttk.Button(btns, text=text, command=cmd, **({"width": w} if w else {})).pack(side="left", padx=2)

        run = ttk.Frame(right)
        run.pack(fill="x")
        ttk.Label(run, text="반복 횟수").pack(side="left")
        self.repeat_var = tk.IntVar(value=1)
        ttk.Spinbox(run, from_=1, to=999, textvariable=self.repeat_var, width=5).pack(side="left", padx=4)
        ttk.Button(run, text="▶ 시퀀스 자동 실행", style="Big.TButton",
                   command=lambda: self._play_sequence(self.saved_poses, self.repeat_var.get(), "내 시퀀스",
                                                       rows=True)).pack(side="left", padx=6)
        ttk.Label(run, text=os.path.basename(POSE_FILE), foreground=C["muted"]).pack(side="right")
        self._refresh_seq_tree()

    def _build_cart_tab(self):
        f = ttk.Frame(self.tab_cart)
        f.pack(anchor="n", pady=10)
        opt = ttk.Frame(f)
        opt.pack(pady=6)
        self.cart_arm = tk.StringVar(value="right_arm")
        ttk.Radiobutton(opt, text="오른손", value="right_arm", variable=self.cart_arm).pack(side="left", padx=6)
        ttk.Radiobutton(opt, text="왼손", value="left_arm", variable=self.cart_arm).pack(side="left", padx=6)
        ttk.Label(opt, text="   이동량(mm)").pack(side="left")
        self.cart_step = tk.DoubleVar(value=30)
        ttk.Combobox(opt, textvariable=self.cart_step, values=[5, 10, 30, 50, 100], width=5).pack(side="left", padx=4)
        ttk.Label(opt, text="   이동 시간(s)").pack(side="left")
        self.cart_time = tk.DoubleVar(value=1.0)
        ttk.Spinbox(opt, from_=0.3, to=5, increment=0.1, textvariable=self.cart_time, width=5).pack(side="left", padx=4)

        pad = ttk.Frame(f)
        pad.pack(pady=10)
        jog = {  # (row, col, label, axis, sign)
            "X+": (0, 1, "▲ X+ (앞)", 0, 1), "X-": (2, 1, "▼ X- (뒤)", 0, -1),
            "Y+": (1, 0, "◀ Y+ (왼쪽)", 1, 1), "Y-": (1, 2, "Y- (오른쪽) ▶", 1, -1),
            "Z+": (0, 4, "⤒ Z+ (위)", 2, 1), "Z-": (2, 4, "⤓ Z- (아래)", 2, -1),
        }
        for r, c, label, axis, sign in jog.values():
            ttk.Button(pad, text=label, width=14, style="Big.TButton",
                       command=lambda a=axis, s=sign: self._jog(a, s)).grid(row=r, column=c, padx=4, pady=4, ipady=8)
        ttk.Label(pad, text="").grid(row=1, column=3, padx=20)
        self.ee_var = tk.StringVar(value="손끝 위치: -")
        ttk.Label(f, textvariable=self.ee_var, font=("Consolas", 13)).pack(pady=8)
        ttk.Label(f, text="좌표계: 로봇 base 기준 (X 앞, Y 왼쪽, Z 위). 작업영역 밖이면 이동이 실패합니다.",
                  foreground=C["muted"]).pack()

    def _build_drive_tab(self):
        f = ttk.Frame(self.tab_drive)
        f.pack(anchor="n", pady=10)
        sp = ttk.Frame(f)
        sp.pack(pady=6)
        self.lin_speed = tk.DoubleVar(value=0.3)
        self.ang_speed = tk.DoubleVar(value=30)
        for r, (label, var, lo, hi, step, fmt) in enumerate((
                ("직진 속도(m/s)", self.lin_speed, 0.05, 1.0, 0.05, "{:.2f}"),
                ("회전 속도(deg/s)", self.ang_speed, 5, 90, 5, "{:.0f}"))):
            ttk.Label(sp, text=label).grid(row=r, column=0, sticky="w", padx=(0, 8))
            val = ttk.Label(sp, text=fmt.format(var.get()), width=5, anchor="e", foreground=C["target"])
            # 값은 오른쪽 라벨로 표시 (showvalue 를 쓰면 값 영역이 레버 색으로 칠해짐)
            tk.Scale(sp, from_=lo, to=hi, resolution=step, orient="horizontal", variable=var, length=220,
                     showvalue=False, width=12, sliderlength=18, bg=C["accent"], activebackground="#90caf9",
                     troughcolor=C["trough"], bd=0, sliderrelief="flat", highlightthickness=0, cursor="hand2",
                     command=lambda v, l=val, f=fmt: l.configure(text=f.format(float(v)))).grid(row=r, column=1, pady=6)
            val.grid(row=r, column=2, padx=(8, 0))

        pad = ttk.Frame(f)
        pad.pack(pady=10)
        moves = {  # (row, col, label, vx, vy, wz)
            "q": (0, 0, "↺ 좌회전 (Q)", 0, 0, 1), "w": (0, 1, "▲ 전진 (W)", 1, 0, 0), "e": (0, 2, "↻ 우회전 (E)", 0, 0, -1),
            "a": (1, 0, "◀ 왼쪽 (A)", 0, 1, 0), "s": (1, 1, "▼ 후진 (S)", -1, 0, 0), "d": (1, 2, "오른쪽 ▶ (D)", 0, -1, 0),
        }
        self.drive_dirs = {}
        for key, (r, c, label, vx, vy, wz) in moves.items():
            self.drive_dirs[key] = (vx, vy, wz)
            b = ttk.Button(pad, text=label, width=14, style="Big.TButton")
            b.grid(row=r, column=c, padx=4, pady=4, ipady=10)
            b.bind("<ButtonPress-1>", lambda e, k=key: self._drive_press(k))
            b.bind("<ButtonRelease-1>", lambda e, k=key: self._drive_release(k))
        ttk.Label(f, text="버튼(또는 키보드)을 누르고 있는 동안만 움직입니다. 이 탭이 선택돼 있을 때 W/A/S/D/Q/E 사용.",
                  foreground=C["muted"]).pack(pady=6)
        self.odom_var = tk.StringVar(value="오도메트리: -")
        ttk.Label(f, textvariable=self.odom_var, font=("Consolas", 13)).pack()
        ttk.Button(f, text="오도메트리 초기화", command=lambda: self.run_task("오도메트리 초기화", self.rc.robot.reset_odometry,
                                                                     0.0, np.zeros(2))).pack(pady=4)
        self._drive_loop_running = False

    def _build_log(self):
        right = ttk.Frame(self.hpaned)
        self.hpaned.add(right, weight=1)

        # ── 현재 동작 패널 (어느 탭에서든 보임) ──
        pf = ttk.LabelFrame(right, text="현재 동작", padding=(8, 2, 8, 6))
        pf.pack(fill="x", pady=(0, 6))
        self.prog_title = tk.StringVar(value="대기 중")
        self.prog_step = tk.StringVar(value="")
        self.prog_desc = tk.StringVar(value="")
        head = ttk.Frame(pf)
        head.pack(fill="x")
        ttk.Label(head, textvariable=self.prog_title, foreground=C["target"],
                  font=(UI_FAMILY, UI_SIZE, "bold")).pack(side="left")
        self.prog_time = tk.StringVar(value="")
        ttk.Label(head, textvariable=self.prog_time, foreground=C["muted"]).pack(side="right")
        ttk.Label(pf, textvariable=self.prog_step, font=(UI_FAMILY, UI_SIZE + 3, "bold"),
                  foreground=C["fg"]).pack(anchor="w")
        self.prog_desc_lbl = ttk.Label(pf, textvariable=self.prog_desc, foreground=C["muted"], wraplength=360,
                                       justify="left")
        self.prog_desc_lbl.pack(anchor="w", fill="x")
        pf.bind("<Configure>", lambda e: self.prog_desc_lbl.configure(wraplength=max(200, e.width - 20)))
        self.prog_bar = ttk.Progressbar(pf, orient="horizontal", mode="determinate", maximum=100,
                                        style="Demo.Horizontal.TProgressbar")
        self.prog_bar.pack(fill="x", pady=(4, 0))
        self._hl_item = None

        lf = ttk.LabelFrame(right, text="실행 명령 로그  (왼쪽 경계선을 끌어 폭 조절)", padding=4)
        lf.pack(fill="both", expand=True)
        bar = ttk.Frame(lf)
        bar.pack(fill="x")
        self.log_sdk = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="SDK·목표값 상세", variable=self.log_sdk).pack(side="left")
        ttk.Button(bar, text="로그 저장", command=self._save_log).pack(side="right", padx=2)
        ttk.Button(bar, text="지우기", command=lambda: (self.log_text.configure(state="normal"),
                                                     self.log_text.delete("1.0", "end"),
                                                     self.log_text.configure(state="disabled"))).pack(side="right", padx=2)
        body = ttk.Frame(lf)
        body.pack(fill="both", expand=True, pady=(4, 0))
        self.log_text = tk.Text(body, height=8, font=LOG_FONT, state="disabled", wrap="word", spacing1=1, spacing3=1,
                                bg=C["field"], fg=C["fg"], insertbackground=C["fg"], selectbackground=C["sel"],
                                relief="flat", highlightthickness=0)
        ys = ttk.Scrollbar(body, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=ys.set)
        ys.pack(side="right", fill="y")
        self.log_text.pack(fill="both", expand=True)
        # 줄 종류별 색상
        self.log_text.tag_configure("cmd", foreground=C["accent"], font=LOG_FONT + ("bold",))
        self.log_text.tag_configure("ok", foreground=C["ok"], font=LOG_FONT + ("bold",))
        self.log_text.tag_configure("err", foreground=C["err"], font=LOG_FONT + ("bold",))
        self.log_text.tag_configure("sdk", foreground=C["sdk"])
        self.log_text.tag_configure("detail", foreground=C["muted"])

    def _save_log(self):
        path = os.path.join(HERE, time.strftime("rby1_gui_log_%Y%m%d_%H%M%S.txt"))
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.log_text.get("1.0", "end"))
        self.log(f"로그 저장: {path}")

    def _bind_keys(self):
        self.root.bind("<space>", lambda e: self._stop())
        for k in "qweasd":
            self.root.bind(f"<KeyPress-{k}>", lambda e, k=k: self._key_drive(k, True))
            self.root.bind(f"<KeyRelease-{k}>", lambda e, k=k: self._key_drive(k, False))

    # ── 동작 핸들러 ────────────────────────────────────────
    def _toggle_connect(self):
        if self.rc.connected:
            self.rc.disconnect()
            self._set_enabled(False)
            return
        addr, model = self.addr_var.get().strip(), self.model_var.get()

        def do():
            self.rc.connect(addr, model)
            self.root.after(0, lambda: (self._build_joint_tab(), self._set_enabled(True)))
        self.run_task("연결", do)

    def _power_off(self):
        if messagebox.askyesno("전원 OFF", "서보와 전원을 끕니다. 실제 로봇은 팔이 처질 수 있습니다. 계속할까요?"):
            self.run_task("전원 OFF", self.rc.power_off)

    def _stop(self):
        self.drive_keys.clear()
        threading.Thread(target=self.rc.emergency_stop, daemon=True).start()

    def _slider_pose(self, parts):
        return {p: [s.get() for s in self.sliders[p]] for p in parts if p in self.sliders}

    def _apply_joints(self, parts):
        pose = self._slider_pose(parts)
        self.run_task(" + ".join(PART_LABEL[p] for p in pose) + " 이동", self.rc.move_joints, pose, self.joint_time.get())

    def _sliders_from_robot(self):
        for part, sl in self.sliders.items():
            cur = self.rc.current_deg(part)
            if cur is not None:
                for s, v in zip(sl, cur):
                    s.set(round(float(v) * 2) / 2)

    def _jog(self, axis, sign):
        d = np.zeros(3)
        d[axis] = sign * float(self.cart_step.get()) / 1000.0
        arm = self.cart_arm.get()
        self.run_task(f"{'오른손' if arm == 'right_arm' else '왼손'} {'XYZ'[axis]}{'+' if sign > 0 else '-'}",
                      self.rc.move_ee_relative, arm, d, float(self.cart_time.get()))

    # 주행: 누르고 있는 동안 10Hz 로 속도 명령 전송
    def _drive_press(self, k):
        if not self.rc.connected:
            return
        self.drive_keys.add(k)
        if not self._drive_loop_running:
            self._drive_loop_running = True
            threading.Thread(target=self._drive_loop, daemon=True).start()

    def _drive_release(self, k):
        self.drive_keys.discard(k)

    def _key_drive(self, k, pressed):
        if self.nb.index(self.nb.select()) != 3 or isinstance(self.root.focus_get(), (tk.Entry, ttk.Entry, ttk.Spinbox, ttk.Combobox)):
            return
        (self._drive_press if pressed else self._drive_release)(k)

    def _drive_loop(self):
        self.log("▶ 주행 (버튼/키를 누르고 있는 동안)")
        t0 = time.monotonic()
        try:
            while self.drive_keys and self.rc.connected:
                vx = vy = wz = 0.0
                for k in list(self.drive_keys):
                    dx, dy, dw = self.drive_dirs[k]
                    vx += dx; vy += dy; wz += dw
                lin, ang = self.lin_speed.get(), np.deg2rad(self.ang_speed.get())
                self.rc.drive(vx * lin, vy * lin, wz * ang)
                time.sleep(0.1)
        except Exception as e:
            self.log(f"✖ 주행: {e}")
        finally:
            self.rc.drive_stop()
            self._drive_loop_running = False
            self.log(f"✔ 주행 종료 ({time.monotonic() - t0:.2f}s)")

    # ── 포즈 저장 / 시퀀스 ─────────────────────────────────
    def _load_poses(self):
        try:
            with open(POSE_FILE, encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return []

    def _save_poses(self):
        with open(POSE_FILE, "w", encoding="utf-8") as f:
            json.dump(self.saved_poses, f, ensure_ascii=False, indent=2)

    def _seq_values(self, i, running=False):
        p = self.saved_poses[i]
        return (("▶  " if running else "") + p["name"], p["time"], p["wait"])

    def _refresh_seq_tree(self):
        self.seq_tree.delete(*self.seq_tree.get_children())
        self._hl_row = None
        for i in range(len(self.saved_poses)):
            self.seq_tree.insert("", "end", iid=str(i), values=self._seq_values(i))

    def _selected_index(self):
        sel = self.seq_tree.selection()
        return int(sel[0]) if sel else None

    def _save_current_pose(self):
        if not self.rc.connected:
            self.log("먼저 로봇에 연결하세요")
            return
        # 스냅샷(상태 스트림)이 끊겨 있을 수 있으므로 로봇에게 직접 현재 상태를 받아 저장
        try:
            st = self.rc.fresh_state()
        except Exception as e:
            self.log(f"✖ 현재 상태를 읽지 못해 저장하지 않았습니다: {e}")
            return
        pose = {p: np.round(np.rad2deg([st.position[i] for i in self.rc.idx[p]]), 2).tolist()
                for p in PARTS if self.rc.idx[p]}
        name = simpledialog.askstring("포즈 저장", "포즈 이름:", initialvalue=f"포즈 {len(self.saved_poses) + 1}", parent=self.root)
        if not name:
            return
        if self.saved_poses and all(np.allclose(self.saved_poses[-1]["pose"].get(p, []), v, atol=0.5)
                                    for p, v in pose.items()):
            self.log("⚠ 직전 포즈와 관절값이 같습니다 — 로봇이 실제로 움직였는지 확인하세요")
        self.saved_poses.append({"name": name, "pose": pose, "time": 2.0, "wait": 0.5})
        self._save_poses()
        self._refresh_seq_tree()
        self.log(f"포즈 저장: {name}")
        for p, v in pose.items():
            self.log(f"   · {PART_LABEL[p]:<4} [deg] = {fmt_deg(v)}")

    def _goto_selected_pose(self):
        i = self._selected_index()
        if i is not None:
            p = self.saved_poses[i]
            def go():
                self.rc.set_progress("내 포즈", p["name"], desc=f"{p['time']:.1f}초 동안 이동")
                self.rc.progress["row"] = i  # 표에서 이 줄 강조
                self.rc.move_joints(p["pose"], p["time"])
            self.run_task(p["name"], go)

    def _edit_selected_pose(self):
        i = self._selected_index()
        if i is None:
            return
        p = self.saved_poses[i]
        t = simpledialog.askfloat("이동 시간", "이동 시간(s):", initialvalue=p["time"], minvalue=0.3, maxvalue=30, parent=self.root)
        if t is None:
            return
        w = simpledialog.askfloat("대기 시간", "도착 후 대기(s):", initialvalue=p["wait"], minvalue=0, maxvalue=60, parent=self.root)
        if w is None:
            return
        p["time"], p["wait"] = t, w
        self._save_poses()
        self._refresh_seq_tree()

    def _move_selected(self, d):
        i = self._selected_index()
        if i is None or not 0 <= i + d < len(self.saved_poses):
            return
        self.saved_poses[i], self.saved_poses[i + d] = self.saved_poses[i + d], self.saved_poses[i]
        self._save_poses()
        self._refresh_seq_tree()
        self.seq_tree.selection_set(str(i + d))

    def _delete_selected_pose(self):
        i = self._selected_index()
        if i is not None and messagebox.askyesno("삭제", f"'{self.saved_poses[i]['name']}' 포즈를 삭제할까요?"):
            del self.saved_poses[i]
            self._save_poses()
            self._refresh_seq_tree()

    # ── 데모 메뉴 ──────────────────────────────────────────
    def _run_selected_demo(self):
        sel = self.demo_list.curselection()
        if not sel:
            self.log("데모 목록에서 실행할 항목을 선택하세요")
            return
        label, kind, arg = DEMO_MENU[sel[0]]
        if kind is None:
            return
        idx = sel[0]
        if kind == "dm":
            def one():
                self.rc.set_progress("모션 데모", label, desc=DM_DESC.get(arg, ""), item=idx)
                self.rc.run_demo_func(arg)
            self.run_task(f"데모: {label}", one)
        elif kind == "dm_all":
            self.run_task("데모: 모션 데모 전체 (rby1_demomotion)", self.rc.run_demo_all)
        elif kind == "wiggle":
            amp, per, dur = float(self.wig_amp.get()), float(self.wig_period.get()), float(self.wig_dur.get())

            def wig():
                self.rc.set_progress("위글", label, desc=f"몸통을 원을 그리며 흔듦 (진폭 {amp:.2f} rad, 주기 {per:.1f} s)",
                                     item=idx)
                self.rc.wiggle(amp, per, dur)
            self.run_task("데모: 몸통 원형 위글 (rby1_wingle)", wig)
        elif kind == "seq":
            self._play_sequence(EXTRA_SEQUENCES[arg], 1, f"데모: {label}", item=idx)
        elif kind == "spin":
            def spin():
                self.rc.set_progress("주행 데모", label, desc="모바일 베이스로 제자리에서 360° 회전", item=idx)
                self.rc.spin_in_place(30.0, 1.0)
            self.run_task(f"데모: {label}", spin)

    def _soft_stop(self):
        """현재 동작은 마무리하고 데모를 멈춤 (위글은 감속 후 정지). 즉시 정지는 STOP."""
        if self.busy.locked():
            self.rc.soft_stop.set()
            self.log("⏸ 데모 멈춤 요청 — 현재 동작을 마치고 멈춥니다 (즉시 정지는 STOP)")

    def _play_sequence(self, seq, repeat, title, item=None, rows=False):
        """rows=True: '내 포즈' 표의 i 번째 줄이 seq[i] → 실행 중인 줄을 표에서 강조."""
        if not seq:
            self.log("시퀀스가 비어 있습니다 — '현재 자세 저장'으로 포즈를 추가하세요")
            return
        seq = [dict(s) for s in seq]
        total = len(seq) * max(1, int(repeat))

        def run():
            for n in range(max(1, int(repeat))):
                for i, step in enumerate(seq):
                    if self.rc.should_stop():
                        self.log("시퀀스 중단됨")
                        return
                    rep = f" (반복 {n + 1}/{repeat})" if int(repeat) > 1 else ""
                    self.rc.set_progress(title.replace("데모: ", ""), step["name"], n * len(seq) + i + 1, total,
                                         desc=f"{step['time']:.1f}초 동안 이동{rep}", item=item)
                    if rows:
                        self.rc.progress["row"] = i
                    self.log(f"  [{n + 1}/{repeat}] {i + 1}. {step['name']}")
                    self.rc.move_joints(step["pose"], step["time"])
                    end = time.monotonic() + step["wait"]
                    while time.monotonic() < end:
                        if self.rc.should_stop():
                            self.log("시퀀스 중단됨")
                            return
                        time.sleep(0.05)
        self.run_task(f"{title} (x{repeat})", run)

    # ── 주기 갱신 (100ms) ──────────────────────────────────
    def _tick(self):
        while not self.log_q.empty():
            msg = self.log_q.get_nowait()
            logging.info(msg)
            body = msg[11:]
            if body.startswith("   ") and not self.log_sdk.get():
                continue  # 상세 표시 끔
            if "✖" in body or "■" in body or "⚠" in body:
                tag = "err"
            elif body.startswith("✔"):
                tag = "ok"
            elif body.startswith("▶"):
                tag = "cmd"
            elif "SDK:" in body:
                tag = "sdk"
            else:
                tag = "detail"
            self.log_text.configure(state="normal")
            self.log_text.insert("end", msg + "\n", tag)
            self.log_text.see("end")
            self.log_text.configure(state="disabled")

        connected = self.rc.connected
        self.status_vars["conn"].set("● 연결됨" if connected else "○ 끊김")
        # 상태 수신 감시: 1.5초 이상 끊기면 경고 + 3초 간격으로 재시작 시도
        if connected and self.rc.state_age() > 1.5:
            self.status_vars["conn"].set("⚠ 상태 끊김")
            now = time.monotonic()
            if now - getattr(self, "_last_state_restart", 0.0) > 3.0:
                self._last_state_restart = now
                self.log(f"⚠ 로봇 상태가 {self.rc.state_age():.1f}초째 갱신되지 않음 (시뮬레이터 재시작?) — 재연결 시도")
                threading.Thread(target=self._restart_state_safe, daemon=True).start()
        self.status_vars["busy"].set("실행 중..." if self.busy.locked() else "대기")
        self._update_progress()
        if connected:
            st, cm = self.rc.snapshot()
            if cm is not None:
                self.status_vars["cm"].set(cm.state.name)
            if st is not None:
                try:
                    self.status_vars["battery"].set(f"{st.battery_state.level_percent:.0f}%  {st.battery_state.voltage:.1f}V")
                    pw = all(p.state == rby.PowerState.State.PowerOn for p in st.power_states)
                    sv = all(js.is_ready for js in st.joint_states)
                    self.status_vars["power"].set(f"{'ON' if pw else 'OFF'} / {'ON' if sv else 'OFF'}")
                except Exception:
                    pass
                cur_pose = {}
                for part, labels in self.cur_labels.items():
                    cur = self.rc.current_deg(part)
                    cur_pose[part] = cur
                    for lb, v in zip(labels, cur):
                        lb.configure(text=f"{v:.1f}")
                if self.preview is not None and self.nb.index(self.nb.select()) == 0 and self.preview.winfo_exists():
                    self.preview.set_current(cur_pose)
                if self.nb.index(self.nb.select()) == 2:
                    T = self.rc.ee_transform(self.cart_arm.get())
                    if T is not None:
                        x, y, z = T[:3, 3] * 1000
                        self.ee_var.set(f"손끝 위치 [mm]  X {x:8.1f}   Y {y:8.1f}   Z {z:8.1f}")
                try:
                    o = np.asarray(st.odometry)  # SE(2) 3x3 동차행렬
                    th = np.rad2deg(np.arctan2(o[1, 0], o[0, 0]))
                    self.odom_var.set(f"오도메트리  x {o[0, 2]:.2f} m   y {o[1, 2]:.2f} m   θ {th:.1f}°")
                except Exception:
                    pass
        self.root.after(100, self._tick)

    def _restart_state_safe(self):
        try:
            self.rc.restart_state_update()
        except Exception as e:
            self.log(f"✖ 상태 수신 재시작 실패: {e} — '연결 해제' 후 다시 연결하세요")

    def _update_progress(self):
        """현재 동작 패널 + 데모 목록 강조 갱신 (100ms 주기)."""
        p = self.rc.progress
        if p is None:
            self.prog_title.set("실행 중..." if self.busy.locked() else "대기 중")
            self.prog_step.set("")
            self.prog_desc.set("")
            self.prog_time.set("")
            self.prog_bar["value"] = 0
            item = None
        else:
            self.prog_title.set(f"{p['title']}   {p['i']} / {p['n']}" if p["n"] > 1 else p["title"])
            self.prog_step.set(p["step"])
            self.prog_desc.set(p["desc"])
            self.prog_time.set(f"{time.monotonic() - p['t0']:.1f}s")
            self.prog_bar["value"] = 100.0 * (p["i"] - (0 if p["n"] == 1 else 0.5)) / p["n"] if p["n"] > 1 else 50
            item = p.get("item")
        if item != self._hl_item and hasattr(self, "demo_list"):
            if self._hl_item is not None:
                self.demo_list.itemconfigure(self._hl_item, bg=C["field"], fg=C["fg"])
            if item is not None:
                self.demo_list.itemconfigure(item, bg="#4e3a12", fg=C["target"])
                self.demo_list.see(item)
            self._hl_item = item

        # '내 포즈 / 자동 시퀀스' 표: 실행 중인 줄 강조 (▶ 표시 + 주황 배경)
        row = p.get("row") if p else None
        if row != getattr(self, "_hl_row", None) and hasattr(self, "seq_tree"):
            old = getattr(self, "_hl_row", None)
            if old is not None and self.seq_tree.exists(str(old)) and old < len(self.saved_poses):
                self.seq_tree.item(str(old), tags=(), values=self._seq_values(old))
            if row is not None and self.seq_tree.exists(str(row)):
                self.seq_tree.item(str(row), tags=("running",), values=self._seq_values(row, running=True))
                self.seq_tree.see(str(row))
            self._hl_row = row

    def _set_enabled(self, on):
        self.btn_conn.configure(text="연결 해제" if on else "연결")
        for b in self.ctrl_buttons:
            b.configure(state="normal" if on else "disabled")
        if not on:
            for k in ("cm", "power", "battery"):
                self.status_vars[k].set("-")

    def _on_close(self):
        try:
            if self.rc.connected:
                self.rc.emergency_stop()
                self.rc.disconnect()
        finally:
            self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
