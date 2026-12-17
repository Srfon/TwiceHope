#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MS200による32cm区間走行・旋回・タイル地図・Web表示を内蔵する。"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
import shutil
import errno
import fcntl
import socket
from pathlib import Path
import signal
import sys
import select
import threading
import time
import traceback
from dataclasses import dataclass
from functools import cached_property, lru_cache
from typing import Optional

import cv2
import numpy as np
import serial
import uvicorn
from fastapi import FastAPI, Response
from fastapi.responses import HTMLResponse, StreamingResponse

from sts3215 import STS3215

# Import the currently deployed PNG mirror module from project root.
SCRIPT_DIR = Path(__file__).resolve().parent


PROJECT_ROOT = SCRIPT_DIR.parent if SCRIPT_DIR.name == "sts3215" else SCRIPT_DIR
if str(PROJECT_ROOT) not in sys.path:
    sys.path.append(str(PROJECT_ROOT))
from Display_Process.Log.Logger5 import save_display_mirror, LCD_MIRROR_PATH
try:
    from Display_Process.Log.Logger5 import logger as system_logger
except ImportError:
    system_logger = None


MS200_START_COMMAND = bytes.fromhex("A5 F5 A2 C1 01 81 B3 31 F2")
MS200_FRAME_SIZE = 47
MS200_HEADER = bytes((0x54, 0x2C))
POINTS_PER_FRAME = 12

MOTOR_IDS = (1, 2, 3, 4)
LEFT_IDS = (1, 3)
RIGHT_IDS = (2, 4)
MOTOR_DIRECTION = {1: 1, 2: -1, 3: 1, 4: -1}

WHEEL_DIAMETER_MM = 80.0
ENCODER_COUNTS = 4096
ROBOT_RADIUS_MM = 40.0

# LiDAR画像処理（ms200_pipeline_viewer.py v20を内蔵）
SOURCE_SIZE = 600
REAL_SIZE_MM = 1000.0
MAX_DISTANCE_MM = 2500.0
CENTER_EXCLUSION_HALF_SIZE_MM = 100.0
PROTECT_LINE_THRESHOLD = 12
PROTECT_LINE_MIN_LENGTH = 24
PROTECT_LINE_MAX_GAP = 10
PROTECT_LINE_THICKNESS = 7
CLOSE_KERNEL_SIZE = 5
ERODE_KERNEL_SIZE = 3
HOUGH_THRESHOLD = 22
HOUGH_MIN_LINE_LENGTH = 35
HOUGH_MAX_LINE_GAP = 18
NOISE_MIN_AREA = 10
NOISE_MIN_PRINCIPAL_SPAN = 15.0
NOISE_MIN_LINEARITY = 1.8
NOISE_KEEP_LARGE_AREA = 100
PANEL_SIZE = 360
PANEL_HEADER = 36
JPEG_QUALITY = 70
WEB_FPS = 20

# 2026-11-01ユーザー指示：正常動作した基準版の壁目標・距離換算は変更しない。
TARGET_CLEARANCE_MM = 100.0       # 正面壁との停止対象距離
STOP_COMMAND_CLEARANCE_MM = 100.0 # 処理後の正面Hough直線が10 cm以下で停止
SLOWDOWN_CLEARANCE_MM = 200.0
RUN_DISTANCE_MM = 320.0
MAP_MIN_ADVANCE_MM = 50.0  # 前進距離5cm以上で停止した場合は地図を非破壊マージ
TILE_WALL_MARGIN_MM = 30.0  # 現タイル境界の壁判定余裕。次タイル奥の壁と区別する
FRONT_HALF_WIDTH_MM = 90.0
FRONT_MAX_WALL_ANGLE_DEG = 60.0
FRONT_NEAR_MAX_WALL_ANGLE_DEG = 85.0  # 旋回距離内では大きく斜めの前壁も対象
SIDE_TARGET_CLEARANCE_MM = 100.0
SIDE_MAX_DETECTION_CLEARANCE_MM = 250.0
SIDE_WALL_LOOKAHEAD_MM = 250.0
SIDE_GUIDANCE_LOOKAHEAD_MM = 150.0
SIDE_MAX_PARALLEL_ANGLE_DEG = 45.0
SIDE_FILTER_ALPHA = 0.70
SIDE_HOLD_SECONDS = 0.25
LIDAR_STALE_SECONDS = 0.5
POINT_LIFETIME_SECONDS = 0.35
RENDER_INTERVAL_SECONDS = 1 / WEB_FPS
CONTROL_INTERVAL_SECONDS = 0.05
CONTROL_INTERVAL_APPROACH_SECONDS = 0.02  # 目標タイル中央の手前180mmは20ms周期で高精度監視
SEGMENT_PAUSE_SECONDS = 0.5
PROGRAM_VERSION = "MS200 MAP-PRESERVE v2 + 2026-12-13.4-UNLIMITED-CENTERING + WALL-SYMBOLS-LCD + COLOR-CIRCLE"
DATA_ROOT = Path(os.environ.get("ROBOCUP_DATA_ROOT", str(PROJECT_ROOT))).expanduser()


ENABLE_BROWSER_DISPLAY = True   # TrueでWebブラウザ表示（http://<PiのIP>:8000/）を有効化
FORWARD_POWER_SCALE = 1  # 前の基準速度（等倍: BASE_POWER=1200）へ戻す
USB_CAMERA_PORT_PREFIX = "/dev/v4l/by-path/platform-xhci-hcd."
DEFAULT_COLOR_CAMERA = USB_CAMERA_PORT_PREFIX + "0-usb-0:2:1.0-video-index0"
DEFAULT_LEFT_LETTER_CAMERA = USB_CAMERA_PORT_PREFIX + "1-usb-0:1:1.0-video-index0"
DEFAULT_RIGHT_LETTER_CAMERA = USB_CAMERA_PORT_PREFIX + "1-usb-0:2:1.0-video-index0"
MAP_WALL_DEPTH_TOLERANCE_MM = 55.0
MAP_WALL_MAX_POINT_GAP_MM = 38.0
MAP_OPEN_CENTER_HALF_WIDTH_MM = 60.0
MAP_NEAR_DIAGONAL_REFLECTION_MM = 235.0
MAP_NEAR_DIAGONAL_REFLECTION_INTENSITY = 35.0
BLACK_COVERAGE_THRESHOLD = 0.88
BLACK_NEUTRAL_COVERAGE_THRESHOLD = 0.82
BLACK_MAX_VALUE = 75
BLACK_MAX_CHANNEL_SPREAD = 10
BLACK_MIN_MEDIAN_VALUE = 6
BLACK_BLUE_VETO_RATIO = 0.30
BLACK_CONFIRM_FRAMES = 3
BLACK_CONFIRM_SECONDS = 0.18
BLACK_SAMPLE_MAX_GAP_SECONDS = 0.30
BLACK_STOP_CONFIRM_WINDOW_SECONDS = 0.40
RETRY_ROTATION_CLEARANCE_MM = 80.0  # 走行用の正面停止距離とは別の、その場旋回の近接範囲
BLACK_AFTER_BLUE_MIN_ADVANCE_MM = 75.0
BLACK_AFTER_BLUE_MIN_SECONDS = 0.30
BLACK_RETREAT_POWER = 400
BLACK_RETREAT_REAR_CLEARANCE_MM = 45.0
BLACK_RETREAT_MIN_PROGRESS_MM = 2.0
BLACK_RETREAT_STALL_SECONDS = 1.5
BLACK_RETREAT_TIMEOUT_SECONDS = 10.0  # 初回と追加の後退時間を合算する。
BLACK_CENTER_APPROACH_RESERVE_MM = 48.0
BLACK_CENTER_BACK_STEP_MM = 40.0
BLACK_CENTER_MAX_STEPS = 6
BLACK_CENTER_GRID_MM = 8.0
BLACK_CENTER_LATERAL_MM = 32.0
BLACK_CENTER_YAW_DEG = 12
BLACK_CENTER_LONGITUDINAL_MM = 144.0
BLACK_SCENE_DARK_COVERAGE_THRESHOLD = 0.70
FORWARD_ALIGN_MEASUREMENT_SPREAD_DEG = 4.0

COLOR_VIEW_FORWARD_MM = 100.0  # LiDAR原点から見たカメラ視野の代表点
COLOR_CAPTURE_INTERVAL_SECONDS = 0.1
BLUE_COVERAGE_THRESHOLD = 0.82        # 画角内の青色被覆率閾値（82%以上）
BLUE_CANDIDATE_DISTANCE_MM = 50.0     # 青被覆率82%以上が連続50mm（5cm）以上で青タイル候補
BLUE_DEPARTURE_IGNORE_MM = 140.0      # 青タイル確定地点から次タイルへ出発する際、前タイルの青を無視する初期距離（mm）
BLUE_LEAVE_CLEAR_DISTANCE_MM = 50.0   # 候補成立後に青82%未満が連続50mm続いた場合、青タイルを通過したとみなして候補を解除
BLUE_STOP_DURATION_SECONDS = 5.0      # 青タイル中央確定時の停止時間（5秒）
BLUE_BLINK_INTERVAL_SECONDS = 0.5     # blue_on.png / blue_off.png の交互切替周期（0.5秒×10区間）
BLUE_CENTER_TOLERANCE_MM = 90.0       # タイル中央到達判定の許容誤差（mm）
BLUE_SENSOR_MAX_AGE_SECONDS = 1.0     # カメラ青判定の鮮度上限（秒）
# 赤色の連続20mm検出で、その前進区間の目標距離に20mmを一度だけ加算する。
# 既存の壁による停止判定と緊急停止は変更しない。
RED_COVERAGE_THRESHOLD = 0.25           # カメラROI内の赤色被覆率（閾値は実機に応じて調整）
RED_CANDIDATE_DISTANCE_MM = 20.0        # 赤が見えたまま連続走行する必要距離
RED_FORWARD_EXTENSION_MM = 20.0        # 成立した区間の目標前進距離に加算
RED_SENSOR_MAX_AGE_SECONDS = 0.25       # 古い映像を赤の連続観測として扱わない
RED_HSV_BANDS = ((0, 10), (170, 179))
RED_MIN_SATURATION = 85
RED_MIN_VALUE = 60
BLUE_HSV_BANDS = ((90, 135),)         # OpenCV HSV での青色相範囲（H:0..179）
BLUE_MIN_SATURATION = 70
BLUE_MIN_VALUE = 50
SILVER_COVERAGE_THRESHOLD = 0.25      # 銀タイル判定とする高輝度・低彩度金属反射領域の被覆率閾値
SILVER_SHADOW_COVERAGE_THRESHOLD = 0.20  # 広い暗部とまとまった反射が共存する銀の下限
SILVER_MIN_BRIGHTNESS = 190           # 銀タイルの高輝度反射ピクセル明度下限 (V:0..255)
SILVER_MAX_SATURATION = 42            # 銀タイルの無彩色反射ピクセル彩度上限 (S:0..255)
FRONT_APPROACH_EXTRA_MM = 50.0  # 停止目標は固定。タイル末の近い前壁へ最大5cm接近。
FRONT_TURN_BOUNDARY_TOLERANCE_MM = 10.0  # 地図上の境界とHough測定の小さなずれを許容
# 原点固定の報告を受け、全距離の移動量による座標更新・追加前進は既定で無効。
ENABLE_EXPERIMENTAL_BUMP_RECOVERY = False
DISTANT_GUIDANCE_INTERVAL_SECONDS = 0.2
FORWARD_STALL_SECONDS = 2.0
FORWARD_STALL_MIN_PROGRESS_MM = 3.0
CENTER_RETRY_TOLERANCE_MM = 50.0
CENTER_RETRY_MAX = 3
TURN_POWER = 700
ALIGNMENT_POWER = 700  # 実機の通常旋回と同じ始動可能な出力
TURN_FINE_POWER = 500
TURN_90_ENCODER_COUNTS = 2048
TURN_90_SCALE = 1.30  # 左右90度にも180度で良好だった倍率を初期値として適用
RIGHT_TURN_TRIM_DEG = 9.0  # 右90度だけ停止を9度早める実機調整
TURN_180_SCALE = 1.30  # 初回実測補正1.241から約5%増量
TURN_DECISION_SECONDS = 0.60
TURN_SETTLE_SECONDS = 0.45
TURN_TIMEOUT_SECONDS = 6.0
SIDE_WALL_VOTE_RATIO = 0.35
LIDAR_TURN_SEARCH_WINDOW_DEG = 18
TURN_ENCODER_SAFETY_RATIO = 1.15

BASE_POWER = 1200
NEAR_WALL_POWER = 750
ALIGN_BASE_POWER = 900
MIN_POWER = 700
MAX_POWER = 1450  # 巡航出力1200を維持しつつ左右操舵の余力を確保
KP_WALL_DISTANCE = 8.5
KD_WALL_DISTANCE = 1.4  # 横位置誤差の微分ダンピング（蛇行・オーバーシュート抑制）
KP_WALL_ANGLE = 42.0
ALIGN_DISTANCE_THRESHOLD_MM = 15.0
ALIGN_ANGLE_THRESHOLD_DEG = 1.5
MAX_STEERING = 250
STEERING_POWER_RATIO = 0.21
MAX_STEERING_HIGH_SPEED = 360
FORWARD_DECEL_MM_S2 = 240.0  # 目標タイル中央・前壁へ向けた連続減速レート
FORWARD_STOP_LEAD_SECONDS = 0.08  # 停止コマンド後の空走先読み基準時間
FORWARD_APPROACH_WINDOW_MM = 140.0
FORWARD_CRAWL_POWER = 700  # 目標中央直前も始動可能なMIN_POWER(700)を維持し手前失速を防ぐ

# タイル移動終了後、通常の画像切り出し(前後500mm)や2500mm上限とは
# 独立した「MS200生点群の全有効距離（無制限）」を使った左右傾き補正。
TILE_PARALLEL_TOLERANCE_DEG = 3.5  # 全有効距離LiDARで左右傾きを±3.5°以内へ収束
FORWARD_ALIGN_TRIGGER_DEG = 9.0
FORWARD_ALIGN_RESUME_DEG = 4.0
TURN_PARALLEL_TOLERANCE_DEG = 4.5  # 旋回後も±4.5°以内へ確実に平行補正
INITIAL_HEADING_TOLERANCE_DEG = 6.0
TILE_PARALLEL_MAX_CORRECTION_DEG = 18.0
TILE_PARALLEL_MAX_MEASURED_DEG = 25.0
TURN_PARALLEL_MAX_MEASURED_DEG = 32.0  # 旋回不足は側壁・前後壁推定の有効角度内まで補正する
TILE_PARALLEL_MIN_SPAN_MM = 180.0
TILE_PARALLEL_ORTHOGONAL_MIN_SPAN_MM = 125.0  # 1タイル幅の前後横壁(約280mm)を確実に捉える下限スパン
TILE_PARALLEL_INLIER_MM = 32.0
TILE_PARALLEL_MIN_INLIERS = 7
TILE_PARALLEL_RETRIES = 4
# 旋回後の補正は1回の観測では行わない（誤検出による過旋回を防止）。
TURN_ALIGN_TOLERANCE_DEG = 4.0
TURN_ALIGN_MEASUREMENT_SPREAD_DEG = 3.0
TURN_ALIGN_MAX_TRUSTED_ERROR_DEG = 24.0
TURN_ALIGN_MAX_STEP_DEG = 14.0
TURN_ALIGN_MAX_PASSES = 4
UTURN_HOUGH_SEARCH_DEG = 54
UTURN_MAX_TRUSTED_ERROR_DEG = 50.0
UTURN_ALIGN_MAX_PASSES = 5
# 長距離点群から対向2壁を認識できる場合だけ中心位置を推定。
CENTERING_TOLERANCE_MM = 15.0
CENTERING_MAX_ADJUST_MM = 90.0
CENTERING_WALL_PAIR_TOLERANCE_MM = 55.0
CENTERING_LATERAL_MAX_STEER_MM = 65.0
# 無制限距離LiDAR測距による目標タイル中央からの前後ずれ補正（距離上限なし）。
POST_TURN_CENTER_MAX_ADJUST_MM = 120.0
POST_TURN_CENTER_MAX_RANGE_MM = None  # 距離上限なし：MS200生点群の全有効距離を使用
POST_TURN_CENTER_CORRIDOR_HALF_MM = 115.0  # 側壁(±150mm付近)を拾わない中央帯幅
POST_TURN_CENTER_CENTER_BAND_MM = 60.0  # 中央帯に実壁点があることを要求
POST_TURN_CENTER_WALL_BAND_MM = 34.0
POST_TURN_CENTER_MIN_POINTS = 6
POST_TURN_CENTER_MIN_SPAN_MM = 55.0
POST_TURN_CENTER_MAX_STD_MM = 14.0
POST_TURN_CENTER_SINGLE_MIN_POINTS = 7
POST_TURN_CENTER_SINGLE_MIN_SPAN_MM = 65.0
POST_TURN_CENTER_SINGLE_MAX_STD_MM = 12.0
POST_TURN_CENTER_SINGLE_WALL_MAX_RANGE_MM = None  # 片側開放時も全有効距離の壁から前後ずれを算出
TILE_CENTER_FINE_TOLERANCE_MM = 12.0  # 移動完了時の前後ずれ許容値（これ以上なら中心へ微調整）
TILE_CENTER_FINE_MAX_STEP_MM = 100.0
TILE_CENTER_FINE_MAX_PASSES = 4
TILE_CENTER_FINE_TIMEOUT_SECONDS = 3.0
TILE_CENTER_FINE_MIN_POWER = 700
TILE_CENTER_FINE_POWER = 800
TILE_CENTER_FINE_POLL_SECONDS = 0.015
# マネージャーと共有するリトライ通知。GPIO27緊急停止後だけ更新。
RETRY_SIGNAL_PATH = Path(os.environ.get(
    "ROBOT_RETRY_SIGNAL", "/dev/shm/robocup_lcd_retry.signal"))

def crc8(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = ((value << 1) ^ 0x4D) & 0xFF if value & 0x80 else (value << 1) & 0xFF
    return value


def signed_encoder_delta(current: int, previous: int) -> int:
    """0..4095のエンコーダー値をまたいだ差分を-2048..2047へ直す。"""
    return ((current - previous + 2048) % 4096) - 2048


def mix_motor_power(
    base_power: int,
    correction: int,
    *,
    min_power: int = MIN_POWER,
    max_power: int = MAX_POWER,
) -> tuple[int, int]:
    """左右差を消さずに、両輪出力を許容範囲へ平行移動する。"""
    left = float(base_power - correction)
    right = float(base_power + correction)

    # 個別に上限へ丸めると両輪が同じ値になって補正が消えるため、
    # 左右差を保ったまま2輪をまとめて範囲内へ移動する。
    if max(left, right) > max_power:
        overflow = max(left, right) - max_power
        left -= overflow
        right -= overflow
    if min(left, right) < min_power:
        shortage = min_power - min(left, right)
        left += shortage
        right += shortage

    return (
        int(np.clip(round(left), min_power, max_power)),
        int(np.clip(round(right), min_power, max_power)),
    )


_ADAPTIVE_STOP_LEAD_SECONDS = FORWARD_STOP_LEAD_SECONDS


def adaptive_steering_limit(effective_power: float) -> int:
    """走行出力に比例して操舵上限を自動調整する。"""
    scaled = int(round(abs(effective_power) * STEERING_POWER_RATIO))
    return int(np.clip(max(MAX_STEERING, scaled), MAX_STEERING, MAX_STEERING_HIGH_SPEED))


def predict_stop_lead_mm(speed_mm_s: float) -> float:
    """現在の実測前進速度(mm/s)から停止指令後の空走距離(mm)を先読みする。"""
    if not math.isfinite(speed_mm_s) or speed_mm_s <= 40.0:
        return 0.0
    lead = speed_mm_s * _ADAPTIVE_STOP_LEAD_SECONDS + (speed_mm_s * speed_mm_s) / (2.0 * 3200.0)
    return float(np.clip(lead, 0.0, 48.0))


def update_adaptive_stop_lead(pre_stop_speed_mm_s: float, actual_coast_mm: float) -> None:
    """停止後の実測空走距離から空走先読み係数をオンラインで微調整する。"""
    global _ADAPTIVE_STOP_LEAD_SECONDS
    if not (math.isfinite(pre_stop_speed_mm_s) and math.isfinite(actual_coast_mm)):
        return
    if pre_stop_speed_mm_s < 120.0 or not (0.0 <= actual_coast_mm <= 80.0):
        return
    measured_lead = actual_coast_mm / pre_stop_speed_mm_s
    clamped = float(np.clip(measured_lead, 0.03, 0.16))
    _ADAPTIVE_STOP_LEAD_SECONDS = 0.72 * _ADAPTIVE_STOP_LEAD_SECONDS + 0.28 * clamped


def forward_base_power(
    remaining_mm: float,
    wall_clearance_mm: Optional[float],
    stop_mm: float,
    *,
    cruise_power: int = BASE_POWER,
    center_retry: bool = False,
    aligning: bool = False,
) -> tuple[int, bool]:
    """残距離・前壁余裕から連続減速した基本出力と scaled フラグを返す。"""
    eff_cruise = max(NEAR_WALL_POWER, int(round(cruise_power * FORWARD_POWER_SCALE)))
    if center_retry:
        return NEAR_WALL_POWER, False

    dist_to_limit = max(0.0, float(remaining_mm))
    if wall_clearance_mm is not None and math.isfinite(wall_clearance_mm):
        dist_to_limit = min(dist_to_limit, max(0.0, wall_clearance_mm - stop_mm))

    # 残距離に応じて v = sqrt(2 * a * d) ベースで滑らかに減速する。
    brake_window_mm = max(FORWARD_APPROACH_WINDOW_MM, (eff_cruise / 1200.0) * 165.0)
    if dist_to_limit <= 45.0:
        return FORWARD_CRAWL_POWER, False
    if dist_to_limit < brake_window_mm:
        ratio = math.sqrt(max(0.0, (dist_to_limit - 35.0) / max(1.0, brake_window_mm - 35.0)))
        desired_eff = FORWARD_CRAWL_POWER + ratio * (eff_cruise - FORWARD_CRAWL_POWER)
        if aligning:
            desired_eff = min(desired_eff, float(ALIGN_BASE_POWER * FORWARD_POWER_SCALE))
        if wall_clearance_mm is not None and wall_clearance_mm <= SLOWDOWN_CLEARANCE_MM:
            desired_eff = min(desired_eff, float(NEAR_WALL_POWER))
        return int(np.clip(round(desired_eff), FORWARD_CRAWL_POWER, eff_cruise)), False

    base = NEAR_WALL_POWER if (wall_clearance_mm is not None and wall_clearance_mm <= SLOWDOWN_CLEARANCE_MM) else cruise_power
    if aligning:
        base = min(base, ALIGN_BASE_POWER)
    return int(base), True


@dataclass(frozen=True)
class Scan:
    points: np.ndarray
    timestamp: float

    @cached_property
    def pipeline(self):
        """同じスナップショットの描画・判定で前処理とHough結果を共有する。"""
        return process_pipeline(self.points[:, :2].astype(np.float32, copy=False))


class SideWallFilter:
    """Hough線の瞬間的な欠落と距離の跳びを抑える短時間フィルター。"""

    def __init__(self) -> None:
        self.left: Optional[tuple[float, float, float]] = None
        self.right: Optional[tuple[float, float, float]] = None

    @staticmethod
    def _update_side(
        previous: Optional[tuple[float, float, float]],
        current: Optional[float],
        ahead: Optional[float],
        now: float,
    ) -> Optional[tuple[float, float, float]]:
        if current is not None and ahead is not None:
            if previous is None:
                return current, ahead, now
            old_current, old_ahead, _ = previous
            alpha = SIDE_FILTER_ALPHA
            return (
                alpha * current + (1.0 - alpha) * old_current,
                alpha * ahead + (1.0 - alpha) * old_ahead,
                now,
            )
        if previous is not None and now - previous[2] <= SIDE_HOLD_SECONDS:
            return previous
        return None

    def update(
        self,
        left: Optional[float],
        right: Optional[float],
        left_ahead: Optional[float],
        right_ahead: Optional[float],
        now: float,
    ) -> tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
        self.left = self._update_side(self.left, left, left_ahead, now)
        self.right = self._update_side(self.right, right, right_ahead, now)
        return (
            None if self.left is None else self.left[0],
            None if self.right is None else self.right[0],
            None if self.left is None else self.left[1],
            None if self.right is None else self.right[1],
        )


class MS200:
    def __init__(self, port: str, baudrate: int, angle_offset_deg: float):
        self.port = port
        self.baudrate = baudrate
        self.angle_offset_deg = angle_offset_deg
        self._serial: Optional[serial.Serial] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._bins: list[Optional[tuple[float, float, float, float]]] = [None] * 360
        self._last_frame_time = 0.0
        self.error: Optional[BaseException] = None

    def start(self) -> None:
        self._serial = serial.Serial(self.port, self.baudrate, timeout=0.05)
        self._serial.reset_input_buffer()
        self._serial.write(MS200_START_COMMAND)
        self._serial.flush()
        self._thread = threading.Thread(target=self._run, name="ms200", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._serial is not None:
            self._serial.close()
            self._serial = None

    def _read_frame(self) -> Optional[bytes]:
        assert self._serial is not None
        while not self._stop.is_set():
            first = self._serial.read(1)
            if first != MS200_HEADER[:1]:
                continue
            second = self._serial.read(1)
            if second != MS200_HEADER[1:]:
                continue
            rest = self._serial.read(MS200_FRAME_SIZE - 2)
            if len(rest) != MS200_FRAME_SIZE - 2:
                continue
            frame = MS200_HEADER + rest
            if crc8(frame[:-1]) == frame[-1]:
                return frame
        return None

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                frame = self._read_frame()
                if frame is None:
                    continue
                start_deg = int.from_bytes(frame[4:6], "little") * 0.01
                end_deg = int.from_bytes(frame[42:44], "little") * 0.01
                span = (end_deg - start_deg) % 360.0
                now = time.monotonic()
                updates: list[tuple[int, float, float, float]] = []
                for index in range(POINTS_PER_FRAME):
                    pos = 6 + index * 3
                    distance = float(int.from_bytes(frame[pos:pos + 2], "little"))
                    intensity = float(frame[pos + 2])
                    angle = (start_deg + span * index / (POINTS_PER_FRAME - 1) + self.angle_offset_deg) % 360.0
                    if distance > 0:
                        updates.append((int(round(angle)) % 360, angle, distance, intensity))
                with self._lock:
                    for bin_index, angle, distance, intensity in updates:
                        self._bins[bin_index] = (angle, distance, intensity, now)
                    self._last_frame_time = now
        except BaseException as exc:
            self.error = exc
            self._stop.set()

    def snapshot(self) -> Scan:
        with self._lock:
            now = time.monotonic()
            rows = [item[:3] for item in self._bins if item is not None and now - item[3] <= POINT_LIFETIME_SECONDS]
            timestamp = self._last_frame_time
        if not rows:
            return Scan(np.empty((0, 3), dtype=np.float32), timestamp)
        return Scan(np.asarray(rows, dtype=np.float32), timestamp)


class Motors:
    """4輪サーボ。緊急停止要求後の非ゼロ速度指令はすべて破棄する。"""

    def __init__(self, port: str, emergency: Optional[threading.Event] = None):
        self.servo = STS3215(port=port, baudrate=1_000_000, timeout=0.05)
        self._last_command: Optional[tuple[int, int]] = None
        self._emergency = emergency if emergency is not None else threading.Event()
        self._io_lock = threading.RLock()
        self._closed = False
        self._opened = False
        self.motion_serial = 0
        self.stopped_since: Optional[float] = None

    def start(self) -> None:
        with self._io_lock:
            if self._emergency.is_set():
                raise RuntimeError("緊急停止中のためモーターを初期化しません")
            self.servo.open()
            self._opened = True
            for motor_id in MOTOR_IDS:
                if self._emergency.is_set():
                    raise RuntimeError("モーター初期化中に緊急停止しました")
                if not self.servo.ping(motor_id):
                    raise RuntimeError(f"モーターID={motor_id}が応答しません")
            for motor_id in MOTOR_IDS:
                if self._emergency.is_set():
                    raise RuntimeError("モーター初期化中に緊急停止しました")
                self.servo.set_mode(motor_id, self.servo.MODE_VELOCITY)
                self.servo.torque(motor_id, True)
            self._send_locked(0, 0, force=True)

    @staticmethod
    def _raw_speed(motor_id: int, speed: int) -> int:
        signed = int(speed) * MOTOR_DIRECTION[motor_id]
        return abs(signed) if signed >= 0 else abs(signed) | 0x8000

    def _send_locked(self, left: int, right: int, force: bool = False) -> None:
        command = (int(left), int(right))
        if not force and command == self._last_command:
            return
        # この区間の4回の書き込みは _io_lock で排他する。
        for motor_id in LEFT_IDS:
            self.servo.write_u16(motor_id, self.servo.ADDR_GOAL_SPEED,
                                 self._raw_speed(motor_id, left))
        for motor_id in RIGHT_IDS:
            self.servo.write_u16(motor_id, self.servo.ADDR_GOAL_SPEED,
                                 self._raw_speed(motor_id, right))
        if left != 0 or right != 0:
            self.motion_serial += 1
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = time.monotonic()
        self._last_command = command

    def drive(self, left: int, right: int, force: bool = False, *, scaled: bool = True) -> None:
        # GPIOコールバックが優先して立てるラッチは、ロックの前後で調べる。
        if self._emergency.is_set() and (left != 0 or right != 0):
            return
        with self._io_lock:
            if self._closed:
                return
            if self._emergency.is_set() and (left != 0 or right != 0):
                return
            # 巡航時のみ FORWARD_POWER_SCALE を適用し、低速微調整・減速帯・後退は実出力を維持する。
            if scaled and left * right > 0:
                left = int(round(left * FORWARD_POWER_SCALE))
                right = int(round(right * FORWARD_POWER_SCALE))
            self._send_locked(left, right, force=force)

    def stop(self, force: bool = False) -> None:
        self.drive(0, 0, force=force)

    def emergency_stop(self) -> None:
        """最優先で再加速禁止→全輪速度0。通信の完了までは物理停止を保証できない。"""
        self._emergency.set()
        with self._io_lock:
            if self._opened and not self._closed:
                self._send_locked(0, 0, force=True)

    def encoder_pair(self) -> tuple[int, int]:
        with self._io_lock:
            if self._emergency.is_set():
                raise RuntimeError("緊急停止によってエンコーダ読み取りを中断しました")
            left = self.servo.read_u16(1, self.servo.ADDR_PRESENT_POSITION)
            right = self.servo.read_u16(2, self.servo.ADDR_PRESENT_POSITION)
        return left, right

    def read_battery_state(self) -> tuple[Optional[float], dict[int, float], Optional[float]]:
        """STS3215各モーターの供給電圧(0x3E, V)と消費積算用の合計電流(0x45, A)を安全に読み出す。"""
        with self._io_lock:
            if not self._opened or self._closed or self._emergency.is_set():
                return None, {}, None
            voltages: dict[int, float] = {}
            total_amps = 0.0
            got_current = False
            for motor_id in MOTOR_IDS:
                if self._emergency.is_set() or self._closed:
                    break
                volts = _read_servo_voltage_v(self.servo, motor_id)
                if volts is not None:
                    voltages[motor_id] = volts
                amps = _read_servo_current_a_internal(self.servo, motor_id)
                if amps is not None:
                    total_amps += amps
                    got_current = True
            avg_v = (round(sum(voltages.values()) / len(voltages), 3)
                     if voltages else None)
            return avg_v, voltages, (total_amps if got_current else None)

    def close(self) -> None:
        with self._io_lock:
            if self._closed:
                return
            self._closed = True
            if not self._opened:
                return
            try:
                self._send_locked(0, 0, force=True)
            finally:
                try:
                    for motor_id in MOTOR_IDS:
                        self.servo.torque(motor_id, False)
                finally:
                    self.servo.close()
                    self._opened = False


STS3215_ADDR_PRESENT_VOLTAGE = 0x3E  # 62: Present Voltage (1 byte, 0.1V/unit)
STS3215_ADDR_PRESENT_CURRENT = 0x45  # 69: Present Current (2 bytes u16, 6.5mA/unit)
STS3215_CURRENT_UNIT_A = 0.0065
DEFAULT_MOTOR_BATTERY_AH = 2.2  # モーター用バッテリー定格容量の既定値 (2200mAh = 2.200Ah)
# 6V〜2S(LiPo/LiFe/NiMH)および3S(LiPo/LiFe/8セルNiMH)の広い電圧帯で0%張り付きを防ぐ推定カーブ
_BATTERY_CURVE_2S = (
    (4.50, 0.0),
    (5.50, 8.0),
    (6.00, 18.0),
    (6.40, 28.0),
    (6.80, 40.0),
    (7.20, 54.0),
    (7.50, 68.0),
    (7.80, 82.0),
    (8.10, 93.0),
    (8.40, 100.0),
)
_BATTERY_CURVE_3S = (
    (8.40, 0.0),
    (9.20, 12.0),
    (9.80, 24.0),
    (10.40, 38.0),
    (11.10, 58.0),
    (11.60, 74.0),
    (12.10, 89.0),
    (12.60, 100.0),
)
_DETECTED_BATTERY_CELLS: Optional[int] = None


def estimate_motor_battery_percent(volts: Optional[float]) -> tuple[Optional[float], Optional[int]]:
    """モーター供給電圧(V)から2S/3S系バッテリーを自動判別し、(残量%, セル数)を返す。"""
    global _DETECTED_BATTERY_CELLS
    if volts is None or not math.isfinite(volts) or volts < 4.0:
        return None, _DETECTED_BATTERY_CELLS
    if volts >= 9.2:
        _DETECTED_BATTERY_CELLS = 3
    elif _DETECTED_BATTERY_CELLS is None:
        _DETECTED_BATTERY_CELLS = 2
    cells = _DETECTED_BATTERY_CELLS
    curve = _BATTERY_CURVE_3S if cells == 3 else _BATTERY_CURVE_2S
    if volts <= curve[0][0]:
        return 0.0, cells
    if volts >= curve[-1][0]:
        return 100.0, cells
    for (v0, p0), (v1, p1) in zip(curve, curve[1:]):
        if v0 <= volts <= v1:
            ratio = (volts - v0) / (v1 - v0)
            return round(p0 + ratio * (p1 - p0), 2), cells
    return None, cells


def _read_servo_voltage_v(servo: STS3215, motor_id: int) -> Optional[float]:
    """STS3215の供給電圧(V)を読み出す。ライブラリのreadメソッド差を吸収する。"""
    addr = int(getattr(servo, "ADDR_PRESENT_VOLTAGE", STS3215_ADDR_PRESENT_VOLTAGE))
    try:
        if hasattr(servo, "read_u8"):
            volts = float(servo.read_u8(motor_id, addr)) / 10.0
        elif hasattr(servo, "read_byte"):
            volts = float(servo.read_byte(motor_id, addr)) / 10.0
        elif hasattr(servo, "read_bytes"):
            data = servo.read_bytes(motor_id, addr, 1)
            volts = float(data[0]) / 10.0 if data else -1.0
        elif hasattr(servo, "read_voltage"):
            raw = float(servo.read_voltage(motor_id))
            volts = raw / 10.0 if raw > 30.0 else raw
        else:
            # read_u16はリトルエンディアンで下位バイトが0x3E(電圧)、上位バイトが0x3F(温度)。
            raw_u16 = int(servo.read_u16(motor_id, addr))
            lo = raw_u16 & 0xFF
            hi = (raw_u16 >> 8) & 0xFF
            raw_v = hi if (lo < 45 and 45 <= hi <= 160) else lo
            volts = float(raw_v) / 10.0
    except Exception:
        return None
    if math.isfinite(volts) and 3.0 <= volts <= 25.0:
        return round(volts, 1)
    return None


def _read_servo_current_a_internal(servo: STS3215, motor_id: int) -> Optional[float]:
    """バッテリー消費量積算(Ah)のためだけにSTS3215内部電流(0x45)を読み出す。"""
    addr = int(getattr(servo, "ADDR_PRESENT_CURRENT", STS3215_ADDR_PRESENT_CURRENT))
    try:
        if hasattr(servo, "read_current"):
            raw = float(servo.read_current(motor_id))
            amps = abs(raw) / 1000.0 if abs(raw) > 20.0 else abs(raw)
        else:
            raw_u16 = int(servo.read_u16(motor_id, addr))
            amps = float(raw_u16 & 0x7FFF) * STS3215_CURRENT_UNIT_A
    except Exception:
        return None
    if math.isfinite(amps) and 0.0 <= amps <= 10.0:
        return amps
    return None


def probe_motor_battery_once(port: str) -> tuple[Optional[float], dict[int, float]]:
    """走行前の待機中にトルクを入れず単発でモーター用バッテリー電圧(V)を確認し、すぐポートを閉じる。"""
    servo: Optional[STS3215] = None
    try:
        servo = STS3215(port=port, baudrate=1_000_000, timeout=0.05)
        servo.open()
        voltages: dict[int, float] = {}
        for motor_id in MOTOR_IDS:
            volts = _read_servo_voltage_v(servo, motor_id)
            if volts is not None:
                voltages[motor_id] = volts
        avg_v = (round(sum(voltages.values()) / len(voltages), 3)
                 if voltages else None)
        return avg_v, voltages
    except Exception:
        return None, {}
    finally:
        if servo is not None:
            try:
                servo.close()
            except Exception:
                pass


def standby_battery_monitor_loop(port: str, view, stop_event: threading.Event,
                                 interval_seconds: float = 2.0) -> None:
    """走行前の待機中・view-only中にもバッテリー残量を定期更新する。"""
    while not stop_event.is_set():
        try:
            avg_v, voltages = probe_motor_battery_once(port)
            if avg_v is not None:
                view.set_motor_battery(avg_v, voltages)
        except Exception:
            pass
        stop_event.wait(interval_seconds)


def motor_battery_monitor_loop(motors: Motors, view, stopping: threading.Event,
                               interval_seconds: float = 1.0) -> None:
    """走行制御を妨げない間隔でモーター用バッテリー電圧・残量を定期取得して更新する。"""
    last_t = time.monotonic()
    while not stopping.is_set() and not motors._closed:
        now = time.monotonic()
        dt = max(0.0, min(5.0, now - last_t))
        last_t = now
        try:
            avg_v, voltages, total_amps = motors.read_battery_state()
            if avg_v is not None:
                view.set_motor_battery(avg_v, voltages, total_current_a=total_amps, dt_seconds=dt)
        except Exception:
            pass
        stopping.wait(interval_seconds)


@dataclass(frozen=True)
class PipelineResult:
    """走行判断とWeb表示で共有する各画像処理工程。"""

    raw_binary: np.ndarray
    filtered_binary: np.ndarray
    closed: np.ndarray
    eroded: np.ndarray
    cleaned: np.ndarray
    lines: list[tuple[int, int, int, int]]

    @cached_property
    def recovered_side_lines(self) -> list[tuple[int, int, int, int]]:
        """収縮で途切れた側壁を、クロージングと実測画素から復元する。"""
        recovered = []
        support = cv2.dilate(self.filtered_binary, np.ones((3, 3), np.uint8))
        for x1, y1, x2, y2 in hough_lines(self.closed):
            dx, dy = x2 - x1, y2 - y1
            if abs(dy) < HOUGH_MIN_LINE_LENGTH or abs(dx) > abs(dy) * math.tan(math.radians(40)):
                continue
            xs = np.rint(np.linspace(x1, x2, 16)).astype(int)
            ys = np.rint(np.linspace(y1, y2, 16)).astype(int)
            # 端の2点や大きな隙間だけで直線を作らない。
            hits = (support[ys, xs] > 0).reshape(4, 4).sum(axis=1)
            if np.all(hits >= 2) and hits.sum() >= 12:
                recovered.append((x1, y1, x2, y2))
        return recovered


@dataclass(frozen=True)
class HoughScan:
    """前処理を通過し、Houghで抽出された線分だけを保持する。"""

    lines: np.ndarray
    timestamp: float


def pipeline_for_scan(scan) -> PipelineResult:
    if isinstance(scan, Scan):
        return scan.pipeline
    return process_pipeline(scan.points[:, :2].astype(np.float32, copy=False))


def capture_hough_scan(scan) -> HoughScan:
    if isinstance(scan, HoughScan):
        return scan
    result = pipeline_for_scan(scan)
    return HoughScan(np.asarray(result.lines, dtype=np.float32).reshape(-1, 4), scan.timestamp)


def rotate_hough_scan(scan: HoughScan, degrees: float) -> HoughScan:
    """車体の左旋回を正とする。固定壁は画像では時計回りに移動する。"""
    radians = math.radians(degrees)
    rotation = np.array([[math.cos(radians), -math.sin(radians)],
                         [math.sin(radians), math.cos(radians)]], dtype=np.float32)
    center = float(SOURCE_SIZE // 2)
    endpoints = scan.lines.reshape(-1, 2)
    transformed = (endpoints - center) @ rotation.T + center
    return HoughScan(transformed.reshape(-1, 4), scan.timestamp)


def hough_line_image(scan: HoughScan) -> np.ndarray:
    image = np.zeros((SOURCE_SIZE, SOURCE_SIZE), dtype=np.uint8)
    for x1, y1, x2, y2 in scan.lines:
        cv2.line(image, (round(float(x1)), round(float(y1))),
                 (round(float(x2)), round(float(y2))), 255, 1)
    return image


def sample_hough_lines(scan: HoughScan) -> np.ndarray:
    samples = []
    for x1, y1, x2, y2 in scan.lines:
        length = math.hypot(x2 - x1, y2 - y1)
        count = max(2, min(120, math.ceil(length / 3.0)))
        ratio = np.linspace(0.0, 1.0, count)[:, None]
        samples.append(np.array([x1, y1]) + ratio * np.array([x2 - x1, y2 - y1]))
    if not samples:
        return np.empty((0, 2), dtype=np.float32)
    points = np.vstack(samples)
    visible = np.all((points >= 0) & (points < SOURCE_SIZE), axis=1)
    return points[visible][::max(1, math.ceil(int(visible.sum()) / 1000))]


def polar_to_xy(points: np.ndarray) -> np.ndarray:
    if len(points) == 0:
        return np.empty((0, 2), dtype=np.float32)
    angles = np.deg2rad(points[:, 0])
    return np.column_stack(
        (points[:, 1] * np.sin(angles), points[:, 1] * np.cos(angles))
    ).astype(np.float32)


def points_to_binary(points: np.ndarray) -> np.ndarray:
    image = np.zeros((SOURCE_SIZE, SOURCE_SIZE), dtype=np.uint8)
    center = SOURCE_SIZE // 2
    pixels_per_mm = SOURCE_SIZE / REAL_SIZE_MM
    half = REAL_SIZE_MM / 2.0
    for x, y in polar_to_xy(points):
        if abs(x) > half or abs(y) > half:
            continue
        px = int(round(center + x * pixels_per_mm))
        py = int(round(center - y * pixels_per_mm))
        if 2 <= px < SOURCE_SIZE - 2 and 2 <= py < SOURCE_SIZE - 2:
            cv2.circle(image, (px, py), 2, 255, -1)
    return image


def protected_center_line_mask(raw_binary: np.ndarray) -> np.ndarray:
    """中心20×20 cm内で直線を形成する点を保護する。"""
    center = SOURCE_SIZE // 2
    half_pixels = int(round(CENTER_EXCLUSION_HALF_SIZE_MM * SOURCE_SIZE / REAL_SIZE_MM))
    center_roi = np.zeros_like(raw_binary)
    cv2.rectangle(
        center_roi,
        (center - half_pixels, center - half_pixels),
        (center + half_pixels, center + half_pixels),
        255,
        -1,
    )
    center_points = cv2.bitwise_and(raw_binary, center_roi)
    small_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    center_points = cv2.morphologyEx(center_points, cv2.MORPH_CLOSE, small_close)
    found = cv2.HoughLinesP(
        center_points,
        1,
        np.pi / 180,
        threshold=PROTECT_LINE_THRESHOLD,
        minLineLength=PROTECT_LINE_MIN_LENGTH,
        maxLineGap=PROTECT_LINE_MAX_GAP,
    )
    protected = np.zeros_like(raw_binary)
    if found is not None:
        for x1, y1, x2, y2 in np.asarray(found).reshape(-1, 4):
            cv2.line(
                protected,
                (int(x1), int(y1)),
                (int(x2), int(y2)),
                255,
                PROTECT_LINE_THICKNESS,
            )
    return cv2.bitwise_and(protected, center_roi)


def filter_navigation_points(
    points: np.ndarray,
    protected_lines: Optional[np.ndarray] = None,
) -> np.ndarray:
    if len(points) == 0:
        return points
    xy = polar_to_xy(points)
    inside_center_square = (
        (np.abs(xy[:, 0]) <= CENTER_EXCLUSION_HALF_SIZE_MM)
        & (np.abs(xy[:, 1]) <= CENTER_EXCLUSION_HALF_SIZE_MM)
    )
    protected = np.zeros(len(points), dtype=bool)
    if protected_lines is not None:
        center = SOURCE_SIZE // 2
        pixels_per_mm = SOURCE_SIZE / REAL_SIZE_MM
        px = np.rint(center + xy[:, 0] * pixels_per_mm).astype(np.int32)
        py = np.rint(center - xy[:, 1] * pixels_per_mm).astype(np.int32)
        visible = (
            (px >= 0) & (px < SOURCE_SIZE)
            & (py >= 0) & (py < SOURCE_SIZE)
        )
        protected[visible] = protected_lines[py[visible], px[visible]] > 0
    keep = ((~inside_center_square) | protected) & (points[:, 1] <= MAX_DISTANCE_MM)
    return points[keep]


def add_grid(image: np.ndarray) -> np.ndarray:
    color = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    center = SOURCE_SIZE // 2
    pixels_per_mm = SOURCE_SIZE / REAL_SIZE_MM
    for mm in np.arange(-REAL_SIZE_MM / 2, REAL_SIZE_MM / 2 + 1, 100):
        px = round(center + mm * pixels_per_mm)
        py = round(center - mm * pixels_per_mm)
        if 0 <= px < SOURCE_SIZE:
            cv2.line(color, (px, 0), (px, SOURCE_SIZE - 1), (35, 35, 35), 1)
        if 0 <= py < SOURCE_SIZE:
            cv2.line(color, (0, py), (SOURCE_SIZE - 1, py), (35, 35, 35), 1)
    color[image > 0] = (0, 255, 0)
    cv2.circle(color, (center, center), 4, (0, 0, 255), -1)
    cv2.arrowedLine(color, (center, center), (center, center - 50), (255, 255, 0), 2)
    return color


def hough_lines(binary: np.ndarray) -> list[tuple[int, int, int, int]]:
    found = cv2.HoughLinesP(
        binary,
        1,
        np.pi / 180,
        threshold=HOUGH_THRESHOLD,
        minLineLength=HOUGH_MIN_LINE_LENGTH,
        maxLineGap=HOUGH_MAX_LINE_GAP,
    )
    if found is None:
        return []
    return [
        tuple(int(value) for value in line)
        for line in np.asarray(found).reshape(-1, 4)
    ]


def remove_scattered_components(binary: np.ndarray) -> np.ndarray:
    """PCAで短く丸い孤立成分を除去し、斜めを含む壁成分を残す。"""
    cleaned = np.zeros_like(binary)
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        x, y, width, height = cv2.boundingRect(contour)
        shifted = contour - np.array([[[x, y]]], dtype=contour.dtype)
        component = np.zeros((height, width), dtype=np.uint8)
        cv2.drawContours(component, [shifted], -1, 255, cv2.FILLED)
        ys, xs = np.nonzero(component)
        if len(xs) < 2:
            continue
        area = len(xs)
        coordinates = np.column_stack((xs, ys)).astype(np.float32)
        centered = coordinates - coordinates.mean(axis=0, keepdims=True)
        covariance = np.cov(centered, rowvar=False)
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        major_index = int(np.argmax(eigenvalues))
        major_value = max(float(eigenvalues[major_index]), 0.0)
        minor_value = max(float(eigenvalues[1 - major_index]), 0.0)
        linearity = math.sqrt((major_value + 1e-6) / (minor_value + 1e-6))
        projection = centered @ eigenvectors[:, major_index]
        principal_span = float(projection.max() - projection.min())
        wall_shaped = (
            area >= NOISE_MIN_AREA
            and principal_span >= NOISE_MIN_PRINCIPAL_SPAN
            and linearity >= NOISE_MIN_LINEARITY
        )
        large_component = (
            area >= NOISE_KEEP_LARGE_AREA
            and principal_span >= NOISE_MIN_PRINCIPAL_SPAN
        )
        if wall_shaped or large_component:
            target = cleaned[y:y + height, x:x + width]
            cv2.bitwise_or(target, component, dst=target)
    return cleaned


def process_pipeline(raw_points: np.ndarray) -> PipelineResult:
    """Raw点群からHough線分までを一度だけ計算する。"""
    raw_binary = points_to_binary(raw_points)
    protected_lines = protected_center_line_mask(raw_binary)
    filtered = filter_navigation_points(raw_points, protected_lines)
    filtered_binary = points_to_binary(filtered)
    close_kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (CLOSE_KERNEL_SIZE, CLOSE_KERNEL_SIZE)
    )
    erode_kernel = cv2.getStructuringElement(
        cv2.MORPH_RECT, (ERODE_KERNEL_SIZE, ERODE_KERNEL_SIZE)
    )
    closed = cv2.morphologyEx(filtered_binary, cv2.MORPH_CLOSE, close_kernel)
    eroded = cv2.erode(closed, erode_kernel, iterations=1)
    cleaned = remove_scattered_components(eroded)
    lines = hough_lines(cleaned)
    return PipelineResult(
        raw_binary=raw_binary,
        filtered_binary=filtered_binary,
        closed=closed,
        eroded=eroded,
        cleaned=cleaned,
        lines=lines,
    )


def make_panel(image: np.ndarray, title: str) -> np.ndarray:
    color = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image
    resized = cv2.resize(color, (PANEL_SIZE, PANEL_SIZE), interpolation=cv2.INTER_AREA)
    panel = np.full((PANEL_SIZE + PANEL_HEADER, PANEL_SIZE, 3), 18, dtype=np.uint8)
    panel[PANEL_HEADER:] = resized
    cv2.putText(panel, title, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.66, (255, 255, 255), 2)
    cv2.rectangle(panel, (0, 0), (PANEL_SIZE - 1, PANEL_SIZE + PANEL_HEADER - 1), (110, 110, 110), 2)
    return panel


def create_dashboard_from_result(
    result: PipelineResult,
    annotations: Optional[list[str]] = None,
) -> np.ndarray:
    hough_image = cv2.cvtColor(result.cleaned, cv2.COLOR_GRAY2BGR)
    for x1, y1, x2, y2 in result.lines:
        cv2.line(hough_image, (x1, y1), (x2, y2), (0, 200, 255), 2)

    center = SOURCE_SIZE // 2
    radius_px = max(3, round(ROBOT_RADIUS_MM * SOURCE_SIZE / REAL_SIZE_MM))
    cv2.circle(hough_image, (center, center), radius_px, (0, 0, 255), 2)
    cv2.arrowedLine(hough_image, (center, center), (center, center - 45), (255, 255, 0), 2)
    cv2.putText(hough_image, f"lines: {len(result.lines)}", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    for index, text in enumerate(annotations or []):
        cv2.putText(
            hough_image,
            text,
            (12, 56 + index * 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (0, 255, 0) if index < 3 else (255, 255, 0),
            2,
        )
    cv2.putText(hough_image, PROGRAM_VERSION, (12, SOURCE_SIZE - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 180, 180), 1)

    stages = [
        ("1. Raw (Unfiltered)", add_grid(result.raw_binary)),
        ("2. 20x20 Filter + Line Keep", add_grid(result.filtered_binary)),
        ("3. Mild Closing", result.closed),
        ("4. After Erosion", result.eroded),
        ("5. Noise Filter", result.cleaned),
        ("6. Hough Lines", hough_image),
    ]
    cell_height = PANEL_SIZE + PANEL_HEADER
    dashboard = np.full((cell_height * 2, PANEL_SIZE * 3, 3), 8, dtype=np.uint8)
    for index, (title, image) in enumerate(stages):
        row, column = divmod(index, 3)
        y = row * cell_height
        x = column * PANEL_SIZE
        dashboard[y:y + cell_height, x:x + PANEL_SIZE] = make_panel(image, title)
    return dashboard


def parallel_error_deg(lines: list[tuple[int, int, int, int]]) -> Optional[float]:
    errors: list[float] = []
    for x1, y1, x2, y2 in lines:
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length < 40:
            continue
        error = math.degrees(math.atan2(dx, -dy))
        while error > 90:
            error -= 180
        while error < -90:
            error += 180
        if abs(error) <= 35:
            errors.append(error)
    return float(np.median(errors)) if errors else None


def front_wall_measurement(
    lines, turn_clearance_mm: float = STOP_COMMAND_CLEARANCE_MM,
) -> tuple[Optional[float], Optional[float]]:
    """進路を横切る前壁の隙間と水平からの傾き。側壁の無制限な延長は使わない。"""
    candidates: list[tuple[float, float]] = []
    mm_per_pixel = REAL_SIZE_MM / SOURCE_SIZE
    corridor_px = FRONT_HALF_WIDTH_MM / mm_per_pixel
    robot_x = robot_y = SOURCE_SIZE // 2
    for x1, y1, x2, y2 in lines:
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length < 35 or abs(dx) < 1:
            continue
        # 斜めの前壁も対象にするが、ほぼ進路に平行な線は除外する。
        wall_angle = math.degrees(math.atan2(dy, dx))
        while wall_angle > 90:
            wall_angle -= 180
        while wall_angle < -90:
            wall_angle += 180
        if abs(wall_angle) > FRONT_NEAR_MAX_WALL_ANGLE_DEG:
            continue
        left, right = sorted((x1, x2))
        if right < robot_x - corridor_px or left > robot_x + corridor_px:
            continue
        overlap = min(right, robot_x + corridor_px) - max(left, robot_x - corridor_px)
        if overlap * mm_per_pixel < 20.0:
            continue
        outside = max(left - robot_x, robot_x - right, 0.0) * mm_per_pixel
        if outside > 40.0:
            continue
        # 直線をロボット中心Xまで延長し、前方距離を求める。
        y_at_robot = y1 + (robot_x - x1) * dy / dx
        center_distance = (robot_y - y_at_robot) * mm_per_pixel
        clearance = center_distance - ROBOT_RADIUS_MM
        if abs(wall_angle) > FRONT_MAX_WALL_ANGLE_DEG:
            # 近い斜め前壁は正対を待たず旋回対象にする。ただし中心線を
            # 実際に横切る線分に限り、側壁の延長を前壁と誤認しない。
            if clearance > turn_clearance_mm or not left <= robot_x <= right:
                continue
        if clearance > 0:
            candidates.append((clearance, wall_angle))
    return min(candidates) if candidates else (None, None)


def front_wall_clearance_mm(lines: list[tuple[int, int, int, int]]) -> Optional[float]:
    return front_wall_measurement(lines)[0]


def planned_wall_turn(direction: str, angle_deg: int, before_error: float,
                      wall_angle: Optional[float]) -> tuple[float, float, float]:
    """前壁に正対するための角度を通常旋回へ一度だけ加える。左旋回を正とする。"""
    signed_nominal = float(angle_deg if direction == "LEFT" else -angle_deg)
    correction = before_error if wall_angle is None else -wall_angle
    expected_rotation = signed_nominal + correction
    magnitude = abs(expected_rotation)
    if direction == "RIGHT" and angle_deg == 90:
        magnitude = max(5.0, magnitude - RIGHT_TURN_TRIM_DEG)
    return magnitude, expected_rotation, correction


def front_wall_turn_plan(lines, direction: str, nominal: int,
                         stop_command_mm: float) -> tuple[float, float, float]:
    """旋回直前の処理済み前壁角だけを通常旋回へ合成。測定不可なら元の角度。"""
    clearance, angle = front_wall_measurement(lines, stop_command_mm)
    if (clearance is None or angle is None or not math.isfinite(clearance)
            or not math.isfinite(angle)):
        angle = None
    plan = planned_wall_turn(direction, nominal, 0.0, angle)
    print(f"[TURN PLAN] front={clearance}, wall_angle={angle}, "
          f"add={plan[2]:+.1f}deg, expected={plan[1]:+.1f}deg, motor={plan[0]:.1f}deg")
    return plan


class FrontWallApproach:
    """通常距離に到達したときだけ、停止目標+5cm内の前壁へ接近を継続する。"""

    def __init__(self):
        self.limit_mm: Optional[float] = None

    def distance_stop(self, travelled_mm: float, target_mm: float,
                      clearance_mm: Optional[float], stop_mm: float) -> bool:
        if travelled_mm < target_mm:
            return False
        if (clearance_mm is None or not math.isfinite(clearance_mm)
                or not stop_mm < clearance_mm <= stop_mm + FRONT_APPROACH_EXTRA_MM):
            return True
        if self.limit_mm is None:
            self.limit_mm = travelled_mm + FRONT_APPROACH_EXTRA_MM
            print(f"[FRONT APPROACH] front={clearance_mm:.1f}mm, stop={stop_mm:.1f}mm, "
                  f"limit={self.limit_mm:.1f}mm")
        return travelled_mm >= self.limit_mm


def side_wall_clearances_mm(
    lines: list[tuple[int, int, int, int]], *, for_mapping: bool = False,
) -> tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
    """左右壁の現在位置と15 cm前方での予測隙間を返す。"""
    mm_per_pixel = REAL_SIZE_MM / SOURCE_SIZE
    lookahead_px = SIDE_WALL_LOOKAHEAD_MM / mm_per_pixel
    guidance_ahead_px = SIDE_GUIDANCE_LOOKAHEAD_MM / mm_per_pixel
    robot_x = robot_y = SOURCE_SIZE // 2
    left_candidates: list[tuple[float, float]] = []
    right_candidates: list[tuple[float, float]] = []

    for x1, y1, x2, y2 in lines:
        dx, dy = x2 - x1, y2 - y1
        if math.hypot(dx, dy) < HOUGH_MIN_LINE_LENGTH or abs(dy) < 1:
            continue
        front_distance, _ = front_wall_measurement([(x1, y1, x2, y2)])
        if front_distance is not None and front_distance <= SLOWDOWN_CLEARANCE_MM:
            # 近くの斜め前壁を左右の壁として二重計上しない。
            continue

        # 画像上で縦に近い線だけを左右壁として扱う。
        parallel_angle = math.degrees(math.atan2(dx, -dy))
        while parallel_angle > 90:
            parallel_angle -= 180
        while parallel_angle < -90:
            parallel_angle += 180
        if abs(parallel_angle) > SIDE_MAX_PARALLEL_ANGLE_DEG:
            continue

        # ロボット位置から前後25 cm以内に存在する線だけを採用する。
        top, bottom = sorted((y1, y2))
        if robot_y < top - lookahead_px or robot_y > bottom + lookahead_px:
            continue
        # 地図の側面には、車体真横に実測部分がある線だけを使う。
        # 前後のタイルの側壁を延長して、出入口を塞ぐ線として扱わない。
        side_span_px = 20.0 / mm_per_pixel
        if for_mapping and (top > robot_y - side_span_px or bottom < robot_y + side_span_px):
            continue

        # 線をロボット中心Yまで延長し、ロボット側面から壁までを求める。
        x_at_robot = x1 + (robot_y - y1) * dx / dy
        ahead_y = robot_y - guidance_ahead_px
        x_at_ahead = x1 + (ahead_y - y1) * dx / dy
        clearance = abs(x_at_robot - robot_x) * mm_per_pixel - ROBOT_RADIUS_MM
        if clearance < 0 or clearance > SIDE_MAX_DETECTION_CLEARANCE_MM:
            continue
        if x_at_robot < robot_x:
            ahead_clearance = (robot_x - x_at_ahead) * mm_per_pixel - ROBOT_RADIUS_MM
            left_candidates.append((clearance, ahead_clearance))
        elif x_at_robot > robot_x:
            ahead_clearance = (x_at_ahead - robot_x) * mm_per_pixel - ROBOT_RADIUS_MM
            right_candidates.append((clearance, ahead_clearance))

    # 同じ壁から複数線が出ても外れ値へ引かれにくい中央値を使う。
    left = float(np.median([value[0] for value in left_candidates])) if left_candidates else None
    right = float(np.median([value[0] for value in right_candidates])) if right_candidates else None
    left_ahead = float(np.median([value[1] for value in left_candidates])) if left_candidates else None
    right_ahead = float(np.median([value[1] for value in right_candidates])) if right_candidates else None
    return left, right, left_ahead, right_ahead


def wall_following_errors(
    left_clearance: Optional[float],
    right_clearance: Optional[float],
    left_ahead: Optional[float],
    right_ahead: Optional[float],
) -> tuple[float, float, str]:
    """壁との横距離誤差(mm)と平行角度誤差(deg)を別々に返す。"""
    # 距離目標に使うのは1タイル以内の側壁だけ。遠い壁へ寄せない。
    if left_clearance is not None and left_clearance > RUN_DISTANCE_MM:
        left_clearance = left_ahead = None
    if right_clearance is not None and right_clearance > RUN_DISTANCE_MM:
        right_clearance = right_ahead = None
    if left_clearance is not None and right_clearance is not None:
        distance_error = left_clearance - right_clearance
        mode = "TRACE CENTER"
    elif left_clearance is not None:
        distance_error = left_clearance - SIDE_TARGET_CLEARANCE_MM
        mode = "TRACE LEFT 10cm"
    elif right_clearance is not None:
        distance_error = SIDE_TARGET_CLEARANCE_MM - right_clearance
        mode = "TRACE RIGHT 10cm"
    else:
        return 0.0, 0.0, "OPEN"

    # 左壁は先で広がると正、右壁は先で狭まると正。
    # どちらも同じ旋回方向になる符号へ揃えてから中央値を使う。
    angle_candidates: list[float] = []
    if left_clearance is not None and left_ahead is not None:
        angle_candidates.append(math.degrees(math.atan2(
            left_ahead - left_clearance,
            SIDE_GUIDANCE_LOOKAHEAD_MM,
        )))
    if right_clearance is not None and right_ahead is not None:
        angle_candidates.append(math.degrees(math.atan2(
            right_clearance - right_ahead,
            SIDE_GUIDANCE_LOOKAHEAD_MM,
        )))
    angle_error = float(np.median(angle_candidates)) if angle_candidates else 0.0
    return distance_error, angle_error, mode


def running_wall_guidance(scan: Scan, left, right, left_ahead, right_ahead, *, wall_fit=None):
    """近壁は従来どおり。近壁なしでは最も近い片壁の角度だけを使う。"""
    if any(d is not None and d <= RUN_DISTANCE_MM for d in (left, right)):
        return wall_following_errors(left, right, left_ahead, right_ahead)
    _, detail = wall_fit if wall_fit is not None else measure_sidewall_parallel_unlimited(scan)
    sides = detail.get("sides", {})
    candidates = []
    for name in ("left", "right"):
        side = sides.get(name)
        if not isinstance(side, dict):
            continue
        clearance, angle = side.get("clearance_mm"), side.get("angle_deg")
        if (clearance is not None and angle is not None
                and math.isfinite(clearance) and clearance >= 0
                and math.isfinite(angle)):
            candidates.append((float(clearance), name, float(angle)))
    if not candidates:
        return 0.0, 0.0, "ANGLE ONLY: WALL UNCONFIRMED"
    # 左右角度の平均・距離差は使わない。距離は参照する片壁の選択だけに使う。
    # 全距離推定の延長切片が近くても、距離追従モードへ戻さない。
    clearance, name, angle = min(candidates, key=lambda value: value[0])
    # 生点のx=m*y+bと、既存の前方距離差から求める走行角度は符号が逆。
    return 0.0, -angle, f"ANGLE ONLY NEAREST {name.upper()} {clearance / 10:.1f}cm"


def process_and_render(
    scan: Scan,
    travelled_mm: float,
    command: str,
    render_images: bool = True,
) -> tuple[
    bytes,
    Optional[float],
    Optional[float],
    Optional[float],
    Optional[float],
    Optional[float],
    Optional[float],
]:
    """共通パイプラインを一度だけ処理し、判断と6画面表示へ共有する。"""
    result = pipeline_for_scan(scan)
    error = parallel_error_deg(result.lines)
    wall_clearance = front_wall_clearance_mm(result.lines)
    (
        left_clearance,
        right_clearance,
        left_ahead,
        right_ahead,
    ) = side_wall_clearances_mm(result.lines)
    if not render_images:
        return (b"", error, wall_clearance, left_clearance, right_clearance,
                left_ahead, right_ahead)
    wall_text = "---" if wall_clearance is None else f"{wall_clearance / 10:.1f} cm"
    error_text = "---" if error is None else f"{error:+.1f} deg"
    left_text = "---" if left_clearance is None else f"{left_clearance / 10:.1f}"
    right_text = "---" if right_clearance is None else f"{right_clearance / 10:.1f}"
    left_ahead_text = "---" if left_ahead is None else f"{left_ahead / 10:.1f}"
    right_ahead_text = "---" if right_ahead is None else f"{right_ahead / 10:.1f}"
    _, follow_angle, follow_mode = wall_following_errors(
        left_clearance,
        right_clearance,
        left_ahead,
        right_ahead,
    )
    dashboard = create_dashboard_from_result(
        result,
        annotations=[
            f"processed wall: {wall_text}",
            f"side now L/R: {left_text} / {right_text} cm",
            f"side +15cm L/R: {left_ahead_text} / {right_ahead_text} cm",
            f"wall trace: {follow_mode} {follow_angle:+.1f} deg",
            f"Hough line: {error_text}",
            f"travel: {travelled_mm / 10:.1f} cm",
            command,
        ],
    )
    ok, encoded = cv2.imencode(
        ".jpg",
        dashboard,
        [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY],
    )
    if not ok:
        raise RuntimeError("JPEGエンコードに失敗しました")
    return (
        encoded.tobytes(),
        error,
        wall_clearance,
        left_clearance,
        right_clearance,
        left_ahead,
        right_ahead,
    )


class ObservedWalls(dict):
    """LiDARの4辺と、独立した停止観測で確認した相対方向。"""
    def __init__(self, values: dict, confirmed_edges=(), clear_edges=()):
        super().__init__(values)
        self.confirmed_edges = frozenset(confirmed_edges)
        self.clear_edges = frozenset(clear_edges)


class WallObservationLog:
    """停止時の点群と判定をRAMに保持し、WebへのJSONL配信に使う。"""

    def __init__(self, angle_offset_deg: float, max_records: int = 2048):
        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.filename = f"wall_lidar_{stamp}-{time.time_ns()}.jsonl"
        self.angle_offset_deg = angle_offset_deg
        self.sequence = 0
        self.last_observation_seq: Optional[int] = None
        self._lines: deque[bytes] = deque(maxlen=max_records)
        self._lock = threading.Lock()

    def snapshot(self) -> tuple[tuple[bytes, ...], int]:
        with self._lock:
            return tuple(self._lines), self.sequence - len(self._lines)

    @staticmethod
    def _decisions(walls: dict) -> dict:
        return {
            "relative_walls": dict(walls),
            "confirmed_edges": sorted(getattr(walls, "confirmed_edges", ())),
            "clear_edges": sorted(getattr(walls, "clear_edges", ())),
        }

    def record(self, event: str, maze: TileMap,
               scans: dict[str, tuple[Scan, dict]], result: dict, **details) -> None:
        with maze.lock:
            pose = {
                "x": maze.x, "y": maze.y, "position_mm": list(maze.position_mm),
                "heading": maze.DIRECTIONS[maze.heading],
                "logical_angle_deg": maze.heading * 90,
                "estimated_body_angle_deg": maze.heading_angle_deg,
                "heading_status": maze.heading_status,
            }
            map_edges = {d: maze._existing_edge(maze.x, maze.y, d) for d in maze.DIRECTIONS}
            revision = maze.revision
        sequence = self.sequence + 1
        payload = {
            "schema_version": 1,
            "seq": sequence, "event": event, "epoch_seconds": time.time(),
            "program_version": PROGRAM_VERSION,
            "pose": pose, "map_revision": revision, "map_edges": map_edges,
            "tile_size_mm": RUN_DISTANCE_MM,
            "lidar_angle_offset_deg": self.angle_offset_deg,
            "point_columns": ["angle_deg", "distance_mm", "intensity"],
            "relative_directions": ["front", "right", "rear", "left"],
            "scans": {
                role: {
                    "timestamp_monotonic": scan.timestamp,
                    "points": np.where(np.isfinite(scan.points), scan.points, None).tolist(),
                    **self._decisions(walls),
                }
                for role, (scan, walls) in scans.items()
            },
            "result": self._decisions(result),
            **details,
        }
        try:
            line = json.dumps(payload, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
        except (TypeError, ValueError) as exc:
            print(f"[WALL LIDAR LOG] JSON化失敗: {exc}", flush=True)
            if event == "STOPPED_WALL_OBSERVATION":
                self.last_observation_seq = None
            return
        with self._lock:
            self._lines.append(line.encode("utf-8") + b"\n")
            self.sequence = sequence
            if event == "STOPPED_WALL_OBSERVATION":
                self.last_observation_seq = sequence


class TileMap:
    """座標はタイル単位。N=0,E=1,S=2,W=3で論理方位を管理する。"""

    DIRECTIONS = ("N", "E", "S", "W")
    STEPS = ((0, 1), (1, 0), (0, -1), (-1, 0))
    OPPOSITE = {"N": "S", "E": "W", "S": "N", "W": "E"}
    DELTAS = dict(zip(DIRECTIONS, STEPS))

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.revision = 0
        self.tiles: dict[tuple[int, int], dict] = {}
        self.pending_camera_colors: dict[tuple[int, int], list[str]] = {}
        self.blue_tiles: set[tuple[int, int]] = set()
        self.silver_tiles: set[tuple[int, int]] = set()
        self.checkpoints: dict[tuple[int, int], int] = {}
        self.black_center_reference: Optional[tuple[tuple[int, int], float, Scan]] = None
        self.retry_reference: dict[tuple[int, int], np.ndarray] = {}
        self.checkpoint_zones: dict[tuple[int, int], bool] = {}
        self.black_tiles: set[tuple[int, int]] = set()
        self.in_danger_zone = False
        self.visited: set[tuple[int, int]] = set()
        # 走行で通過した隣接タイルの接続を保持する。壁が再確認された接続は除く。
        self.confirmed_passages: set[frozenset[tuple[int, int]]] = set()
        self.x = self.y = self.heading = 0
        self.heading_angle_deg = 0.0
        self.path: Optional[Path] = None
        self.partial_mm = 0.0
        self.position_mm = [0.0, 0.0]
        self.last_motion_source = "START"
        self.heading_confirmation = None
        self.heading_status = "CONFIRMED"
        # 停止時のみ区間の移動を座標に反映する。走行中はマップを更新しない。
        self._segment_origin: Optional[tuple[float, float]] = None
        self._segment_entered_tiles: set[tuple[int, int]] = set()
        # GPIO27非常停止中〜Button1再開までは既存マップを完全に凍結。
        # チェックポイントへの位置復元だけは、停止中も明示的に保存できる。
        self._suspended = False

    def suspend_updates(self) -> None:
        """マップの内容を保持したまま更新を止め、未完了の走行区間を破棄。"""
        with self.lock:
            self._suspended = True
            self._segment_origin = None
            self._segment_entered_tiles.clear()

    def resume_updates(self) -> None:
        """Button1による新規走行を開始する際に限り更新を再許可。"""
        with self.lock:
            self._suspended = False

    def restore_checkpoint(self) -> bool:
        """復帰先を設定し、既知の地図で選んだ次の進路の方位を記録する。"""
        with self.lock:
            has_checkpoint = bool(self.checkpoints)
            checkpoint = next(reversed(self.checkpoints)) if has_checkpoint else (0, 0)
            self.x, self.y = checkpoint
            self.in_danger_zone = self.checkpoint_zones.get(checkpoint, False)
            self.position_mm = [self.x * RUN_DISTANCE_MM, self.y * RUN_DISTANCE_MM]
            self.partial_mm = 0.0
            self._segment_origin = None
            self._segment_entered_tiles.clear()
            self.heading = self.checkpoints.get(checkpoint, 0)
            plan = shortest_unvisited_plan(self)
            route = plan.path if plan is not None else shortest_return_path(self)
            reason = "UNVISITED" if plan is not None else "GOAL"
            if route is None or len(route) < 2:
                route = shortest_observation_path(self)
                reason = "REOBSERVE"
            next_tile = route[1] if route is not None and len(route) >= 2 else None
            if next_tile is not None:
                self.heading = heading_toward(checkpoint, next_tile)
            else:
                reason = "NO_ROUTE"
            self.heading_angle_deg = self.heading * 90.0
            self.last_motion_source = "CHECKPOINT_RETRY" if has_checkpoint else "START_RETRY"
            self.heading_status = "CHECKPOINT_RETRY"
            self.heading_confirmation = {"source": self.last_motion_source,
                                         "position": list(checkpoint),
                                         "direction": self.DIRECTIONS[self.heading], "reason": reason,
                                         "next_tile": list(next_tile) if next_tile is not None else None}
            self.save(checkpoint_restore=True)
            print(f"[CHECKPOINT] リトライ位置={checkpoint} 方位={self.DIRECTIONS[self.heading]} "
                  f"次のタイル={next_tile} ({reason})")
            return has_checkpoint

    @classmethod
    def _blank_tile(cls, x: int, y: int) -> dict:
        """新規タイル用の初期値。既存タイルの再観測には使わない。"""
        return {
            "x": x, "y": y, "A": 0, "B": 0, "C": 0, "D": 0,
            "E": 0, "W": 0, "S": 0, "N": 0,
            "known": {direction: False for direction in cls.DIRECTIONS},
            "visited": False,
        }

    def _tile(self, x: int, y: int) -> dict:
        tile = self.tiles.get((x, y))
        if tile is None:
            tile = self._blank_tile(x, y)
            for direction, (dx, dy) in self.DELTAS.items():
                neighbor = self.tiles.get((x + dx, y + dy))
                opposite = self.OPPOSITE[direction]
                if neighbor is not None and neighbor["known"].get(opposite, False):
                    tile[direction] = neighbor[opposite]
                    tile["known"][direction] = True
            self.tiles[(x, y)] = tile
        pending = self.pending_camera_colors.pop((x, y), None)
        if pending is not None:
            tile.setdefault("camera_colors", pending)
        return tile

    def _wall(self, x: int, y: int, direction: str, value: int) -> None:
        tile = self._tile(x, y)
        tile[direction] = value
        tile["known"][direction] = True
        dx, dy = self.DELTAS[direction]
        neighbor = self.tiles.get((x + dx, y + dy))
        if neighbor is not None:
            opposite = self.OPPOSITE[direction]
            neighbor[opposite] = value
            neighbor["known"][opposite] = True

    def _existing_edge(self, x: int, y: int, direction: str) -> Optional[int]:
        """現在のタイル・隣接タイル・実走行記録から既知の辺を参照する。"""
        tile = self.tiles.get((x, y))
        if tile is not None and tile["known"].get(direction, False):
            return int(tile[direction])
        dx, dy = self.DELTAS[direction]
        other = (x + dx, y + dy)
        neighbor = self.tiles.get(other)
        opposite = self.OPPOSITE[direction]
        if neighbor is not None and neighbor["known"].get(opposite, False):
            return int(neighbor[opposite])
        if frozenset(((x, y), other)) in self.confirmed_passages:
            return 0
        return None

    def _replace_tile(self, x: int, y: int, absolute_walls: dict[str, Optional[int]],
                      attributes: Optional[dict] = None) -> None:
        """従来名を維持した非破壊マージ。新規辺のみ記録し、既知辺・属性を消さない。"""
        tile = self._tile(x, y)
        if attributes is not None:
            for key in ("A", "B", "C", "D"):
                if key in attributes:
                    tile[key] = int(attributes[key])
        if (x, y) in self.silver_tiles and (x, y) not in self.blue_tiles:
            tile["A"] = 2
            tile["silver_tile"] = True
        if (x, y) in self.blue_tiles:
            tile["A"] = 3
            tile["blue_tile"] = True
        for direction in self.DIRECTIONS:
            existing = self._existing_edge(x, y, direction)
            observed = absolute_walls.get(direction)
            if existing is not None:
                # LiDARが瞬間的に異なる値を返しても以前のマップを変えない。
                # 反対側だけ既知だった場合は既存の値を現在のタイルにも引き継ぐ。
                if not tile["known"].get(direction, False):
                    self._wall(x, y, direction, existing)
                elif observed in (0, 1) and int(observed) != existing:
                    print(f"[MAP PRESERVE] ({x},{y}) {direction}: "
                          f"map={existing} lidar={observed} (通常観測では上書き禁止)")
                continue
            if observed in (0, 1):
                self._wall(x, y, direction, int(observed))
                print(f"[MAP NEW WALL] ({x},{y}) {direction}={int(observed)}")
        tile["visited"] = bool((x, y) in self.visited or (x, y) == (self.x, self.y))

    def refresh_wall_observation(self, relative_walls: dict) -> None:
        """停止再観測で未知辺と、独立観測で確認した壁を記録する。"""
        with self.lock:
            if self._suspended or (self.x, self.y) not in self.visited:
                return
            self.sync_live_lidar_walls(relative_walls)

    def mark_blue_tile(self, x: int, y: int, event_id: Optional[str] = None) -> None:
        """青タイル確定時にタイル属性A=3（青）とblue_tileフラグを保存する。"""
        with self.lock:
            if self._suspended or (x, y) in self.black_tiles:
                return
            self.blue_tiles.add((x, y))
            self.silver_tiles.discard((x, y))
            self.checkpoints.pop((x, y), None)
            self.checkpoint_zones.pop((x, y), None)
            tile = self._tile(x, y)
            tile["A"] = 3
            tile["blue_tile"] = True
            tile.pop("silver_tile", None)
            if event_id is not None:
                tile["blue_event_id"] = event_id
            tile["camera_colors"] = ["blue"]
            self.save()

    def mark_silver_tile(self, x: int, y: int) -> None:
        """銀と確認した到達済みタイルをチェックポイントとして保存。"""
        with self.lock:
            if not self._suspended and self._record_silver_checkpoint((x, y)):
                self.save()

    def _record_silver_checkpoint(self, coords: tuple[int, int]) -> bool:
        if coords not in self.visited or coords in self.blue_tiles or coords in self.black_tiles:
            return False
        tile = self._tile(*coords)
        if tile.get("A") == 3 or tile.get("blue_tile"):
            return False
        self.silver_tiles.add(coords)
        tile["A"] = 2
        tile["silver_tile"] = True
        tile["camera_colors"] = ["silver"]
        # 再訪も最後のチェックポイントとする。辞書の挿入順を更新する。
        self.checkpoints.pop(coords, None)
        self.checkpoints[coords] = self.heading
        self.checkpoint_zones[coords] = self.in_danger_zone
        log_tile_event("CHECKPOINT", f"銀タイルを記録: {coords}")
        return True

    def record_black_tile(self, coords: tuple[int, int], *,
                          returned_position_mm: Optional[tuple[float, float]] = None) -> None:
        """黒を進入禁止にし、後退完了時だけ区間の出発座標を復元する。"""
        with self.lock:
            if self._suspended or coords == (self.x, self.y):
                return
            self._segment_origin = None
            self._segment_entered_tiles.clear()
            self.black_tiles.add(coords)
            self.visited.discard(coords)
            self.blue_tiles.discard(coords)
            self.silver_tiles.discard(coords)
            self.checkpoints.pop(coords, None)
            self.checkpoint_zones.pop(coords, None)
            self.confirmed_passages = {edge for edge in self.confirmed_passages if coords not in edge}
            tile = self._tile(*coords)
            for field in ("silver_tile", "blue_tile", "blue_event_id"):
                tile.pop(field, None)
            tile.update(A=0, visited=False, camera_colors=["black"], black_tile=True)
            if returned_position_mm is not None:
                self.position_mm[:] = returned_position_mm
                dx, dy = self.STEPS[self.heading]
                self.partial_mm = ((returned_position_mm[0] - self.x * RUN_DISTANCE_MM) * dx
                                   + (returned_position_mm[1] - self.y * RUN_DISTANCE_MM) * dy)
                self.last_motion_source = "BLACK_RETREAT_ENCODER"
            self.save()
            log_tile_event("BLACK", f"進入禁止タイルを記録: {coords}")

    def _record_arrival_color(self, coords: tuple[int, int], colors: tuple[str, ...],
                              entered: bool) -> None:
        tile = self._tile(*coords)
        previous = tile.get("camera_colors", ())
        if "red" in colors or (not colors and "red" in previous):
            if entered or "red" not in previous:
                self.in_danger_zone = not self.in_danger_zone
                log_tile_event("DANGER ZONE", f"{coords} {'ENTER' if self.in_danger_zone else 'EXIT'}")
            self.silver_tiles.discard(coords)
            self.blue_tiles.discard(coords)
            self.checkpoints.pop(coords, None)
            self.checkpoint_zones.pop(coords, None)
            for field in ("silver_tile", "blue_tile", "blue_event_id"):
                tile.pop(field, None)
            tile.update(A=0, camera_colors=["red"])
        elif "silver" in colors:
            self._record_silver_checkpoint(coords)
        elif self.in_danger_zone and not previous and tile["A"] == 0:
            tile["camera_colors"] = ["danger"]

    def set_wall_from_lidar(self, x: int, y: int, direction: str, value: int) -> bool:
        """通常のLiDAR観測では未確認辺だけを設定する。既知辺は変更禁止。"""
        if direction not in self.DIRECTIONS or value not in (0, 1):
            return False
        with self.lock:
            if self._suspended or self._existing_edge(x, y, direction) is not None:
                return False
            self._wall(x, y, direction, int(value))
            self.save()
            print(f"[MAP NEW WALL] ({x},{y}) {direction}={int(value)}")
            return True

    def sync_live_lidar_walls(self, relative_walls: dict, *, persist: bool = True) -> bool:
        """新しい辺を記録し、観測が十分な場合だけ既存の辺を訂正する。"""
        with self.lock:
            if self._suspended:
                return False
            changed = False
            for relative, value in relative_walls.items():
                if not self._can_record_wall(relative_walls, relative, value):
                    continue
                direction = self.DIRECTIONS[(self.heading + relative) % 4]
                previous = self._existing_edge(self.x, self.y, direction)
                if previous == value:
                    continue
                if previous == 0 and relative not in getattr(relative_walls, "confirmed_edges", ()):
                    continue
                if previous == 1 and relative not in getattr(relative_walls, "clear_edges", ()):
                    continue
                self._wall(self.x, self.y, direction, int(value))
                if value == 1:
                    self._remove_passage(direction)
                print(f"[MAP EDGE] ({self.x},{self.y}) {direction}: {previous} -> {value}")
                changed = True
            if changed and persist:
                self.save()
            return changed

    @staticmethod
    def _can_record_wall(observed: dict, relative: int, value: Optional[int]) -> bool:
        if relative not in (0, 1, 2, 3) or value not in (0, 1):
            return False
        if isinstance(observed, ObservedWalls):
            return relative in observed.confirmed_edges
        return relative not in (1, 3) or value == 0

    def _remove_passage(self, direction: str) -> None:
        dx, dy = self.DELTAS[direction]
        self.confirmed_passages.discard(frozenset(
            ((self.x, self.y), (self.x + dx, self.y + dy))))

    def reconcile_verified_walls(self, observed: ObservedWalls, latest: dict) -> bool:
        """新しいスキャンが矛盾しない辺だけ、停止観測の結果を保存する。"""
        with self.lock:
            if (self.x, self.y) not in self.visited:
                return False
            agreed = {d for d in observed.confirmed_edges
                      if latest.get(d) == observed[d] or (observed[d] == 1 and latest.get(d) is None)}
            clear = agreed & observed.clear_edges & getattr(latest, "clear_edges", frozenset())
            return self.sync_live_lidar_walls(
                ObservedWalls({d: observed[d] for d in agreed}, agreed, clear))

    def mapping(self, x, y, A, B, C, D, E, W, S, N) -> None:
        values = (x, y, A, B, C, D, E, W, S, N)
        if any(not isinstance(v, int) for v in values):
            raise ValueError("mappingの各引数は整数にしてください")
        if A not in range(4) or B not in range(3) or C not in range(3):
            raise ValueError("A=0..3, B=0..2, C=0..2にしてください")
        if any(v not in (0, 1) for v in (D, E, W, S, N)):
            raise ValueError("D,E,W,S,Nは0か1にしてください")
        with self.lock:
            if self._suspended:
                return
            self._replace_tile(x, y, {"E": E, "W": W, "S": S, "N": N},
                               {"A": A, "B": B, "C": C, "D": D})
            self.save()

    def begin_forward_segment(self) -> None:
        """新しい前進区間の起点を確定する（速度・停止の制御は変更しない）。"""
        with self.lock:
            if self._suspended:
                return
            self._segment_origin = tuple(self.position_mm)
            self._segment_entered_tiles.clear()

    def _forward_position(self, displacement_mm: float) -> tuple[float, float]:
        origin = self._segment_origin or self.position_mm
        dx, dy = self.STEPS[self.heading]
        return origin[0] + dx * displacement_mm, origin[1] + dy * displacement_mm

    def _set_forward_pose(self, displacement_mm: float, motion_source: str) -> None:
        """区間起点からの絶対移動量で位置を再計算し、二重加算を防ぐ。"""
        dx, dy = self.STEPS[self.heading]
        target_x, target_y = self._forward_position(displacement_mm)
        desired_x = math.floor(target_x / RUN_DISTANCE_MM + 0.5)
        desired_y = math.floor(target_y / RUN_DISTANCE_MM + 0.5)
        direction = self.DIRECTIONS[self.heading]
        # 停止時に16cmの境界を越えていたら次タイルへ移る。
        # 5cmは「停止時の更新許可距離」であり、タイルサイズは32cmのまま。
        while (self.x, self.y) != (desired_x, desired_y):
            remaining = (desired_x - self.x) * dx + (desired_y - self.y) * dy
            old_x, old_y = self.x, self.y
            if remaining > 0:
                self.x += dx
                self.y += dy
                self._segment_entered_tiles.add((self.x, self.y))
                self._tile(self.x, self.y)
                if self._existing_edge(old_x, old_y, direction) == 1:
                    # エンコーダによる境界通過推定のみで既存の壁を破壊しない。
                    print(f"[MAP POSE CONFLICT] {old_x},{old_y} {direction}: "
                          "既存壁あり。走行距離だけでは開放へ訂正しない")
                else:
                    self._wall(old_x, old_y, direction, 0)  # 既知の壁なし/新規の通過のみ
            elif remaining < 0:
                # 停止後のLiDAR補正で境界の手前と分かった場合、
                # 走行中の暫定タイルから現在地を戻す。
                self._segment_entered_tiles.discard((old_x, old_y))
                self.x -= dx
                self.y -= dy
            else:
                break
        self.position_mm = [target_x, target_y]
        self.last_motion_source = motion_source
        self.partial_mm = (
            (target_x - self.x * RUN_DISTANCE_MM) * dx
            + (target_y - self.y * RUN_DISTANCE_MM) * dy
        )

    def _replace_current_observation(self, relative_walls: dict) -> None:
        absolute_walls: dict[str, Optional[int]] = {
            direction: None for direction in self.DIRECTIONS
        }
        for relative, value in relative_walls.items():
            if not self._can_record_wall(relative_walls, relative, value):
                continue
            direction = self.DIRECTIONS[(self.heading + relative) % 4]
            absolute_walls[direction] = int(value)
        if (self.x, self.y) in self._segment_entered_tiles:
            # 新しいタイルへ実際に通過した入口は開放として記録する。
            rear = self.DIRECTIONS[(self.heading + 2) % 4]
            if absolute_walls.get(rear) is None:
                absolute_walls[rear] = 0
        self.visited.add((self.x, self.y))
        self._replace_tile(self.x, self.y, absolute_walls)
        self._record_confirmed_walls(relative_walls, persist=False)

    def _record_confirmed_walls(self, observed: dict, *, persist: bool = True) -> bool:
        confirmed = getattr(observed, "confirmed_edges", ())
        walls = ObservedWalls({d: 1 for d in confirmed if observed.get(d) == 1}, confirmed)
        return self.sync_live_lidar_walls(walls, persist=persist)

    def finish_forward(self, distance_mm: float, relative_walls: dict,
                       lidar_distance_mm: Optional[float] = None,
                       camera_colors: tuple[str, ...] = (), *,
                       expected_target: Optional[tuple[int, int]] = None,
                       require_target: bool = False) -> bool:
        with self.lock:
            if self._suspended:
                return False
            # 停止後だけ呼ばれる。初期位置の観測は0mmでも一度作成する。
            # 5cm未満では座標を維持し、独立観測で一致した壁だけを反映する。
            initial_zero_observation = not self.tiles and distance_mm == 0.0
            if distance_mm < MAP_MIN_ADVANCE_MM and not initial_zero_observation:
                if require_target:
                    return False
                self._record_confirmed_walls(relative_walls)
                if "silver" in camera_colors and self._record_silver_checkpoint((self.x, self.y)):
                    self.save()
                self._segment_origin = None
                self._segment_entered_tiles.clear()
                return True
            use_lidar = lidar_distance_mm is not None
            if (use_lidar and not ENABLE_EXPERIMENTAL_BUMP_RECOVERY
                    and (not math.isfinite(lidar_distance_mm)
                         or abs(lidar_distance_mm - distance_mm) > 80.0)):
                print(f"[MAP ODOMETRY] 大きすぎる補正を棄却: encoder={distance_mm:.1f}, "
                      f"lidar={lidar_distance_mm}。エンコーダーで座標更新")
                use_lidar = False
            displacement = lidar_distance_mm if use_lidar else distance_mm
            origin_tile = (self.x, self.y)
            if expected_target is not None:
                projected = tuple(math.floor(v / RUN_DISTANCE_MM + 0.5)
                                  for v in self._forward_position(displacement))
                if projected not in (origin_tile, expected_target) or (require_target and projected != expected_target):
                    print(f"[MAP POSE CONFLICT] origin={origin_tile}, measured={projected}, "
                          f"expected={expected_target}, distance={displacement:.1f}mm")
                    return False
            self._set_forward_pose(displacement,
                                   "LIDAR" if use_lidar else "ENCODER")
            destination_tile = (self.x, self.y)
            if destination_tile != origin_tile:
                # 停止時にのみ、推定したタイル境界の通過を記録する。
                # 方位・座標に基づいて各辺を1つずつ追加し、
                # Uターン帰路などでセンサーの壁検出が欠けてもBFSを維持する。
                dx, dy = self.STEPS[self.heading]
                cursor = origin_tile
                while cursor != destination_tile:
                    neighbor = (cursor[0] + dx, cursor[1] + dy)
                    # 座標推定が食い違ったときは推測で通行可能を作らない。
                    if ((destination_tile[0] - neighbor[0]) * dx
                            + (destination_tile[1] - neighbor[1]) * dy) < 0:
                        break
                    passage = frozenset((cursor, neighbor))
                    direction = self.DIRECTIONS[self.heading]
                    if self._existing_edge(cursor[0], cursor[1], direction) == 1:
                        print(f"[MAP PASSAGE PROTECTED] {cursor} -> {neighbor}: "
                              "保存済みの壁ありをエンコーダ推定だけで訂正しない")
                        cursor = neighbor
                        continue
                    if passage not in self.confirmed_passages:
                        print(f"[NAV MAP] 実走行の接続を記録: {cursor} <-> {neighbor}")
                    self.confirmed_passages.add(passage)
                    cursor = neighbor
            self._replace_current_observation(relative_walls)
            entered = destination_tile != origin_tile
            if entered or initial_zero_observation or camera_colors == ("silver",):
                self._record_arrival_color(destination_tile, camera_colors, entered=entered)
            self._segment_origin = None
            self._segment_entered_tiles.clear()
            self.save()
            print(f"MAP STOP: ({self.x},{self.y}) heading={self.DIRECTIONS[self.heading]} "
                  f"travelled={distance_mm / 10:.1f} cm "
                   f"partial={self.partial_mm:.1f} mm (preserve known map)")
            return True

    def turn(self, direction: str, angle_deg: int, measured_deg: Optional[float] = None, *,
             verified_residual: Optional[float] = None) -> None:
        if direction not in ("LEFT", "RIGHT") or angle_deg not in (90, 180):
            raise ValueError("旋回はLEFT/RIGHT、90/180度を指定してください")
        with self.lock:
            if self._suspended:
                return
            target = angle_deg if direction == "LEFT" else -angle_deg
            # 地図の方位は旋回指令で更新。実機トリムやLiDAR誤差では変更しない。
            signed_quarters = angle_deg // 90 * (1 if direction == "LEFT" else -1)
            self.heading = (self.heading - signed_quarters) % 4
            self.heading_angle_deg = (self.heading_angle_deg - target) % 360.0
            self.heading_confirmation = {"target_deg": target, "lidar_deg": measured_deg,
                                         "recorded_turn_deg": signed_quarters * 90,
                                         "source": "COMMAND"}
            self.heading_status = "COMMAND_BASED"
            if verified_residual is not None:
                self.heading_status = "HOUGH_VERIFIED"
                self.heading_confirmation.update(source="UTURN_HOUGH_VERIFIED",
                                                 residual_deg=verified_residual)
            self.save()

    def begin_turn(self) -> None:
        with self.lock:
            if self._suspended:
                return
            self.heading_status = "UNCONFIRMED"
            self.save()


    def correct_forward_angle(self, previous_angle_deg: float,
                              measured_deg: Optional[float]) -> None:
        with self.lock:
            if self._suspended:
                return
            if measured_deg is None:
                print("MAP ANGLE: 前進後の角度未確定、直前の方位を維持")
                return
            self.heading_angle_deg = (previous_angle_deg - measured_deg) % 360.0
            self.heading_confirmation = {
                "target_deg": 0.0, "lidar_deg": measured_deg,
                "recorded_turn_deg": 0, "source": "LIDAR_FORWARD",
            }
            self.save()
            print(f"MAP ANGLE: forward delta={measured_deg:+.1f}, "
                  f"heading={self.heading_angle_deg:.1f} deg")

    def snapshot(self) -> dict:
        with self.lock:
            return json.loads(json.dumps({
                "program_version": PROGRAM_VERSION,
                "revision": self.revision,
                "pose": {"x": self.x, "y": self.y,
                         "heading": self.DIRECTIONS[self.heading],
                         "heading_status": self.heading_status,
                         "angle_deg": self.heading * 90,
                         "logical_angle_deg": self.heading * 90,
                         "estimated_body_angle_deg": self.heading_angle_deg,
                         "partial_mm": self.partial_mm},
                "position_mm": self.position_mm,
                "last_motion_source": self.last_motion_source,
                "heading_confirmation": self.heading_confirmation,
                "tile_size_mm": RUN_DISTANCE_MM,
                "tiles": list(self.tiles.values()),
                "pending_camera_colors": [
                    {"x": x, "y": y, "camera_colors": colors}
                    for (x, y), colors in self.pending_camera_colors.items()
                ],
                "black_tiles": [list(coords) for coords in sorted(self.black_tiles)],
                "in_danger_zone": self.in_danger_zone,
                "blue_tiles": [[x, y] for (x, y) in sorted(self.blue_tiles)],
                "silver_tiles": [[x, y] for (x, y) in sorted(self.silver_tiles)],
                "last_checkpoint": list(next(reversed(self.checkpoints))) if self.checkpoints else None,
                "visited_count": len(self.visited),
                "confirmed_passages": [
                    [list(p) for p in sorted(edge)]
                    for edge in sorted(self.confirmed_passages, key=lambda e: sorted(e))
                ],
            }))

    def save(self, *, checkpoint_restore: bool = False) -> None:
        if self._suspended and not checkpoint_restore:
            return
        self.revision += 1
        if self.path is not None:
            payload = self.snapshot()
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix(self.path.suffix + ".tmp")
            temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(temporary, self.path)


tile_map = TileMap()
_ACTIVE_RUN_LOGGER = None


def _log_active_event(event: str, **kwargs) -> None:
    logger_obj = _ACTIVE_RUN_LOGGER
    if logger_obj is not None:
        logger_obj.log(event, **kwargs)


def mapping(x, y, A, B, C, D, E, W, S, N) -> None:
    """指定タイルの属性と東西南北の壁を保存する公開関数。"""
    tile_map.mapping(x, y, A, B, C, D, E, W, S, N)


def raw_corridor_is_clear(scan: Scan, bearing_deg: float,
                          distance_mm: float = RUN_DISTANCE_MM / 2.0 + TILE_WALL_MARGIN_MM) -> bool:
    """生LiDARの複数実測点で、現在タイル境界を越える空間を確認。

    Hough直線がないことだけでは「通れる」と判定しない。十分に遠い実測点を
    複数確認し、同じ扇形に近距離の実測点が存在しないときだけTrue。
    走行許可の代わりではなくfrontier計画時の追加根拠に使う。
    """
    points = scan.points
    if len(points) < 3:
        return False
    angle_diff = (points[:, 0] - bearing_deg + 180.0) % 360.0 - 180.0
    valid = (np.isfinite(points[:, 1]) & (points[:, 1] > 0)
             & (np.abs(angle_diff) <= 12.0))
    distances = points[valid, 1]
    bearings = angle_diff[valid]
    if len(distances) < 3:
        return False
    # 片側の遠距離点だけで真正面が空いていると誤判定しない。
    if not (np.any(bearings <= -3.0) and np.any(bearings >= 3.0)
            and np.any(np.abs(bearings) <= 4.0)):
        return False
    if np.any(distances < distance_mm):
        return False
    return int(np.count_nonzero(distances >= distance_mm)) >= 3


def raw_corridor_has_obstacle(scan: Scan, bearing_deg: float,
                              distance_mm: float = RUN_DISTANCE_MM + ROBOT_RADIUS_MM + 55.0) -> bool:
    """既存の±12度扇形の近距離点が複数ある場合だけ追加の拒否根拠にする。

    中心付近の柱反射や単発ノイズで全方向を塞がないよう、扇形を広げず
    3点以上を必要とする。斜めの壁は別途処理後Houghの壁判定で拒否する。
    """
    points = scan.points
    if not len(points):
        return False
    delta = (points[:, 0] - bearing_deg + 180.0) % 360.0 - 180.0
    distance = points[:, 1]
    valid = np.isfinite(distance) & np.isfinite(delta) & (distance > 0)
    return int(np.count_nonzero(valid & (distance < distance_mm)
                                & (np.abs(delta) <= 12.0))) >= 3


def navigation_directions(scan: Scan, m: TileMap,
                          walls: Optional[dict] = None) -> tuple[set[int], set[int]]:
    """最新のHough壁・進路の複数近距離点を優先し、開放と障害方向を分離する。"""
    opened: set[int] = set()
    blocked: set[int] = set()
    if walls is None:
        walls = classify_scan_walls(scan)
    with m.lock:
        heading = m.heading
        x, y = m.x, m.y
        blocked_tiles = m.black_tiles.copy()
    for relative in (0, 3, 1, 2):  # 前・左・右・後ろ
        bearing = float(relative * 90)
        absolute = (heading + relative) % 4
        dx, dy = m.STEPS[absolute]
        if ((x + dx, y + dy) in blocked_tiles or walls.get(relative) == 1
                or raw_corridor_has_obstacle(scan, bearing,
                                             ROBOT_RADIUS_MM + STOP_COMMAND_CLEARANCE_MM)):
            blocked.add(absolute)
        elif walls.get(relative) == 0 or raw_corridor_is_clear(scan, bearing):
            opened.add(absolute)
    return opened, blocked


def live_open_directions(scan: Scan, m: TileMap) -> set[int]:
    """マップを変更せず、障害方向を除いた現在位置の開放方角を返す。"""
    return navigation_directions(scan, m)[0]


def _clamped_tile_offset_mm(m: TileMap, relative: int) -> float:
    """現在タイル中心からの推定ずれ(mm)。極端なドリフトで壁判定が壊れないよう制限する。"""
    with m.lock:
        dx, dy = m.STEPS[(m.heading + relative) % 4]
        offset = ((m.position_mm[0] - m.x * RUN_DISTANCE_MM) * dx
                  + (m.position_mm[1] - m.y * RUN_DISTANCE_MM) * dy)
    return max(-55.0, min(55.0, float(offset)))


def tile_boundary_clearance_mm(m: TileMap, relative: int) -> float:
    """車体端から現タイル境界まで。方位と中心からのずれを反映する。"""
    offset = _clamped_tile_offset_mm(m, relative)
    return max(0.0, RUN_DISTANCE_MM / 2.0 - offset - ROBOT_RADIUS_MM) + TILE_WALL_MARGIN_MM


def classify_scan_walls(scan: Scan, front_stop: bool = False, *,
                        retry_at_center: bool = False) -> ObservedWalls:
    """タイル境界の実測と、境界を横切った開放の実測を区別する。"""
    with tile_map.lock:
        heading = tile_map.heading
        angle_error = (tile_map.heading_angle_deg - heading * 90.0 + 180.0) % 360.0 - 180.0
        off_x = tile_map.position_mm[0] - tile_map.x * RUN_DISTANCE_MM
        off_y = tile_map.position_mm[1] - tile_map.y * RUN_DISTANCE_MM
        turning = tile_map.heading_status == "UNCONFIRMED"
    if retry_at_center:
        heading, angle_error, off_x, off_y, turning = 0, 0.0, 0.0, 0.0, False
    walls = dict.fromkeys(range(4))
    if turning or not math.isfinite(angle_error) or abs(angle_error) > 20.0:
        return ObservedWalls(walls)

    polar = scan.points
    valid = np.isfinite(polar[:, 0]) & np.isfinite(polar[:, 1]) & (polar[:, 1] > ROBOT_RADIUS_MM)
    if polar.shape[1] >= 3:
        # 壁と無関係に車体の対角に繰り返し映る近距離・低強度点だけを除く。
        diagonal = np.abs(polar[:, 0] % 90.0 - 45.0) <= 23.0
        self_reflection = (diagonal & (polar[:, 1] <= MAP_NEAR_DIAGONAL_REFLECTION_MM)
                           & (polar[:, 2] <= MAP_NEAR_DIAGONAL_REFLECTION_INTENSITY))
        valid &= ~self_reflection
    x, y = polar_to_xy(polar[valid]).T
    theta = math.radians(angle_error)
    cos_theta, sin_theta = math.cos(theta), math.sin(theta)
    x, y = x * cos_theta + y * sin_theta, y * cos_theta - x * sin_theta
    right_x, right_y = tile_map.STEPS[(heading + 1) % 4]
    forward_x, forward_y = tile_map.STEPS[heading]
    offset_right = off_x * right_x + off_y * right_y
    offset_forward = off_x * forward_x + off_y * forward_y
    clear_edges = set()
    for direction, (normal, tangent, normal_offset, tangent_offset) in enumerate((
        (y, x, offset_forward, offset_right), (x, y, offset_right, offset_forward),
        (-y, x, -offset_forward, offset_right), (-x, y, -offset_right, offset_forward),
    )):
        boundary = RUN_DISTANCE_MM / 2.0 - normal_offset
        if not 55.0 <= boundary <= RUN_DISTANCE_MM:
            continue
        along_edge = tangent + tangent_offset
        tolerance = MAP_WALL_DEPTH_TOLERANCE_MM
        near_edge = ((np.abs(normal - boundary) <= tolerance)
                     & (np.abs(along_edge) <= RUN_DISTANCE_MM / 2.0 - 25.0))
        depth, span = normal[near_edge], along_edge[near_edge]
        if len(depth) >= 5:
            for start in np.arange(boundary - tolerance, boundary + tolerance, 12.0):
                band = (depth >= start) & (depth <= start + 22.0)
                across = np.sort(span[band])
                # 離れた角の点群は別々に扱い、中央を横切る連続した区間だけを壁にする。
                segments = np.split(across, np.flatnonzero(np.diff(across) > MAP_WALL_MAX_POINT_GAP_MM) + 1)
                if any(len(part) >= 5 and part[0] <= -20.0 and part[-1] >= 20.0
                       and part[-1] - part[0] >= 80.0 for part in segments):
                    walls[direction] = 1
                    break
        if walls[direction] == 1:
            continue

        ahead = normal > 0
        distance = normal[ahead]
        crossing = tangent[ahead] * boundary / distance + tangent_offset
        past_boundary = distance >= boundary + 65.0
        central_hits = (np.abs(crossing) <= MAP_OPEN_CENTER_HALF_WIDTH_MM) & ~past_boundary
        near_count = np.count_nonzero(central_hits)
        if near_count >= 3:
            continue
        if near_count == 2 and polar.shape[1] >= 3:
            reflectivity = polar[valid, 2][ahead][central_hits]
            if np.all(reflectivity > MAP_NEAR_DIAGONAL_REFLECTION_INTENSITY):
                continue
        across = crossing[(np.abs(crossing) <= 90.0) & past_boundary]
        if (len(across) >= 5 and np.any(across <= -35.0) and np.any(across >= 35.0)
                and np.count_nonzero(np.abs(across) <= 22.0) >= 2):
            walls[direction] = 0
            clear_edges.add(direction)
    return ObservedWalls(walls, clear_edges=clear_edges)


def retry_scan_profile(scan: Scan, map_yaw_deg: float = 0.0) -> np.ndarray:
    """地図方位に換算した距離を2度刻みで記録する。"""
    bearing, distance = scan.points[:, :2].T
    valid = (np.isfinite(bearing) & np.isfinite(distance)
             & (distance >= 115.0) & (distance <= 1600.0))
    bins = np.rint((bearing[valid] + map_yaw_deg) / 2.0).astype(int) % 180
    distance = distance[valid]
    profile = np.full(180, np.nan)
    for index in np.unique(bins):
        profile[index] = np.median(distance[bins == index])
    return profile


def remember_retry_scan(scan: Scan) -> None:
    with tile_map.lock:
        tile = (tile_map.x, tile_map.y)
        if tile != (0, 0) and tile not in tile_map.checkpoints:
            return
        if tile_map.heading_status == "UNCONFIRMED":
            return
        offset = math.dist(tile_map.position_mm, [coordinate * RUN_DISTANCE_MM for coordinate in tile])
        if offset <= 60.0:
            tile_map.retry_reference[tile] = retry_scan_profile(scan, tile_map.heading_angle_deg)


def retry_profile_heading(reference: np.ndarray, scan: Scan) -> Optional[float]:
    """一致点が十分で、別の方位でも同じ形に見える場合を除いて採用する。"""
    current = retry_scan_profile(scan)
    angles = np.arange(180)
    shifted = current[(angles[None, :] - angles[:, None]) % 180]
    error = np.abs(shifted - reference)
    scores = np.nansum(1.0 - np.minimum(error / 90.0, 1.0), axis=1)
    scores /= max(np.count_nonzero(np.isfinite(reference)), np.count_nonzero(np.isfinite(current)), 1)
    best = int(np.argmax(scores))
    alternatives = np.abs((angles - best + 90) % 180 - 90) >= 8
    inliers = np.flatnonzero(error[best] <= 45.0)
    if (len(inliers) < 30 or len(np.unique(inliers // 45)) < 2 or scores[best] < 0.45
            or scores[best] - np.max(scores[alternatives]) < 0.045):
        return None
    return float(best * 2)


def retry_heading_from_scans(first: Scan, second: Scan) -> Optional[float]:
    with tile_map.lock:
        tile = (tile_map.x, tile_map.y)
        reference = tile_map.retry_reference.get(tile)
        known = [tile_map._existing_edge(*tile, direction) for direction in tile_map.DIRECTIONS]
    if reference is not None:
        first_yaw = retry_profile_heading(reference, first)
        second_yaw = retry_profile_heading(reference, second)
        if first_yaw is not None and second_yaw is not None:
            difference = (second_yaw - first_yaw + 180.0) % 360.0 - 180.0
            if abs(difference) <= 6.0:
                return (first_yaw + difference / 2.0) % 360.0

    # 参照がなくても四辺の実測と地図が一意に一致する場合がある。
    a = classify_scan_walls(first, retry_at_center=True)
    b = classify_scan_walls(second, retry_at_center=True)
    if any(a[d] not in (0, 1) or a[d] != b[d] for d in range(4)):
        return None
    matches = [heading for heading in range(4) if all(
        value is None or value == a[(direction - heading) % 4]
        for direction, value in enumerate(known))]
    if len(matches) != 1:
        return None
    angles = [measure_sidewall_parallel_unlimited(scan)[0] for scan in (first, second)]
    if any(angle is None or not math.isfinite(angle) or abs(angle) > 5.0 for angle in angles):
        return None
    return float(matches[0] * 90)


def measure_retry_pose(lidar: MS200, view, stopping: threading.Event,
                       motors=None) -> tuple[Optional[float], Optional[Scan]]:
    interval = POINT_LIFETIME_SECONDS + 0.05
    wait_after_turn(lidar, view, stopping, remaining_stop_settle(motors, interval))
    if stopping.is_set():
        return None, None
    first = lidar.snapshot()
    check_lidar(lidar, first)
    wait_after_turn(lidar, view, stopping, interval)
    if stopping.is_set():
        return None, None
    second = lidar.snapshot()
    check_lidar(lidar, second)
    if second.timestamp - first.timestamp < POINT_LIFETIME_SECONDS:
        return None, None
    return retry_heading_from_scans(first, second), second


def orient_retry(motors, lidar: MS200, view, stopping: threading.Event,
                 args: argparse.Namespace, yaw: float, scan: Scan) -> Optional[float]:
    """置き直した位置で旋回し、回転後の方位を再測定する。"""
    target_yaw = tile_map.heading * 90.0
    for attempt in range(4):
        if stopping.is_set():
            return None
        rotation = (yaw - target_yaw + 180.0) % 360.0 - 180.0  # 左回りが正
        if abs(rotation) <= 6.0:
            return yaw
        distance = scan.points[:, 1]
        close = (distance > 0.0) & (distance <= RETRY_ROTATION_CLEARANCE_MM)
        if attempt == 3 or np.count_nonzero(close) >= 3:
            return None
        view.set_turn_message(f"リトライ: {tile_map.DIRECTIONS[tile_map.heading]} へ旋回")
        scale = args.turn_180_scale if abs(rotation) >= 135.0 else args.turn_90_scale
        if correct_once_by_encoder(
                motors, lidar, stopping, -rotation, min(ALIGNMENT_POWER, args.turn_power),
                args.turn_90_counts * scale, args.turn_timeout_seconds) is None:
            return None
        yaw, scan = measure_retry_pose(lidar, view, stopping, motors)
        if yaw is None:
            return None
    return None


def remaining_stop_settle(motors, seconds: float) -> float:
    """停止済みの時間を差し引き、点群が入れ替わるまでの残り時間を返す。"""
    stopped_since = getattr(motors, "stopped_since", None)
    if not isinstance(stopped_since, (int, float)) or not math.isfinite(stopped_since):
        return seconds
    return max(0.0, seconds - max(0.0, time.monotonic() - stopped_since))


def observe_tile_walls(lidar: MS200, view, stopping: threading.Event,
                       front_stop: bool = False, motors=None) -> dict:
    """停止中の前右後左を観測。既知辺の訂正には独立2回の一致を要求する。"""
    if stopping.is_set():
        return {}
    cached = getattr(lidar, "_stopped_wall_scans", None)
    serial = getattr(motors, "motion_serial", None)
    stationary = isinstance(getattr(motors, "stopped_since", None), (int, float))
    reuse = (stationary and isinstance(serial, int) and isinstance(cached, tuple)
             and cached[0] == serial)
    if reuse:
        latest = lidar.snapshot()
        check_lidar(lidar, latest)
        previous_walls = classify_scan_walls(cached[3])
        latest_walls = classify_scan_walls(latest)
        # 計算時間だけでは失効させず、最新の実観測が変化した場合に取り直す。
        reuse = all(latest_walls.get(d) == previous_walls.get(d)
                    or (latest_walls.get(d) not in (0, 1)
                        and not (d in (1, 3) and previous_walls.get(d) == 1))
                    for d in range(4))
        if reuse:
            first, second = cached[2], cached[3]
            if latest.timestamp - second.timestamp >= POINT_LIFETIME_SECONDS + 0.05:
                first, second = second, latest
            else:
                # 重なった点群を独立した2回として数えず、既存の2観測を共有する。
                latest_walls = previous_walls
            print(f"[MAP REOBSERVE] 停止継続・最新観測一致。待ち直しなし age={time.monotonic() - cached[1]:.3f}s")
    if not reuse:
        wait_after_turn(lidar, view, stopping,
                        remaining_stop_settle(motors, POINT_LIFETIME_SECONDS + 0.05))
        if stopping.is_set():
            return {}
        first = lidar.snapshot()
    if not reuse:
        check_lidar(lidar, first)
    first_walls = classify_scan_walls(first, front_stop=front_stop)
    if not reuse:
        wait_after_turn(lidar, view, stopping, POINT_LIFETIME_SECONDS + 0.05)
        if stopping.is_set():
            return {}
        second = lidar.snapshot()
    if not reuse:
        check_lidar(lidar, second)
    second_walls = latest_walls if reuse else classify_scan_walls(second, front_stop=front_stop)
    values = {d: 1 if 1 in (first_walls.get(d), second_walls.get(d))
              else 0 if 0 in (first_walls.get(d), second_walls.get(d))
              else None for d in range(4)}
    independent = (getattr(first, "timestamp", None) is not None
                   and second.timestamp - first.timestamp >= POINT_LIFETIME_SECONDS)
    confirmed = set()
    clear = set()
    if independent:
        if stationary and isinstance(serial, int):
            lidar._stopped_wall_scans = (serial, time.monotonic(), first, second)
        confirmed = {d for d in range(4) if first_walls.get(d) in (0, 1)
                     and first_walls.get(d) == second_walls.get(d)}
        clear = (confirmed & getattr(first_walls, "clear_edges", frozenset())
                 & getattr(second_walls, "clear_edges", frozenset()))
        print(f"[MAP REOBSERVE] 4方位実測={values}, 独立2回一致={sorted(confirmed)}, 開放実測={sorted(clear)}")
    observation = ObservedWalls(values, confirmed, clear)
    wall_log = vars(lidar).get("wall_observation_log")
    if wall_log is not None:
        wall_log.record(
            "STOPPED_WALL_OBSERVATION", tile_map,
            {"first": (first, first_walls), "second": (second, second_walls)}, observation,
            independent_scans=independent, reused_scans=reuse,
            motion_serial=serial if isinstance(serial, int) else None,
        )
    return observation


def longitudinal_walls_unlimited(scan: Scan) -> tuple[dict[str, float], Optional[float]]:
    """全有効距離の前後壁を側壁の方向に揃えて測る。描画範囲は使わない。"""
    polar = np.asarray(scan.points)
    valid = (np.isfinite(polar[:, 0]) & np.isfinite(polar[:, 1]) & (polar[:, 1] > 0))
    xy = polar_to_xy(polar[valid])
    angle, _ = measure_sidewall_parallel_unlimited(scan)
    if angle is not None and abs(angle) > 20.0:
        return {}, angle
    radians = math.radians(0.0 if angle is None else angle)
    across = xy[:, 0] * math.cos(radians) - xy[:, 1] * math.sin(radians)
    along = xy[:, 0] * math.sin(radians) + xy[:, 1] * math.cos(radians)
    result = {}
    for name, sign in (("front", 1), ("rear", -1)):
        mask = (np.abs(across) <= 250.0) & (along * sign > ROBOT_RADIUS_MM + 25.0)
        u, v = along[mask] * sign, across[mask]
        order = np.argsort(u)
        u, v = u[order], v[order]
        # 薄い同一平面に6点・横幅80mm以上。側壁や単発点は採用しない。
        for i in range(len(u)):
            end = int(np.searchsorted(u, u[i] + 40.0, side="right"))
            if end - i >= 6 and float(np.ptp(v[i:end])) >= 80.0:
                result[name] = float(np.median(u[i:end]))
                break
    return result, angle


def estimate_forward_motion_unlimited(reference: Scan, current: Scan,
                                      encoder_mm: float) -> Optional[tuple[float, float]]:
    """前壁の接近量と後壁の離隔量が一致した場合だけ実移動量として採用する。"""
    before, before_angle = longitudinal_walls_unlimited(reference)
    after, after_angle = longitudinal_walls_unlimited(current)
    if not all(side in before and side in after for side in ("front", "rear")):
        return None
    distances = [before["front"] - after["front"], after["rear"] - before["rear"]]
    if abs(distances[0] - distances[1]) > 35.0:
        return None
    distance = float(np.mean(distances))
    if distance < -20.0 or distance > encoder_mm + max(80.0, encoder_mm * 0.25):
        return None
    yaw = 0.0 if before_angle is None or after_angle is None else after_angle - before_angle
    if abs(yaw) > 14.0:
        return None
    distance = max(0.0, distance)
    print(f"[LIDAR TRAVEL] all ranges={distance:.1f}mm, encoder={encoder_mm:.1f}mm")
    return distance, yaw


def remaining_to_requested_center_mm(m: TileMap, target: tuple[int, int]) -> float:
    """既に目的タイルへ入っていても、中心までの前進不足量を求める。"""
    with m.lock:
        dx, dy = m.STEPS[m.heading]
        return ((target[0] * RUN_DISTANCE_MM - m.position_mm[0]) * dx
                + (target[1] * RUN_DISTANCE_MM - m.position_mm[1]) * dy)


def estimate_forward_motion(reference: Scan, current: Scan,
                             encoder_mm: float) -> Optional[tuple[float, float]]:
    """前進前後のHough直線を照合し、移動量と角度変化を求める。"""
    if ENABLE_EXPERIMENTAL_BUMP_RECOVERY:
        all_range = estimate_forward_motion_unlimited(reference, current, encoder_mm)
        if all_range is not None:
            return all_range
    reference_lines = capture_hough_scan(reference)
    current_lines = capture_hough_scan(current)
    pixels = sample_hough_lines(current_lines)
    mm_per_pixel = REAL_SIZE_MM / SOURCE_SIZE
    center = SOURCE_SIZE // 2
    current_xy = np.column_stack(((pixels[:, 0] - center) * mm_per_pixel,
                                  (center - pixels[:, 1]) * mm_per_pixel))
    if not len(reference_lines.lines) or len(current_xy) < 12:
        return None
    binary = hough_line_image(reference_lines)
    if np.count_nonzero(binary) < 40:
        return None
    distance_image = cv2.distanceTransform(255 - binary, cv2.DIST_L2, 3)
    mm_per_pixel = REAL_SIZE_MM / SOURCE_SIZE
    candidates = []
    rotated_candidates = []
    for angle in range(-14, 15, 2):
        radians = math.radians(angle)
        rotation = np.array([[math.cos(radians), -math.sin(radians)],
                             [math.sin(radians), math.cos(radians)]])
        rotated = current_xy @ rotation.T
        for side_mm in (-20.0, 0.0, 20.0):
            px = np.rint(center + (rotated[:, 0] + side_mm) / mm_per_pixel).astype(int)
            rotated_candidates.append((float(angle), px, rotated[:, 1],
                                       (px >= 0) & (px < SOURCE_SIZE)))
    # 通常は元の±8cm探索へ戻す。0mmへの誤照合で原点に留まらない。
    minimum_mm = 0.0 if ENABLE_EXPERIMENTAL_BUMP_RECOVERY else max(0.0, encoder_mm - 80.0)
    search_mm = np.arange(minimum_mm, encoder_mm + 81.0, 5.0)
    for forward_mm in search_mm:
        best_score = float("inf")
        best_angle = 0.0
        for angle, px, rotated_y, valid_x in rotated_candidates:
            py = np.rint(center - (rotated_y + forward_mm) / mm_per_pixel).astype(int)
            valid = valid_x & (py >= 0) & (py < SOURCE_SIZE)
            if np.count_nonzero(valid) < max(40, len(current_xy) * 0.40):
                continue
            errors = distance_image[py[valid], px[valid]] * mm_per_pixel
            score = float(np.mean(np.minimum(errors, 40.0)))
            if score < best_score:
                best_score = score
                best_angle = angle
        if math.isfinite(best_score):
            candidates.append((best_score, float(forward_mm), best_angle))
    if not candidates:
        return None
    best_score, best_distance, best_angle = min(candidates)
    # 探索端が最良でも、ピークが範囲外に続いている可能性があり、移動量の根拠にしない。
    if best_distance >= search_mm[-1] or (minimum_mm > 0.0 and best_distance <= minimum_mm):
        print(f"MAP LiDAR: search boundary, displacement={best_distance:.1f}mm encoder={encoder_mm:.1f}mm")
        return None
    alternatives = [score for score, distance, angle in candidates
                    if abs(distance - best_distance) >= 40.0]
    # 4cm異なる移動量も同程度に合うなら、縦方向の移動を特定できない。
    if best_score > 15.0 or not alternatives or min(alternatives) - best_score < 2.0:
        print(f"MAP LiDAR: ambiguous, score={best_score:.1f}")
        return None
    # x右・y前の平面で、現スキャンを開始座標へ戻す回転は車体左旋回と同符号。
    measured_rotation = best_angle
    print(f"MAP LiDAR: displacement={best_distance:.1f} mm, "
          f"rotation={measured_rotation:+.1f} deg, score={best_score:.1f}")
    return best_distance, measured_rotation


# 赤は前進延長条件のためだけに検出。マップに保存するタイル色は従来どおり銀・青のみ。
COLOR_HSV_BANDS: dict[str, tuple[tuple[int, int], ...]] = {
    "silver": ((0, 179),),
}
COLOR_TILE_LABELS = ("black", "blue", "red", "silver")


COLOR_BGR = {
    "silver": (204, 196, 191),
    "blue": (168, 91, 32),
    "red": (35, 45, 230),
    "black": (22, 22, 22),
    "danger": (171, 182, 250),
}
COLOR_MORPH_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def measure_red_coverage(
    frame: np.ndarray,
    *,
    roi: tuple[float, float, float, float] = (0.0, 0.0, 1.0, 1.0),
) -> float:
    """カメラROIの赤色被覆率。赤はHSVの両端（0/179）に跨る。"""
    if frame is None or frame.size == 0:
        return 0.0
    height, width = frame.shape[:2]
    rx1, ry1, rx2, ry2 = roi
    x1, y1 = int(width * rx1), int(height * ry1)
    x2, y2 = int(width * rx2), int(height * ry2)
    if x2 <= x1 or y2 <= y1:
        raise ValueError("Invalid ROI")
    subframe = frame[y1:y2, x1:x2]
    if subframe.size == 0:
        return 0.0
    hsv = cv2.cvtColor(subframe, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for hue_lo, hue_hi in RED_HSV_BANDS:
        mask = cv2.bitwise_or(mask, cv2.inRange(
            hsv, (hue_lo, RED_MIN_SATURATION, RED_MIN_VALUE), (hue_hi, 255, 255)))
    h, saturation, value = cv2.split(hsv)
    b, g, red = cv2.split(subframe)
    dark_red = (((h <= 15) | (h >= 165)) & (saturation >= 65) & (value >= 25)
                & (cv2.subtract(red, g) >= 7) & (cv2.subtract(red, b) >= 7))
    return float(np.count_nonzero((mask > 0) | dark_red)) / float(mask.size)


def measure_silver_coverage(
    frame: np.ndarray,
    *,
    roi: tuple[float, float, float, float] = (0.0, 0.0, 1.0, 1.0),
    min_brightness: int = SILVER_MIN_BRIGHTNESS,
    max_saturation: int = SILVER_MAX_SATURATION,
) -> float:
    """指定ROI内の銀タイル（高輝度・低彩度の金属鏡面反射）被覆率 (0.0〜1.0) を返す。

    通常のマットな白・灰床（V_90 < 195、高輝度領域1%前後）や青タイル（青被覆率35%以上）、
    有彩色床（彩度中央値 > 40）を除外し、銀テープ/アルミ箔特有の広い高輝度無彩色反射を検出する。
    """
    if frame is None or frame.size == 0:
        return 0.0
    height, width = frame.shape[:2]
    rx1, ry1, rx2, ry2 = roi
    x1, y1 = int(width * rx1), int(height * ry1)
    x2, y2 = int(width * rx2), int(height * ry2)
    if x2 <= x1 or y2 <= y1:
        raise ValueError("Invalid ROI")
    subframe = frame[y1:y2, x1:x2]
    if subframe.size == 0:
        return 0.0
    total_pixels = int(subframe.shape[0] * subframe.shape[1])
    if total_pixels <= 0:
        return 0.0
    hsv = cv2.cvtColor(subframe, cv2.COLOR_BGR2HSV)
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    # 青タイルが35%以上ある場合は銀タイルではない
    strict_blue = (H >= 90) & (H <= 135) & (S >= BLUE_MIN_SATURATION) & (V >= BLUE_MIN_VALUE)
    if float(np.count_nonzero(strict_blue)) / float(total_pixels) >= 0.35:
        return 0.0
    # 画面全体の彩度中央値が高い有彩色タイルは除外
    if float(np.median(S)) > float(max_saturation):
        return 0.0
    # 90パーセンタイル明度が min_brightness に届かないマット白床は除外
    if float(np.percentile(V, 90)) < float(min_brightness):
        return 0.0
    B = subframe[:, :, 0].astype(np.int16)
    G = subframe[:, :, 1].astype(np.int16)
    R = subframe[:, :, 2].astype(np.int16)
    channel_spread = np.maximum(np.maximum(B, G), R) - np.minimum(np.minimum(B, G), R)
    silver_mask = (V >= min_brightness) & (S <= max_saturation) & (channel_spread <= 38)
    return float(np.count_nonzero(silver_mask)) / float(total_pixels)


def analyze_color_frame(
    frame: np.ndarray,
    *,
    min_area: int = 350,
    min_saturation: int = 85,
    min_value: int = 60,
    roi: tuple[float, float, float, float] = (0.0, 0.0, 1.0, 1.0),
) -> list[dict]:
    """赤・黄・緑を除外し、銀タイル(silver)が閾値以上のときのみ検出結果を返す。"""
    if frame is None or frame.size == 0:
        return []
    height, width = frame.shape[:2]
    rx1, ry1, rx2, ry2 = roi
    x1, y1 = int(width * rx1), int(height * ry1)
    x2, y2 = int(width * rx2), int(height * ry2)
    if x2 <= x1 or y2 <= y1:
        raise ValueError("Invalid ROI")
    subframe = frame[y1:y2, x1:x2]
    if subframe.size == 0:
        return []
    silver_ratio = measure_silver_coverage(frame, roi=roi)
    hsv = cv2.cvtColor(subframe, cv2.COLOR_BGR2HSV)
    saturation, brightness = hsv[:, :, 1], hsv[:, :, 2]
    hue = hsv[:, :, 0]
    b_ch, g_ch, r_ch = cv2.split(subframe)
    strict_blue = (hue >= 90) & (hue <= 135) & (saturation >= BLUE_MIN_SATURATION) & (brightness >= BLUE_MIN_VALUE)
    warm_blue = ((hue >= 72) & (hue <= 145) & (saturation >= 28) & (brightness >= 14)
                 & (cv2.subtract(b_ch, r_ch) >= 4) & (cv2.subtract(g_ch, b_ch) <= 6))
    if float(np.mean(strict_blue)) >= 0.25 or float(np.mean(warm_blue)) >= 0.35:
        return []
    shadowed = silver_ratio < SILVER_COVERAGE_THRESHOLD
    if shadowed:
        # 銀箔に車体底面の暗部が映り込むと、強い鏡面反射が左右端や筋状に分散する。
        # 均一な白床(暗部不足)や黒床(強反射なし)・青タイル(青み優勢)と区別して確実に銀を拾う。
        glare = (brightness >= 220) & (saturation <= SILVER_MAX_SATURATION + 4)
        shade = (brightness <= 105) & (saturation <= 65)
        if (np.mean(glare) < 0.024 or np.mean(shade) < 0.22
                or np.median(saturation) > 55):
            return []
    mask = cv2.inRange(hsv, (0, 0, SILVER_MIN_BRIGHTNESS), (179, SILVER_MAX_SATURATION + 4, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, COLOR_MORPH_KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, COLOR_MORPH_KERNEL)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return []
    largest = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest)
    total_silver_area = sum(cv2.contourArea(c) for c in contours if cv2.contourArea(c) >= 250)
    if area < min_area or (shadowed and (total_silver_area < mask.size * 0.030 or area < mask.size * 0.012)):
        return []
    bx, by, bw, bh = cv2.boundingRect(largest)
    return [{
        "color": "silver",
        "area": int(round(area)),
        "silver_ratio": round(silver_ratio, 4),
        "bbox": [bx + x1, by + y1, bw, bh],
        "center": [bx + x1 + bw // 2, by + y1 + bh // 2],
    }]


def annotate_color_frame(
    frame: np.ndarray,
    results: list[dict],
    stable: set,
    blue_ratio: Optional[float] = None,
    red_ratio: Optional[float] = None,
    red_threshold: float = RED_COVERAGE_THRESHOLD,
    blue_threshold: float = BLUE_COVERAGE_THRESHOLD,
) -> np.ndarray:
    image = frame.copy()
    for d in results:
        x, y, w, h = d["bbox"]
        color = d["color"]
        cv2.rectangle(image, (x, y), (x + w, y + h), COLOR_BGR.get(color, (255, 180, 0)), 2)
        label = f"{color.upper()} {d['area']}px" + (" OK" if color in stable else "")
        cv2.putText(image, label, (x, max(20, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR_BGR.get(color, (255, 180, 0)), 2)
    if blue_ratio is not None:
        pct = blue_ratio * 100.0
        active = blue_ratio >= blue_threshold
        badge_color = (230, 95, 15) if active else (70, 70, 70)
        cv2.rectangle(image, (8, 8), (275, 40), badge_color, -1)
        cv2.rectangle(image, (8, 8), (275, 40), (255, 255, 255), 1)
        status = f"BLUE>={blue_threshold * 100:g}% OK" if active else "BLUE"
        cv2.putText(image, f"{status}: {pct:.1f}%", (16, 31),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA)
    if red_ratio is not None:
        active = red_ratio >= red_threshold
        cv2.rectangle(image, (8, 44), (275, 76), (40, 40, 165) if active else (70, 70, 70), -1)
        cv2.rectangle(image, (8, 44), (275, 76), (255, 255, 255), 1)
        cv2.putText(image, f"RED {'DETECTED' if active else 'SCAN'}: {red_ratio * 100.0:.1f}%",
                    (16, 67), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2, cv2.LINE_AA)
    return image


def _candidate_camera_sources(preferred: str) -> list[str]:
    """指定デバイスが開けない場合、USBカメラの別番号(/dev/video0..7等)を自動探索する候補一覧。"""
    candidates: list[str] = []

    def _add(item: str) -> None:
        if item and item not in candidates:
            candidates.append(item)

    _add(str(preferred))
    if preferred.startswith(("/dev/v4l/by-path/", "/dev/v4l/by-id/")):
        return candidates
    # /dev/v4l/by-id や /dev/v4l/by-path の video-index0 はUSBカメラの実映像ノード
    for v4l_dir in (Path("/dev/v4l/by-id"), Path("/dev/v4l/by-path")):
        try:
            if v4l_dir.is_dir():
                for entry in sorted(v4l_dir.iterdir()):
                    if "video-index0" in entry.name or "usb" in entry.name.lower():
                        _add(str(entry))
                        try:
                            _add(str(entry.resolve()))
                        except OSError:
                            pass
        except OSError:
            pass
    for idx in range(8):
        _add(f"/dev/video{idx}")
    for idx in range(4):
        _add(str(idx))
    return candidates


def _try_open_single_camera(source: str, width: int, height: int, fps: int) -> Optional[cv2.VideoCapture]:
    device = source if source.startswith("/dev/") else int(source)
    for backend in (cv2.CAP_V4L2, cv2.CAP_ANY):
        cap = cv2.VideoCapture(device, backend)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        # V4L2のメタデータ用ノード(/dev/video1等)を除外するため、実際にフレームが読めるか確認
        for _ in range(4):
            ok, frame = cap.read()
            if ok and frame is not None and getattr(frame, "size", 0) > 0:
                return cap
            time.sleep(0.03)
        cap.release()
    return None


def open_color_camera(source: str, width: int, height: int, fps: int) -> cv2.VideoCapture:
    tried: list[str] = []
    for candidate in _candidate_camera_sources(source):
        if candidate.startswith("/dev/") and not Path(candidate).exists() and candidate != source:
            continue
        tried.append(candidate)
        cap = _try_open_single_camera(candidate, width, height, fps)
        if cap is not None:
            try:
                setattr(cap, "_opened_source", candidate)
            except Exception:
                pass
            if candidate != source:
                print(f"[COLOR CAMERA] 指定 {source} の代わりに {candidate} を自動検出して開きました", flush=True)
            else:
                print(f"[COLOR CAMERA] カメラを開きました: {candidate}", flush=True)
            return cap
    raise RuntimeError(f"Camera could not be opened: {source} (tried: {', '.join(tried)})")


def measure_blue_coverage(
    frame: np.ndarray,
    *,
    roi: tuple[float, float, float, float] = (0.0, 0.0, 1.0, 1.0),
    min_saturation: int = BLUE_MIN_SATURATION,
    min_value: int = BLUE_MIN_VALUE,
) -> float:
    """指定ROI内の青色ピクセル被覆率 (0.0〜1.0) を返す。

    通常の青判定に加え、暗い青が視野の過半に広がっている場合は、
    その青より明るく彩度の低い反射部分を分母から除いて評価する。
    """
    if frame is None or frame.size == 0:
        return 0.0
    height, width = frame.shape[:2]
    rx1, ry1, rx2, ry2 = roi
    x1, y1 = int(width * rx1), int(height * ry1)
    x2, y2 = int(width * rx2), int(height * ry2)
    if x2 <= x1 or y2 <= y1:
        raise ValueError("Invalid ROI")
    subframe = frame[y1:y2, x1:x2]
    if subframe.size == 0:
        return 0.0
    hsv = cv2.cvtColor(subframe, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for hue_lo, hue_hi in BLUE_HSV_BANDS:
        mask = cv2.bitwise_or(
            mask,
            cv2.inRange(hsv, (hue_lo, min_saturation, min_value), (hue_hi, 255, 255)),
        )
    total_pixels = int(mask.shape[0] * mask.shape[1])
    if total_pixels <= 0:
        return 0.0
    strict_mask = mask > 0
    ratio = float(np.count_nonzero(strict_mask)) / float(total_pixels)
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    if ratio >= 0.35:
        B = subframe[:, :, 0].astype(np.int16)
        G = subframe[:, :, 1].astype(np.int16)
        R = subframe[:, :, 2].astype(np.int16)
        # 照明反射周辺の低彩度青ハローと下端暗部の青を統合（緑・黄・赤タイルは B<R または G>>B で除外）
        halo = (H >= 65) & (H <= 142) & (S >= 18) & (V >= 90) & (B >= R) & ((G - B) <= 12)
        shadow = (H >= 85) & (H <= 140) & (S >= 30) & (V >= 20) & (B > R)
        blue_mask = strict_mask | halo | shadow
        # 照明の完全白飛びコア（V>=160, S<60）かつ周囲に青タイルが存在する領域は分母から除外
        glare_only = (V >= 160) & (S < 60) & ((G - B) <= 18) & (~blue_mask)
        eff_total = max(1, total_pixels - int(np.count_nonzero(glare_only)))
        ratio = float(np.count_nonzero(blue_mask)) / float(eff_total)
        if ratio >= BLUE_COVERAGE_THRESHOLD:
            return ratio

    # 銀タイルの無彩色暗部反射や黒タイル(B-R=0..2, spread<=3)は除外しつつ、
    # 暖色LED下でわずかに緑寄り(H=72..86, G-B<=6)に映る実機の暗い青タイルを確実に捉える。
    b, g, r = cv2.split(subframe)
    blue_excess = cv2.subtract(b, r)
    green_over_blue = cv2.subtract(g, b)
    channel_spread = np.max(subframe, axis=2) - np.min(subframe, axis=2)
    dark_blue = ((H >= 72) & (H <= 145) & (S >= 28) & (V >= 14)
                 & (blue_excess >= 4) & (green_over_blue <= 6) & (channel_spread >= 5))
    blue_count = np.count_nonzero(dark_blue)
    raw_blue_ratio = blue_count / total_pixels
    if raw_blue_ratio < 0.50:
        return max(ratio, raw_blue_ratio)

    # 一部の青い物体を床全体と見なさないよう、青が視野に広がっていることを確認。
    mid_y, mid_x = (dim // 2 for dim in dark_blue.shape)
    quadrants = (dark_blue[:mid_y, :mid_x], dark_blue[:mid_y, mid_x:],
                 dark_blue[mid_y:, :mid_x], dark_blue[mid_y:, mid_x:])
    if sum(bool(part.size and np.count_nonzero(part) >= part.size * 0.25)
           for part in quadrants) < 3:
        return max(ratio, raw_blue_ratio)

    # 暗部青の彩度・青優勢が本物の青タイル水準にある場合のみ、照明の白飛び反射を分母から除外する。
    if float(np.median(S[dark_blue])) < 38.0 or float(np.median(blue_excess[dark_blue])) < 5.0:
        return max(ratio, raw_blue_ratio)
    glare = (~dark_blue) & (V >= max(30, 1.15 * float(np.median(V[dark_blue])))) & (S <= 95)
    glare_count = int(np.count_nonzero(glare))
    if glare_count >= int(total_pixels * 0.45):
        return max(ratio, raw_blue_ratio)
    adjusted = blue_count / max(1, total_pixels - glare_count)
    return max(ratio, raw_blue_ratio, float(adjusted))


def classify_tile_frame(frame: np.ndarray, roi: tuple[float, float, float, float],
                        blue_threshold: float, red_threshold: float
                        ) -> tuple[Optional[str], float, float, float, list[dict]]:
    blue_ratio = measure_blue_coverage(frame, roi=roi)
    red_ratio = measure_red_coverage(frame, roi=roi)
    # 銀タイルの金属反射を先に評価し、銀タイルの暗い中央反射が center_roi で青へ誤昇格するのを防ぐ。
    silver_detections = analyze_color_frame(frame, roi=roi) if blue_ratio < blue_threshold else []
    height, width = frame.shape[:2]
    x1, y1, x2, y2 = roi
    # 床の中央を別に評価し、周辺の反射や隣のタイルで青・黒の被覆率が下がるのを防ぐ。
    center_roi = (x1 + (x2 - x1) * 0.15, y1 + (y2 - y1) * 0.18,
                  x1 + (x2 - x1) * 0.85, y1 + (y2 - y1) * 0.72)
    cx1, cy1, cx2, cy2 = center_roi
    floor = frame[int(height * y1):int(height * y2), int(width * x1):int(width * x2)]
    center = frame[int(height * cy1):int(height * cy2), int(width * cx1):int(width * cx2)]
    if center.size == 0:
        center, center_roi = floor, roi
    if (not silver_detections and blue_ratio >= 0.30
            and blue_ratio < blue_threshold and center_roi != roi):
        center_blue_ratio = measure_blue_coverage(frame, roi=center_roi)
        if center_blue_ratio >= blue_threshold:
            blue_ratio = center_blue_ratio
    value = np.max(center, axis=2)
    spread = value - np.min(center, axis=2)
    dark = value <= BLACK_MAX_VALUE
    black_ratio = float(np.mean(dark & (spread <= BLACK_MAX_CHANNEL_SPREAD)))
    median_value = float(np.median(value))
    if blue_ratio >= blue_threshold and not silver_detections:
        color, detections = "blue", []
    elif red_ratio >= red_threshold:
        color, detections = "red", []
    else:
        detections = silver_detections
        color = "silver" if detections else None
        if (color is None and float(np.mean(dark)) >= BLACK_COVERAGE_THRESHOLD
                and black_ratio >= BLACK_NEUTRAL_COVERAGE_THRESHOLD
                and float(np.mean(np.max(floor, axis=2) <= BLACK_MAX_VALUE)) >= BLACK_SCENE_DARK_COVERAGE_THRESHOLD
                and median_value >= BLACK_MIN_MEDIAN_VALUE
                and blue_ratio < BLACK_BLUE_VETO_RATIO and red_ratio < 0.10):
            # 暖色LED下で G が B よりわずかに高い暗い青タイルも黒誤判定から確実に除外する。
            blue, green, red = cv2.split(center)
            weak_blue = (((blue >= green) & (blue > red)
                          & (spread.astype(np.int16) * 100 >= value.astype(np.int16) * 7))
                         | ((cv2.subtract(blue, red) >= 4) & (cv2.subtract(green, blue) <= 6)
                            & (spread >= 5)))
            # 露出が極端に低い場合はごく小さい青みも重く扱う。
            weak_blue_limit = BLACK_BLUE_VETO_RATIO if median_value < 12.0 else 0.36
            if float(np.mean(weak_blue)) < weak_blue_limit:
                color = "black"
    return color, blue_ratio, red_ratio, black_ratio, detections


def log_tile_event(tag: str, message: str) -> None:
    print(f"[{tag}] {message}", flush=True)


def log_blue_event(
    *,
    event_id: str,
    tile_id: str,
    x: int,
    y: int,
    heading: str,
    distance_mm: float,
    blue_coverage_ratio: float,
    blue_candidate: Optional[str],
    blue_confirmed: bool,
    display_event: str,
    stop_reason: str,
    motor_state: str,
    sensor_freshness: Optional[float],
) -> dict:
    """仕様書7章の最小フィールドを網羅した青タイル構造化イベントログを出力する。"""
    record = {
        "timestamp": round(time.time(), 3),
        "monotonic": round(time.monotonic(), 3),
        "event_id": event_id,
        "tile_id": tile_id,
        "x": int(x),
        "y": int(y),
        "x/y": f"{int(x)},{int(y)}",
        "heading": heading,
        "distance_mm": round(float(distance_mm), 1),
        "blue_coverage_ratio": round(float(blue_coverage_ratio), 4),
        "blue_candidate": blue_candidate,
        "blue_confirmed": bool(blue_confirmed),
        "display_event": display_event,
        "stop_reason": stop_reason,
        "motor_state": motor_state,
        "sensor_freshness": (
            None if sensor_freshness is None or not math.isfinite(sensor_freshness)
            else round(float(sensor_freshness), 3)
        ),
    }
    line = json.dumps(record, ensure_ascii=False)
    print(f"[BLUE EVENT] {line}", flush=True)
    return record


class BlueTileTracker:
    """青タイル検知（被覆率82%以上×連続50mmで候補→タイル中央到達＆座標一致で確定）を管理する。

    注意：被災者識別灯とは完全に独立し、1.5倍速度・距離補正は一切行わない。
    """

    def __init__(
        self,
        coverage_threshold: float = BLUE_COVERAGE_THRESHOLD,
        candidate_distance_mm: float = BLUE_CANDIDATE_DISTANCE_MM,
        center_tolerance_mm: float = BLUE_CENTER_TOLERANCE_MM,
        sensor_max_age_seconds: float = BLUE_SENSOR_MAX_AGE_SECONDS,
        departure_ignore_mm: float = BLUE_DEPARTURE_IGNORE_MM,
        leave_clear_distance_mm: float = BLUE_LEAVE_CLEAR_DISTANCE_MM,
    ):
        self.lock = threading.RLock()
        self.coverage_threshold = float(coverage_threshold)
        self.candidate_distance_mm = float(candidate_distance_mm)
        self.center_tolerance_mm = float(center_tolerance_mm)
        self.sensor_max_age_seconds = float(sensor_max_age_seconds)
        self.departure_ignore_mm = float(departure_ignore_mm)
        self.leave_clear_distance_mm = float(leave_clear_distance_mm)
        self.event_seq = 0
        self.segment_origin: tuple[int, int] = (0, 0)
        self.segment_target: Optional[tuple[int, int]] = None
        self.origin_is_blue: bool = False
        self.blue_streak_mm: float = 0.0
        self.non_blue_streak_mm: float = 0.0
        self.blue_candidate: Optional[tuple[int, int]] = None
        self.blue_confirmed: bool = False
        self.confirmed_tile: Optional[tuple[int, int]] = None
        self.confirmed_tiles: list[tuple[int, int]] = []
        self.active_event_id: str = "blue-0000-none"
        self.last_blue_ratio: float = 0.0
        self.last_sensor_freshness: Optional[float] = None
        self.last_display_event: str = "IDLE"
        self.last_stop_reason: str = "NONE"
        self.last_motor_state: str = "IDLE"
        self.events: deque[dict] = deque(maxlen=40)

    @staticmethod
    def format_tile_id(tile: Optional[tuple[int, int]]) -> Optional[str]:
        if tile is None:
            return None
        return f"{tile[0]},{tile[1]}"

    def begin_segment(
        self,
        origin_tile: tuple[int, int],
        target_tile: Optional[tuple[int, int]],
        heading: str,
        origin_is_blue: Optional[bool] = None,
    ) -> None:
        with self.lock:
            self.segment_origin = origin_tile
            self.segment_target = target_tile
            if origin_is_blue is None:
                self.origin_is_blue = (
                    origin_tile in self.confirmed_tiles
                    or ("tile_map" in globals() and origin_tile in getattr(tile_map, "blue_tiles", set()))
                )
            else:
                self.origin_is_blue = bool(origin_is_blue)
            self.blue_streak_mm = 0.0
            self.non_blue_streak_mm = 0.0
            self.blue_candidate = None
            self.blue_confirmed = False
            self.confirmed_tile = None
            self.last_display_event = "SEGMENT_START"
            self.last_stop_reason = "NONE"
            self.last_motor_state = "FORWARD"

    def update_forward(
        self,
        *,
        step_mm: float,
        travelled_mm: float,
        blue_ratio: float,
        sensor_age: Optional[float],
        is_fresh: bool,
        pose_xy: tuple[int, int],
        heading: str,
        motor_state: str = "FORWARD",
    ) -> Optional[tuple[int, int]]:
        """前進ステップごとに青被覆率82%以上の連続走行距離を積算し、50mm以上で候補を立てる。

        ・前タイル(origin_tile)が青タイルだった場合、出発直後の departure_ignore_mm (既定140mm) 以内は
          まだカメラが前タイルの青を見ているため積算しない。
        ・候補が立った後に青82%未満が連続 leave_clear_distance_mm (既定50mm) 以上続いた場合は、
          前タイルの青を通過して白タイル等へ入ったと判定し、候補を解除する。
        """
        with self.lock:
            self.last_blue_ratio = float(blue_ratio) if math.isfinite(blue_ratio) else 0.0
            self.last_sensor_freshness = sensor_age
            self.last_motor_state = motor_state
            target = self.segment_target
            if target is None or step_mm <= 0.0:
                return self.blue_candidate
            fresh_ok = (
                is_fresh
                and sensor_age is not None
                and math.isfinite(sensor_age)
                and 0.0 <= sensor_age <= self.sensor_max_age_seconds
            )
            if fresh_ok and self.last_blue_ratio >= self.coverage_threshold:
                self.non_blue_streak_mm = 0.0
                effective_step = float(step_mm)
                if self.origin_is_blue and self.departure_ignore_mm > 0.0:
                    if float(travelled_mm) <= self.departure_ignore_mm:
                        effective_step = 0.0
                    else:
                        prev_travelled = max(0.0, float(travelled_mm) - float(step_mm))
                        if prev_travelled < self.departure_ignore_mm:
                            effective_step = float(travelled_mm) - self.departure_ignore_mm
                if effective_step > 0.0:
                    self.blue_streak_mm += effective_step
                    if (
                        self.blue_streak_mm >= self.candidate_distance_mm
                        and self.blue_candidate != target
                    ):
                        self.blue_candidate = target
                        self.event_seq += 1
                        tile_id = self.format_tile_id(target) or f"{pose_xy[0]},{pose_xy[1]}"
                        self.active_event_id = f"blue-{self.event_seq:04d}-{target[0]}_{target[1]}"
                        self.last_display_event = "BLUE_CANDIDATE_LATCHED"
                        record = log_blue_event(
                            event_id=self.active_event_id,
                            tile_id=tile_id,
                            x=pose_xy[0],
                            y=pose_xy[1],
                            heading=heading,
                            distance_mm=self.blue_streak_mm,
                            blue_coverage_ratio=self.last_blue_ratio,
                            blue_candidate=tile_id,
                            blue_confirmed=False,
                            display_event=self.last_display_event,
                            stop_reason="CONTINUE_TO_TILE_CENTER",
                            motor_state=motor_state,
                            sensor_freshness=sensor_age,
                        )
                        self.events.append(record)
            else:
                # 青被覆率82%未満へ落ちた場合、連続青距離を0へリセットする。
                self.blue_streak_mm = 0.0
                if self.blue_candidate is not None:
                    self.non_blue_streak_mm += float(step_mm)
                    if self.non_blue_streak_mm >= self.leave_clear_distance_mm:
                        cleared_id = self.format_tile_id(self.blue_candidate)
                        self.blue_candidate = None
                        self.last_display_event = "BLUE_CANDIDATE_CLEARED_LEFT_TILE"
                        self.last_stop_reason = "LEFT_BLUE_BEFORE_CENTER"
                        record = log_blue_event(
                            event_id=self.active_event_id,
                            tile_id=cleared_id or f"{pose_xy[0]},{pose_xy[1]}",
                            x=pose_xy[0],
                            y=pose_xy[1],
                            heading=heading,
                            distance_mm=float(travelled_mm),
                            blue_coverage_ratio=self.last_blue_ratio,
                            blue_candidate=None,
                            blue_confirmed=False,
                            display_event=self.last_display_event,
                            stop_reason=self.last_stop_reason,
                            motor_state=motor_state,
                            sensor_freshness=sensor_age,
                        )
                        self.events.append(record)
            return self.blue_candidate

    def verify_at_tile_stop(
        self,
        *,
        arrived_tile: tuple[int, int],
        heading: str,
        travelled_mm: float,
        partial_mm: float,
        center_reached: bool,
        motor_state: str = "STOPPED",
        confirmed_by_camera: bool = False,
    ) -> bool:
        """タイル停止時に候補タイルID・現在座標・中央到達条件を検証し、一致時のみ青タイル確定とする。"""
        with self.lock:
            self.last_motor_state = motor_state
            arrived_id = self.format_tile_id(arrived_tile) or "0,0"
            if (confirmed_by_camera and center_reached and travelled_mm >= MAP_MIN_ADVANCE_MM
                    and arrived_tile == self.segment_target and arrived_tile != self.segment_origin):
                if self.blue_candidate != arrived_tile:
                    self.event_seq += 1
                    self.active_event_id = f"blue-{self.event_seq:04d}-{arrived_tile[0]}_{arrived_tile[1]}"
                self.blue_candidate = arrived_tile
            candidate = self.blue_candidate
            candidate_id = self.format_tile_id(candidate)
            if candidate is None:
                if self.blue_streak_mm > 0.0:
                    self.event_seq += 1
                    event_id = f"blue-{self.event_seq:04d}-{arrived_tile[0]}_{arrived_tile[1]}"
                    self.last_display_event = "BLUE_REJECTED_UNDER_50MM"
                    self.last_stop_reason = "STREAK_UNDER_50MM"
                    record = log_blue_event(
                        event_id=event_id,
                        tile_id=arrived_id,
                        x=arrived_tile[0],
                        y=arrived_tile[1],
                        heading=heading,
                        distance_mm=self.blue_streak_mm,
                        blue_coverage_ratio=self.last_blue_ratio,
                        blue_candidate=None,
                        blue_confirmed=False,
                        display_event=self.last_display_event,
                        stop_reason=self.last_stop_reason,
                        motor_state=motor_state,
                        sensor_freshness=self.last_sensor_freshness,
                    )
                    self.events.append(record)
                self.blue_streak_mm = 0.0
                self.blue_confirmed = False
                return False

            # 1. タイル中央へ到達しているか検証
            at_center_ok = (
                bool(center_reached)
                and travelled_mm >= MAP_MIN_ADVANCE_MM
                and (confirmed_by_camera or abs(partial_mm) <= self.center_tolerance_mm)
            )
            if not at_center_ok:
                self.last_display_event = "BLUE_REJECTED_NOT_CENTER"
                self.last_stop_reason = "CENTER_NOT_REACHED"
                record = log_blue_event(
                    event_id=self.active_event_id,
                    tile_id=arrived_id,
                    x=arrived_tile[0],
                    y=arrived_tile[1],
                    heading=heading,
                    distance_mm=travelled_mm,
                    blue_coverage_ratio=self.last_blue_ratio,
                    blue_candidate=candidate_id,
                    blue_confirmed=False,
                    display_event=self.last_display_event,
                    stop_reason=self.last_stop_reason,
                    motor_state=motor_state,
                    sensor_freshness=self.last_sensor_freshness,
                )
                self.events.append(record)
                self.blue_candidate = None
                self.blue_streak_mm = 0.0
                self.blue_confirmed = False
                return False

            # 2. タイル中央停止時点でカメラ画角が非青(白床等: 青被覆率50%未満)になっていないか検証
            if not confirmed_by_camera and self.last_blue_ratio < 0.50:
                self.last_display_event = "BLUE_REJECTED_CENTER_NOT_BLUE"
                self.last_stop_reason = "CENTER_FRAME_NOT_BLUE"
                record = log_blue_event(
                    event_id=self.active_event_id,
                    tile_id=arrived_id,
                    x=arrived_tile[0],
                    y=arrived_tile[1],
                    heading=heading,
                    distance_mm=travelled_mm,
                    blue_coverage_ratio=self.last_blue_ratio,
                    blue_candidate=candidate_id,
                    blue_confirmed=False,
                    display_event=self.last_display_event,
                    stop_reason=self.last_stop_reason,
                    motor_state=motor_state,
                    sensor_freshness=self.last_sensor_freshness,
                )
                self.events.append(record)
                self.blue_candidate = None
                self.blue_streak_mm = 0.0
                self.non_blue_streak_mm = 0.0
                self.blue_confirmed = False
                return False

            # 3. 候補のtile_idと停止時の現在座標 (arrived_tile) が一致しているか検証
            target_ok = self.segment_target is None or arrived_tile == self.segment_target
            if arrived_tile != candidate or not target_ok:
                self.last_display_event = "BLUE_REJECTED_COORD_MISMATCH"
                self.last_stop_reason = "TILE_ID_MISMATCH"
                record = log_blue_event(
                    event_id=self.active_event_id,
                    tile_id=arrived_id,
                    x=arrived_tile[0],
                    y=arrived_tile[1],
                    heading=heading,
                    distance_mm=travelled_mm,
                    blue_coverage_ratio=self.last_blue_ratio,
                    blue_candidate=candidate_id,
                    blue_confirmed=False,
                    display_event=self.last_display_event,
                    stop_reason=self.last_stop_reason,
                    motor_state=motor_state,
                    sensor_freshness=self.last_sensor_freshness,
                )
                self.events.append(record)
                self.blue_candidate = None
                self.blue_streak_mm = 0.0
                self.blue_confirmed = False
                return False

            # 3. 青タイル確定
            self.blue_confirmed = True
            self.confirmed_tile = arrived_tile
            self.confirmed_tiles.append(arrived_tile)
            self.last_display_event = "BLUE_TILE_CONFIRMED"
            self.last_stop_reason = "BLUE_TILE_CENTER_5S_STOP"
            record = log_blue_event(
                event_id=self.active_event_id,
                tile_id=arrived_id,
                x=arrived_tile[0],
                y=arrived_tile[1],
                heading=heading,
                distance_mm=travelled_mm,
                blue_coverage_ratio=self.last_blue_ratio,
                blue_candidate=candidate_id,
                blue_confirmed=True,
                display_event=self.last_display_event,
                stop_reason=self.last_stop_reason,
                motor_state="STOPPED_BLUE_HOLD",
                sensor_freshness=self.last_sensor_freshness,
            )
            self.events.append(record)
            return True

    def record_display_step(
        self,
        *,
        tile: tuple[int, int],
        heading: str,
        display_event: str,
        stop_reason: str,
        motor_state: str,
    ) -> dict:
        with self.lock:
            self.last_display_event = display_event
            self.last_stop_reason = stop_reason
            self.last_motor_state = motor_state
            tile_id = self.format_tile_id(tile) or "0,0"
            record = log_blue_event(
                event_id=self.active_event_id,
                tile_id=tile_id,
                x=tile[0],
                y=tile[1],
                heading=heading,
                distance_mm=self.blue_streak_mm,
                blue_coverage_ratio=self.last_blue_ratio,
                blue_candidate=self.format_tile_id(self.blue_candidate),
                blue_confirmed=self.blue_confirmed,
                display_event=display_event,
                stop_reason=stop_reason,
                motor_state=motor_state,
                sensor_freshness=self.last_sensor_freshness,
            )
            self.events.append(record)
            return record

    def clear_after_hold(self) -> None:
        with self.lock:
            self.blue_candidate = None
            self.blue_confirmed = False
            self.blue_streak_mm = 0.0
            self.last_motor_state = "RESUMED"

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "event_id": self.active_event_id,
                "coverage_threshold": self.coverage_threshold,
                "candidate_distance_mm": self.candidate_distance_mm,
                "blue_coverage_ratio": round(self.last_blue_ratio, 4),
                "blue_streak_mm": round(self.blue_streak_mm, 1),
                "blue_candidate": self.format_tile_id(self.blue_candidate),
                "blue_confirmed": self.blue_confirmed,
                "confirmed_tile": self.format_tile_id(self.confirmed_tile),
                "confirmed_tiles": [self.format_tile_id(t) for t in self.confirmed_tiles],
                "display_event": self.last_display_event,
                "stop_reason": self.last_stop_reason,
                "motor_state": self.last_motor_state,
                "sensor_freshness": self.last_sensor_freshness,
                "blink_active": BLUE_DISPLAY_ACTIVE.is_set(),
                "blink_phase": get_blue_display_phase() if BLUE_DISPLAY_ACTIVE.is_set() else None,
            }


class RedForwardExtension:
    """赤の連続20mm走行を検出し、1走行区間につき一度だけ延長を要求。"""

    def __init__(self, coverage_threshold: float = RED_COVERAGE_THRESHOLD,
                 candidate_distance_mm: float = RED_CANDIDATE_DISTANCE_MM,
                 extension_mm: float = RED_FORWARD_EXTENSION_MM):
        self.coverage_threshold = float(coverage_threshold)
        self.candidate_distance_mm = float(candidate_distance_mm)
        self.extension_mm = float(extension_mm)
        self.begin_segment()

    def begin_segment(self) -> None:
        self.red_streak_mm = 0.0
        self.extension_applied = False
        self.last_red_ratio = 0.0

    def update_forward(self, *, step_mm: float, red_ratio: float,
                       sensor_age: Optional[float], is_fresh: bool) -> bool:
        """20mm成立時だけTrue。映像が古い・赤が途切れたら連続距離をリセット。"""
        if self.extension_applied:
            return False
        valid_red = (is_fresh and sensor_age is not None
                     and math.isfinite(sensor_age) and 0.0 <= sensor_age <= RED_SENSOR_MAX_AGE_SECONDS
                     and math.isfinite(red_ratio) and red_ratio >= self.coverage_threshold)
        self.last_red_ratio = float(red_ratio) if math.isfinite(red_ratio) else 0.0
        if not valid_red:
            self.red_streak_mm = 0.0
            return False
        self.red_streak_mm += max(0.0, float(step_mm))
        if self.red_streak_mm < self.candidate_distance_mm:
            return False
        self.extension_applied = True
        return True

    def snapshot(self) -> dict:
        return {
            "red_streak_mm": round(self.red_streak_mm, 1),
            "red_coverage_ratio": round(self.last_red_ratio, 4),
            "candidate_distance_mm": self.candidate_distance_mm,
            "extension_mm": self.extension_mm,
            "extension_applied": self.extension_applied,
        }


class ColorCamera:
    """USBカメラを単独所有し、画像・銀/青・赤被覆率を非同期で渡す。"""

    def __init__(self, source: str, roi: tuple[float, float, float, float],
                 red_threshold: float = RED_COVERAGE_THRESHOLD,
                 blue_threshold: float = BLUE_COVERAGE_THRESHOLD):
        self.source = source
        self.roi = roi
        self.red_threshold = float(red_threshold)
        self.blue_threshold = float(blue_threshold)
        self.black_coverage_ratio = 0.0
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        # 壁の再観測後も停止直前のカメラ結果を参照できるよう保持する。
        self.history: deque[tuple[float, set[str]]] = deque(maxlen=16)
        self.last_blue_tile_at: Optional[float] = None
        self.blue_coverage_ratio: float = 0.0
        self.blue_timestamp: float = 0.0
        self.red_coverage_ratio: float = 0.0
        self.red_timestamp: float = 0.0
        self.message = "カメラ起動中"
        self.frame: Optional[bytes] = None
        self.revision = 0
        self.thread = threading.Thread(target=self._capture, name="usb-color-camera", daemon=True)

    def _stable_colors(self, since: float = 0.0) -> tuple[str, ...]:
        cutoff = max(since, time.monotonic() - 1.0)
        samples = [colors for stamp, colors in self.history if stamp >= cutoff][-7:]
        votes = {color: sum(color in sample for sample in samples) for color in COLOR_TILE_LABELS}
        confirmed = (color for color, count in votes.items() if count >= 5)
        return tuple(sorted(confirmed, key=votes.__getitem__, reverse=True))

    def colors_since(self, since: float) -> tuple[str, ...]:
        with self.lock:
            return self._stable_colors(since)

    def _remember_color(self, stamp: float, color: Optional[str]) -> None:
        self.history.append((stamp, {color} if color else set()))
        if color == "blue":
            self.last_blue_tile_at = stamp

    def latest_blue_at(self) -> Optional[float]:
        with self.lock:
            return self.last_blue_tile_at

    def recent_blue_at(self, since: float) -> Optional[float]:
        """Web表示と同じフレームの確定色を使う。1フレーム誤検出や銀タイルでの誤ラッチを除外する。"""
        cutoff = max(since, time.monotonic() - BLUE_SENSOR_MAX_AGE_SECONDS)
        with self.lock:
            recent = [(stamp, colors) for stamp, colors in self.history if stamp >= cutoff]
        if not recent:
            return None
        silver_hits = sum("silver" in colors for _, colors in recent)
        blue_stamps = [stamp for stamp, colors in recent if "blue" in colors]
        if silver_hits >= 2 and silver_hits >= len(blue_stamps):
            return None
        if len(blue_stamps) < 2:
            return None
        for stamp, colors in reversed(recent):
            if colors:
                return stamp if "blue" in colors else None
        return None

    def black_seen_since(self, since: float, *, passed_blue_at: Optional[float] = None,
                         previously_blue: bool = False) -> bool:
        """新鮮な黒の連続観測を確認し、通過していない青を優先する。"""
        with self.lock:
            last_blue = self.last_blue_tile_at
            if last_blue is not None and last_blue >= since:
                if passed_blue_at != last_blue:
                    return False
                since = last_blue + BLACK_AFTER_BLUE_MIN_SECONDS
            frames = BLACK_CONFIRM_FRAMES + int(previously_blue)
            if not self.history:
                return False
            latest_at = self.history[-1][0]
            if not 0.0 <= time.monotonic() - latest_at <= BLACK_SAMPLE_MAX_GAP_SECONDS:
                return False
            newer_at = latest_at
            for count, (stamp, colors) in enumerate(reversed(self.history), start=1):
                if stamp < since or "black" not in colors or newer_at - stamp > BLACK_SAMPLE_MAX_GAP_SECONDS:
                    break
                if count >= frames and latest_at - stamp >= BLACK_CONFIRM_SECONDS:
                    return True
                newer_at = stamp
            return False

    def black_pending(self, since: float) -> bool:
        with self.lock:
            if not self.history:
                return False
            stamp, colors = self.history[-1]
            return ("black" in colors and stamp >= since
                    and 0.0 <= time.monotonic() - stamp <= BLACK_SAMPLE_MAX_GAP_SECONDS)

    def arrival_colors(self, stopped_at: float, *, reached_target: bool,
                       segment_started_at: Optional[float] = None) -> tuple[str, ...]:
        """タイル到達時は停止直前に基準を満たした青も使う。"""
        cutoff = stopped_at - (0.40 if reached_target else 0.0)
        if segment_started_at is not None:
            cutoff = max(cutoff, segment_started_at)
        with self.lock:
            samples = [(stamp, colors) for stamp, colors in self.history
                       if cutoff <= stamp <= stopped_at + 0.7]
        if samples:
            latest = samples[-1][1]
            # 青の直後に露出が落ち、無色や黒候補になっても停止時の青の実測を使う。
            last_colored = next((colors for _, colors in reversed(samples)
                                 if colors & {"blue", "red", "silver"}), set())
            silver_hits = [stamp for stamp, colors in samples if "silver" in colors]
            blue_after_stop = sum(stamp >= stopped_at for stamp, colors in samples if "blue" in colors)
            if (len(silver_hits) >= 2 and blue_after_stop < 2
                    and (sum(stamp >= stopped_at for stamp in silver_hits) >= 1
                         or (reached_target and silver_hits[-1] >= stopped_at - 0.18))):
                return ("silver",)
            for color in ("blue", "red", "silver"):
                hits = [stamp for stamp, colors in samples if color in colors]
                matches = color in latest or (color == "blue" and "blue" in last_colored)
                if color == "blue" and reached_target and matches and len(hits) >= 2 and len(silver_hits) == 0:
                    return ("blue",)
                if matches and (sum(stamp >= stopped_at for stamp in hits) >= 2
                                or (reached_target and len(hits) >= 2
                                    and hits[-1] >= stopped_at - 0.12)):
                    return (color,)
        return tuple(color for color in self.checkpoint_colors(stopped_at, at_tile_center=reached_target)
                     if color != "black" and (color != "blue" or segment_started_at is None))

    def silver_at_stop(self, stopped_at: float, *, at_tile_center: bool) -> bool:
        """既存の壁観測と並行して得た、停止のすぐ前後の銀を確認する。"""
        with self.lock:
            # 壁などによる早期停止では、停止前に見えた次タイルの色を使用しない。
            window_start = stopped_at - (0.35 if at_tile_center else 0.0)
            silver = [stamp for stamp, colors in self.history
                      if window_start <= stamp <= stopped_at + 0.65 and "silver" in colors]
            if len(silver) < 3:
                return False
            after_stop = sum(stamp >= stopped_at for stamp in silver)
            # 直前だけで確定するのは、中央停止に近接した最後の映像にも銀がある場合。
            confirmed = after_stop >= 2 or (at_tile_center and silver[-1] >= stopped_at - 0.18)
            if confirmed:
                print(f"[CHECKPOINT CAMERA] 銀フレーム 停止前={len(silver) - after_stop} 停止後={after_stop}")
            return confirmed

    def checkpoint_colors(self, stopped_at: float, *, at_tile_center: bool = False) -> tuple[str, ...]:
        colors = self.colors_since(stopped_at)
        if "silver" not in colors and self.silver_at_stop(stopped_at, at_tile_center=at_tile_center):
            return ("silver",)
        return colors

    def blue_measurement(self, now: Optional[float] = None) -> tuple[float, Optional[float], bool]:
        """最新の青被覆率 (0..1)、経過秒数 (sensor_freshness)、有効フラグを返す。"""
        current = time.monotonic() if now is None else float(now)
        with self.lock:
            if self.blue_timestamp <= 0.0:
                return 0.0, None, False
            age = max(0.0, current - self.blue_timestamp)
            fresh = age <= BLUE_SENSOR_MAX_AGE_SECONDS
            return (self.blue_coverage_ratio if fresh else 0.0), age, fresh

    def red_measurement(self, now: Optional[float] = None) -> tuple[float, Optional[float], bool]:
        """最新の赤被覆率、フレーム経過秒数、フレッシュ判定を返す。"""
        current = time.monotonic() if now is None else float(now)
        with self.lock:
            if self.red_timestamp <= 0.0:
                return 0.0, None, False
            age = max(0.0, current - self.red_timestamp)
            fresh = age <= RED_SENSOR_MAX_AGE_SECONDS
            return (self.red_coverage_ratio if fresh else 0.0), age, fresh

    def snapshot(self) -> dict:
        with self.lock:
            now = time.monotonic()
            fresh = bool(self.history and now - self.history[-1][0] <= 1.0)
            blue_age = None if self.blue_timestamp <= 0.0 else round(max(0.0, now - self.blue_timestamp), 3)
            blue_fresh = bool(self.blue_timestamp > 0.0 and (now - self.blue_timestamp) <= BLUE_SENSOR_MAX_AGE_SECONDS)
            red_age = None if self.red_timestamp <= 0.0 else round(max(0.0, now - self.red_timestamp), 3)
            red_fresh = bool(self.red_timestamp > 0.0 and (now - self.red_timestamp) <= RED_SENSOR_MAX_AGE_SECONDS)
            return {
                "message": self.message if fresh or not self.history else "カメラ映像を待機中",
                "colors": self._stable_colors(),
                "blue_coverage_ratio": round(self.blue_coverage_ratio if blue_fresh else 0.0, 4),
                "blue_active": bool(blue_fresh and self.blue_coverage_ratio >= self.blue_threshold),
                "red_coverage_ratio": round(self.red_coverage_ratio if red_fresh else 0.0, 4),
                "red_active": bool(red_fresh and self.red_coverage_ratio >= self.red_threshold),
                "black_coverage_ratio": round(self.black_coverage_ratio if fresh else 0.0, 4),
                "red_sensor_freshness": red_age,
                "sensor_freshness": blue_age,
                "revision": self.revision,
                "has_image": fresh and self.frame is not None,
            }

    def _capture(self) -> None:
        while not self.stopping.is_set():
            cap = None
            try:
                cap = open_color_camera(self.source, 640, 480, 30)
                active_dev = getattr(cap, "_opened_source", self.source)
                next_capture = time.monotonic()
                failures = 0
                while not self.stopping.wait(max(0.0, next_capture - time.monotonic())):
                    stamp = time.monotonic()
                    next_capture = stamp + COLOR_CAPTURE_INTERVAL_SECONDS
                    ok, frame = cap.read()
                    if not ok or frame is None or not frame.size:
                        failures += 1
                        with self.lock:
                            self.history.clear()
                            self.blue_coverage_ratio = 0.0
                            self.red_coverage_ratio = 0.0
                            self.red_timestamp = 0.0
                            self.frame = None
                            self.message = f"カメラ映像を待機中 ({active_dev})"
                        if failures >= 20:
                            raise RuntimeError(f"カメラ映像を取得できません ({active_dev})")
                        continue
                    failures = 0
                    stamp = time.monotonic()
                    color, blue_ratio, red_ratio, black_ratio, detections = classify_tile_frame(
                        frame, self.roi, self.blue_threshold, self.red_threshold)
                    with self.lock:
                        self._remember_color(stamp, color)
                        self.black_coverage_ratio = black_ratio
                        self.blue_coverage_ratio = blue_ratio
                        self.blue_timestamp = stamp
                        self.red_coverage_ratio = red_ratio
                        self.red_timestamp = stamp
                        stable = set(self._stable_colors())
                    preview = None
                    if ENABLE_BROWSER_DISPLAY:
                        marked = annotate_color_frame(frame, detections, stable,
                                                      blue_ratio=blue_ratio, red_ratio=red_ratio,
                                                      red_threshold=self.red_threshold,
                                                      blue_threshold=self.blue_threshold)
                        ok, jpeg = cv2.imencode(".jpg", marked, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                        preview = jpeg.tobytes() if ok else None
                    with self.lock:
                        self.message = (f"色判定中 ({active_dev}) / 青:{blue_ratio * 100.0:.1f}% "
                                        f"赤:{red_ratio * 100.0:.1f}% 黒:{black_ratio * 100.0:.1f}%")
                        self.frame = preview
                        self.revision += 1
            except (ValueError, RuntimeError, OSError, cv2.error) as exc:
                with self.lock:
                    self.history.clear()
                    self.blue_coverage_ratio = 0.0
                    self.red_coverage_ratio = 0.0
                    self.red_timestamp = 0.0
                    self.frame = None
                    self.message = f"カメラエラー {exc}"
                print(f"[COLOR CAMERA] {self.source}: {exc}", flush=True)
            finally:
                if cap is not None:
                    cap.release()
            if not self.stopping.is_set():
                self.stopping.wait(2.0)



# 48×48 silhouettes packed one bit per pixel. Source frames: 221742, 221759, 221823.
WALL_SYMBOL_MASKS = {
    "Ψ": (
        "000000000003000003e0003ffc0003e0003f7e0003e0003f7e0003f0003f7e0003f0003f7e0003f0003f7e0003f0003f"
        "7e0003f0003f7e0003f0001f3e0003f0001f3f0003f0001f3f0001f0001f3f0001f0001f3f0001f0001f3f0001f0001f"
        "3f0001f0001f1f0001f0001f1f8001f8001f1f8001f8001f1f8001f8001f1f8001f8003f0fc001f8003f0fc001f8003f"
        "0fc001f8003f07e001f8007e07f000f8007e03f000f800fc01f800f801fc01fe00f807f800ff80fc1ff0007fffffffe0"
        "003fffffffc0000fffffff000003fffffc0000003ffc0000000000fc0000000000fc0000000000fc00000000007c0000"
        "0000007c00000000007c00000000007c00000000007c00000000007c00000000007c00000000007e00000000007e0000"
    ),
    "Φ": (
        "000003c00000000007e00000000007e00000000007e00000000007e00000000007e00000000007e00000000007e00000"
        "000007e000000003ffffe000003ffffffc0000ffffffff8003ffffffffc007ff0ff0ffe00ff807e01ff01fe007e007f8"
        "1fc007e003fc3f8007e001fc3f0007e000fe7f0007e0007e7f0007e0007f7e0007e0007f7e0007e0003f7e0007e0003f"
        "fe0007e0003ffe0007e0003f7e0007f0003f7e0007f0003f7e0007f0003f7e0007f0003f7f0003f0003f3f0003f0007f"
        "3f0003f0007f3f8003f0007e1fc003f000fe1fc003f001fc0fe003f003fc07f803f007f803ff07f07ff001ffffffffe0"
        "007fffffff80001ffffffe000003fffff000000003f00000000003f00000000003f00000000003f00000000003f00000"
    ),
    "Ω": (
        "000007fc000000007fffc0000003fffffc00001fffffff00003fffffffc000ffffffffe001ffe001fff003ff00003ff0"
        "03fe00000ff807f8000007fc0ff0000003fc1fe0000001fe1fc0000000fe3fc0000000ff3f80000000ff3f800000007f"
        "7f800000007f7f000000007f7f000000007f7f000000007f7f000000007f7f000000007f7f000000007f7f000000007f"
        "7f000000007f7f000000007f7f000000007f7f00000000fe3f00000000fe3f80000000fc3f80000001fc1fc0000003fc"
        "1fc0000003f80fe0000007f00ff000000fe007f000001fe003fc00003fc001fc00007f8000ff0000ff00007f8003fc00"
        "003fe00ff800000ff81fe0000007f81fc01c0003f81ffffe7ffff81ffffefffff81ffffe7ffff81ffffe7ffff81ffe00"
    ),
}


# Ψの左右端が透視変形した例（221735）。
WALL_SYMBOL_PSI_PERSPECTIVE = (
    "000000000003000003e0003ffc0007e0003ffc0007e0003ffc0007e0003ffc0007e0003ffc0007e0003ffc0007e0007f"
    "fc0007e0007ffc0007e0007ffc0007e0007ffc0007e0007efe0007e0007efc0007e0007efc0007e0007efe0007e0007e"
    "fe0007e0007efe0007e0007efe0007e0007e7e0007e000fe7e0007e000fc7e0007e000fc7e0007e000fc7e0007e001fc"
    "3f0007c001f83f0007c003f83f800fc003f01f800fc007f01fe00fc01fe00ff00fc03fc007fc0fe1ff8007ffffffff00"
    "03fffffffe0000fffffff800003fffffe0000007fffe000000000fc0000000000fc0000000000fc0000000000fc00000"
    "00000f80000000000f80000000000f80000000001f80000000001f80000000001f80000000001f80000000001f800000"
)


@dataclass(frozen=True)
class WallSymbolDetection:
    symbol: str
    score: float
    bbox: tuple[int, int, int, int]
    angle_deg: int


@lru_cache(maxsize=1)
def wall_symbol_templates():
    """写真の縦横比を戻してから全周の回転テンプレートを作る。"""
    templates = {}
    aspect_ratios = {"Ψ": 1.38, "Φ": 1.23, "Ω": 1.18}
    angles = np.arange(-180, 180, 5)
    for symbol, encoded in WALL_SYMBOL_MASKS.items():
        examples = [(encoded, aspect_ratios[symbol])]
        if symbol == "Ψ":
            examples.append((WALL_SYMBOL_PSI_PERSPECTIVE, 1.33))
        variants = []
        ratios = []
        for encoded_example, aspect_ratio in examples:
            bits = np.unpackbits(np.frombuffer(bytes.fromhex(encoded_example), dtype=np.uint8))
            width = round(48 * aspect_ratio)
            silhouette = cv2.resize(bits.reshape(48, 48), (width, 48), interpolation=cv2.INTER_NEAREST)
            patch = np.zeros((100, 100), dtype=np.uint8)
            left = (100 - width) // 2
            patch[26:74, left:left + width] = silhouette
            for angle in angles:
                rotation = cv2.getRotationMatrix2D((49.5, 49.5), int(angle), 1.0)
                tilted = cv2.warpAffine(patch, rotation, (100, 100), flags=cv2.INTER_NEAREST)
                x, y, w, h = cv2.boundingRect(tilted)
                ratios.append(w / h)
                variants.append(cv2.resize(tilted[y:y+h, x:x+w], (48, 48),
                                           interpolation=cv2.INTER_NEAREST).astype(bool))
        masks = np.stack(variants)
        templates[symbol] = (np.tile(angles, len(examples)), np.log(ratios), masks, np.count_nonzero(masks, axis=(1, 2)))
    return templates


def wall_symbol_candidates(image):
    """黒い文字の外接矩形と、縦横を正規化した二値画像を取り出す。"""
    gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    h, w = gray.shape
    otsu, _ = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    for level in (max(35, min(130, int(otsu))), max(30, min(100, int(otsu) - 18))):
        mask = cv2.compare(gray, level, cv2.CMP_LE)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for idx in range(1, count):
            x, y, width, height, area = map(int, stats[idx])
            if (x < 1 or y < 1 or x + width >= w or y + height >= h
                    or min(width, height) < max(15, min(h, w) // 16)
                    or not 0.54 <= width / height <= 1.85
                    or not 0.15 <= area / (width * height) <= 0.66):
                continue
            comp = labels[y:y+height, x:x+width] == idx
            crop = gray[y:y+height, x:x+width]
            if np.median(crop[~comp]) - np.median(crop[comp]) < 38:
                continue
            patch = cv2.resize(comp.astype(np.uint8), (48, 48), interpolation=cv2.INTER_NEAREST)
            yield (x, y, width, height), patch.astype(bool)



def detect_wall_symbol(frame: Optional[np.ndarray]) -> Optional[WallSymbolDetection]:
    """単一のBGR画像からΩ・Φ・Ψの候補を返す。文字が不明ならNone。"""
    if (not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or frame.ndim != 3
            or frame.shape[2] != 3 or min(frame.shape[:2]) < 24):
        return None
    templates = wall_symbol_templates()
    best = None
    for bbox, patch in wall_symbol_candidates(frame):
        matches = []
        aspect = np.log(bbox[2] / bbox[3])
        patch_area = np.count_nonzero(patch)
        for symbol, (angles, ratios, variants, areas) in templates.items():
            overlap = np.count_nonzero(variants & patch, axis=(1, 2))
            iou = overlap / (areas + patch_area - overlap)
            scores = iou - 0.25 * np.abs(aspect - ratios)
            index = int(np.argmax(scores))
            matches.append((float(scores[index]), symbol, int(angles[index])))
        matches.sort(reverse=True)
        (score, symbol, angle), (runner_up, _, _) = matches[:2]
        if score >= 0.64 and score - runner_up >= 0.11 and (best is None or score > best.score):
            best = WallSymbolDetection(symbol, score, bbox, angle)
    return best



COLOR_CIRCLE_POINTS = {"black": -2, "red": -1, "yellow": 0, "green": 1, "blue": 2}
COLOR_CIRCLE_HSV = {
    "red": (((0, 110, 80), (20, 255, 255)), ((160, 110, 80), (179, 255, 255))),
    "yellow": (((25, 110, 150), (40, 255, 255)),),
    "green": (((40, 110, 150), (85, 255, 255)),),
    "blue": (((100, 110, 170), (160, 255, 255)),),
}


@dataclass(frozen=True)
class ColorCircleDetection:
    colors: tuple[str, ...]
    total_score: int
    bbox: tuple[int, int, int, int]

    def snapshot(self) -> dict:
        return {"colors": self.colors, "total_score": self.total_score, "bbox": self.bbox}


def detect_color_circle(frame: np.ndarray) -> Optional[ColorCircleDetection]:
    """白地にある5層の同心円を、中心から外へ採点する。"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    foreground = cv2.bitwise_or(cv2.inRange(hsv, (0, 50, 0), (179, 255, 255)),
                                cv2.inRange(hsv, (0, 0, 0), (179, 255, 140)))
    foreground = cv2.morphologyEx(foreground, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(foreground, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    frame_h, frame_w = hsv.shape[:2]
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:4]:
        area = cv2.contourArea(contour)
        if not frame_h * frame_w * 0.0065 < area < frame_h * frame_w * 0.20 or len(contour) < 5:
            continue
        x, y, width, height = cv2.boundingRect(contour)
        if min(x, y, frame_w - x - width, frame_h - y - height) < 3:
            continue
        (cx, cy), (w, h), angle = cv2.fitEllipse(contour)
        if min(w, h) < 22 or max(w, h) > 2.0 * min(w, h):
            continue
        if not 0.85 <= area / (np.pi * w * h / 4) <= 1.12:
            continue
        border = max(3, round(max(w, h) * 0.10))
        left, top = max(0, x - border), max(0, y - border)
        right, bottom = min(frame_w, x + width + border), min(frame_h, y + height + border)
        roi = hsv[top:bottom, left:right]
        dy, dx = np.ogrid[top:bottom, left:right]
        dy, dx = dy.astype(np.float32) - cy, dx.astype(np.float32) - cx
        cosine, sine = np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))
        radius = np.hypot((dx * cosine + dy * sine) / (w / 2),
                          (-dx * sine + dy * cosine) / (h / 2))
        outside = roi[(radius >= 1.04) & (radius <= 1.14)]
        if len(outside) == 0 or np.mean((outside[:, 1] < 65) & (outside[:, 2] > 145)) < 0.6:
            continue
        color_ids = np.full(radius.shape, -1, dtype=np.int8)
        color_ids[roi[:, :, 2] <= 140] = 0
        for index, ranges in enumerate(COLOR_CIRCLE_HSV.values(), start=1):
            for lower, upper in ranges:
                color_ids[cv2.inRange(roi, lower, upper) != 0] = index
        colors = []
        names = tuple(COLOR_CIRCLE_POINTS)
        for index in range(5):
            inner = 0.2 * index + 0.05 if index > 0 else 0.0
            ring = color_ids[(radius >= inner) & (radius < 0.2 * (index + 1) - 0.02)]
            if ring.size < 7:
                break
            counts = np.bincount(ring + 1, minlength=6)[1:]
            winner = int(np.argmax(counts))
            second = np.partition(counts, -2)[-2]
            if counts[winner] < ring.size * 0.60 or counts[winner] - second < ring.size * 0.20:
                break
            colors.append(names[winner])
        if len(colors) == 5 and len(set(colors)) >= 2:
            return ColorCircleDetection(tuple(colors), sum(COLOR_CIRCLE_POINTS[c] for c in colors),
                                        (x, y, width, height))
    return None


class WallSymbolCamera:
    """側面カメラの文字認識を走行制御から独立したスレッドで行う。"""

    def __init__(self, source: str):
        self.source = source
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self._capture, name=f"wall-symbol:{source}", daemon=True)
        self.message = "接続待ち"
        self.last_seen = 0.0
        self.detection: Optional[WallSymbolDetection] = None
        self.pending: dict[str, tuple[float, np.ndarray]] = {}
        self.last_queued_symbol: Optional[str] = None
        self.circle: Optional[ColorCircleDetection] = None
        self.circle_seen = 0.0
        self.last_queued_circle: Optional[tuple[str, ...]] = None
        self.pending_circle: Optional[tuple[int, np.ndarray]] = None

    def take_crops(self, *, reset=False) -> dict[str, tuple[float, np.ndarray]]:
        with self.lock:
            pending, self.pending = self.pending, {}
            if self.pending_circle:
                points, crop = self.pending_circle
                pending[f"circle:{points}"] = (1.0, crop)
                self.pending_circle = None
            if reset:
                self.last_queued_symbol = None
                self.last_queued_circle = None
            return pending

    def snapshot(self) -> dict:
        with self.lock:
            detection = self.detection if time.monotonic() - self.last_seen <= 0.8 else None
            return {
                "state": self.message,
                "symbol": detection.symbol if detection else None,
                "score": round(detection.score, 3) if detection else None,
                "bbox": detection.bbox if detection else None,
                "angle_deg": detection.angle_deg if detection else None,
                "circle": self.circle.snapshot() if self.circle and time.monotonic() - self.circle_seen <= 0.8 else None,
            }

    def _capture(self) -> None:
        while not self.stopping.is_set():
            cap = None
            try:
                # 側面用に指定されたポートだけを開く。下部カメラへのフォールバックは禁止。
                if self.source.startswith("/dev/") and not Path(self.source).exists():
                    raise OSError("camera device is unavailable")
                cap = _try_open_single_camera(self.source, 320, 240, 10)
                if cap is None:
                    raise OSError("camera is busy or unavailable")
                previous = None
                previous_circle = None
                next_detection = 0.0
                while not self.stopping.is_set():
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        raise OSError("camera frame unavailable")
                    now = time.monotonic()
                    if now < next_detection:
                        continue
                    next_detection = now + 0.10
                    detection = detect_wall_symbol(frame)
                    circle = detect_color_circle(frame)
                    symbol = detection.symbol if detection else None
                    circle_colors = circle.colors if circle else None
                    with self.lock:
                        self.message = "認識中"
                        if circle and circle_colors == previous_circle:
                            self.circle, self.circle_seen = circle, now
                            if circle_colors != self.last_queued_circle:
                                crop = self.crop_detection(frame, circle.bbox)
                                crop = cv2.copyMakeBorder(crop, 21, 0, 0, 0, cv2.BORDER_CONSTANT,
                                                          value=(245, 245, 245))
                                cv2.putText(crop, f"{circle.total_score} pts", (4, 16),
                                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (15, 15, 15), 1, cv2.LINE_AA)
                                self.pending_circle = (circle.total_score, crop)
                            self.last_queued_circle = circle_colors
                        elif now - self.circle_seen > 0.8:
                            self.last_queued_circle = None
                        if symbol is not None and symbol == previous:
                            self.detection, self.last_seen = detection, now
                            pending = self.pending.get(symbol)
                            if symbol != self.last_queued_symbol or (pending and detection.score > pending[0]):
                                self.pending[symbol] = (detection.score, self.crop_detection(frame, detection.bbox))
                            self.last_queued_symbol = symbol
                        elif now - self.last_seen > 0.8:
                            self.last_queued_symbol = None
                    previous = symbol
                    previous_circle = circle_colors
            except (OSError, RuntimeError, TypeError, ValueError, cv2.error) as exc:
                with self.lock:
                    self.message = "映像待ち"
                    self.detection = None
                    self.circle = None
                    self.last_queued_symbol = None
                    self.last_queued_circle = None
                print(f"[WALL SYMBOL] {self.source}: {exc}", flush=True)
            finally:
                if cap is not None:
                    cap.release()
            self.stopping.wait(2.0)


    @staticmethod
    def crop_detection(frame, bbox):
        x, y, width, height = bbox
        margin = max(4, round(min(width, height) * 0.08))
        return frame[max(0, y - margin):y + height + margin,
                     max(0, x - margin):x + width + margin].copy()


WALL_SYMBOL_DISPLAY_SECONDS = 5.0


class WallSymbolDisplay:
    """到着済みの画像をLCDスレッドへ渡し、青表示中は表示時間を止める。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.queue: deque[np.ndarray] = deque()
        self.deadline: Optional[float] = None
        self.paused_at: Optional[float] = None

    def enqueue(self, image: np.ndarray) -> None:
        with self.lock:
            self.queue.append(image)

    def has_pending(self) -> bool:
        with self.lock:
            return bool(self.queue)

    def frame(self, now: float, *, paused: bool = False) -> Optional[np.ndarray]:
        with self.lock:
            if not self.queue:
                return None
            if paused:
                if self.deadline is not None and self.paused_at is None:
                    self.paused_at = now
                return None
            if self.paused_at is not None:
                self.deadline += now - self.paused_at
                self.paused_at = None
            if self.deadline is not None and now >= self.deadline:
                self.queue.popleft()
                self.deadline = None
            return self.queue[0] if self.queue else None

    def mark_visible(self, image: np.ndarray, now: float) -> float:
        with self.lock:
            if self.deadline is None and self.queue and self.queue[0] is image:
                self.deadline = now + WALL_SYMBOL_DISPLAY_SECONDS
            return self.deadline if self.deadline is not None else now


class SharedView:
    def __init__(self, image_output_enabled: bool = True,
                 battery_capacity_ah: float = DEFAULT_MOTOR_BATTERY_AH):
        self.lock = threading.Lock()
        self.image_output_enabled = image_output_enabled
        self.wall_symbol_display = WallSymbolDisplay()
        self.frame: Optional[bytes] = None
        if image_output_enabled:
            placeholder = np.zeros((360, 640, 3), dtype=np.uint8)
            cv2.putText(placeholder, "Waiting for MS200 LiDAR...", (55, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            ok, encoded = cv2.imencode(".jpg", placeholder, [cv2.IMWRITE_JPEG_QUALITY, 75])
            self.frame = encoded.tobytes() if ok else None
        self.turn_frames: dict[str, bytes] = {}
        self.turn_revision = 0
        self.turn_error_deg: Optional[float] = None
        self.turn_message = "旋回待機中"
        self.next_action = "待機中"
        self.motor_voltage_v: Optional[float] = None
        self.motor_voltages: dict[str, float] = {}
        self.motor_battery_pct: Optional[int] = None
        self.motor_battery_ah: Optional[float] = None
        self._motor_battery_ah_exact: Optional[float] = None
        self.motor_battery_capacity_ah = float(battery_capacity_ah)
        self.motor_battery_cells: Optional[int] = None

    def update_turn_scan(self, name: str, scan) -> None:
        if not self.image_output_enabled:
            return
        result = capture_hough_scan(scan)
        binary = hough_line_image(result)
        image = add_grid(np.zeros_like(binary))
        image[binary > 0] = (0, 255, 255)
        cv2.putText(image, f"{name.upper()} HOUGH lines={len(result.lines)}", (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 255), 2)
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with self.lock:
                self.turn_frames[name] = encoded.tobytes()
                self.turn_revision += 1

    def reset_turn(self) -> None:
        with self.lock:
            self.turn_frames.clear()
            self.turn_error_deg = None
            self.turn_message = "想定点群を作成中"
            self.turn_revision += 1

    def turn_snapshot(self) -> dict:
        with self.lock:
            return {"revision": self.turn_revision, "error_deg": self.turn_error_deg,
                    "message": self.turn_message, "images": list(self.turn_frames),
                    "next_action": self.next_action,
                    "motor_voltage_v": self.motor_voltage_v,
                    "motor_voltages": dict(self.motor_voltages),
                    "motor_battery_pct": self.motor_battery_pct,
                    "motor_battery_ah": self.motor_battery_ah,
                    "motor_battery_capacity_ah": self.motor_battery_capacity_ah,
                    "motor_battery_cells": self.motor_battery_cells}

    def set_turn_message(self, message: str) -> None:
        with self.lock:
            self.turn_message = message

    def set_next_action(self, action: str) -> None:
        with self.lock:
            self.next_action = action

    def set_motor_battery(self, avg_v: Optional[float],
                          voltages: Optional[dict[int, float]] = None,
                          total_current_a: Optional[float] = None,
                          dt_seconds: float = 0.0) -> None:
        pct_float, cells = estimate_motor_battery_percent(avg_v)
        with self.lock:
            if avg_v is not None:
                self.motor_voltage_v = avg_v
                self.motor_battery_cells = cells
                if pct_float is not None:
                    voltage_ah = self.motor_battery_capacity_ah * (pct_float / 100.0)
                    if self._motor_battery_ah_exact is None:
                        est_ah = voltage_ah
                    else:
                        est_ah = self._motor_battery_ah_exact
                        if (total_current_a is not None and math.isfinite(total_current_a)
                                and total_current_a > 0.0 and dt_seconds > 0.0):
                            est_ah = max(0.0, est_ah - (total_current_a * dt_seconds / 3600.0))
                        # 大きな電圧変化(充電済み交換など)は即追従、待機・軽負荷時は電圧推定へ緩やかに補正
                        if abs(voltage_ah - est_ah) > self.motor_battery_capacity_ah * 0.25:
                            est_ah = voltage_ah
                        elif total_current_a is None or total_current_a < 0.30:
                            est_ah = est_ah * 0.85 + voltage_ah * 0.15
                    est_ah = max(0.0, min(self.motor_battery_capacity_ah, est_ah))
                    self._motor_battery_ah_exact = est_ah
                    self.motor_battery_ah = round(est_ah, 3)
                    self.motor_battery_pct = int(round(
                        (est_ah / self.motor_battery_capacity_ah) * 100.0
                    )) if self.motor_battery_capacity_ah > 0 else 0
            if voltages:
                self.motor_voltages = {str(k): float(v) for k, v in sorted(voltages.items())}

    def update(self, frame: bytes) -> None:
        with self.lock:
            self.frame = frame

    def get(self) -> Optional[bytes]:
        with self.lock:
            return self.frame


LCD_SIZE = 240
GOAL_IMAGE_PATH = PROJECT_ROOT / "Display_Process" / "Png" / "goal.png"
BLUE_ON_IMAGE_PATH = PROJECT_ROOT / "Display_Process" / "Png" / "blue_on.png"
BLUE_OFF_IMAGE_PATH = PROJECT_ROOT / "Display_Process" / "Png" / "blue_off.png"
GOAL_DISPLAY_ACTIVE = threading.Event()
BLUE_DISPLAY_ACTIVE = threading.Event()
_BLUE_DISPLAY_LOCK = threading.Lock()
_BLUE_DISPLAY_PHASE = "on"
_BLUE_IMAGE_CACHE: dict[str, tuple[Optional[Path], Optional[int], np.ndarray, bytes]] = {}


def get_blue_display_phase() -> str:
    with _BLUE_DISPLAY_LOCK:
        return _BLUE_DISPLAY_PHASE


def set_blue_display_phase(phase: str) -> None:
    global _BLUE_DISPLAY_PHASE
    if phase not in ("on", "off"):
        raise ValueError(f"phase must be 'on' or 'off': {phase}")
    with _BLUE_DISPLAY_LOCK:
        _BLUE_DISPLAY_PHASE = phase


def _build_fallback_blue_lcd(phase: str) -> np.ndarray:
    """万一PNGが未配置でも、日本語なしの全画面青スタイリッシュ画像を生成する。"""
    img = np.zeros((LCD_SIZE, LCD_SIZE, 3), dtype=np.uint8)
    if phase == "on":
        img[:, :] = (220, 88, 10)  # BGR: 鮮やかなエレクトリックブルー
        cv2.rectangle(img, (4, 4), (LCD_SIZE - 5, LCD_SIZE - 5), (255, 230, 140), 3)
        cv2.rectangle(img, (12, 12), (LCD_SIZE - 13, LCD_SIZE - 13), (255, 195, 65), 1)
        cv2.putText(img, "TwiceHope", (26, 112), cv2.FONT_HERSHEY_SIMPLEX,
                    1.05, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.rectangle(img, (54, 152), (186, 196), (255, 150, 24), -1)
        cv2.rectangle(img, (54, 152), (186, 196), (255, 245, 195), 2)
        cv2.putText(img, "B L U E", (72, 182), cv2.FONT_HERSHEY_SIMPLEX,
                    0.75, (255, 255, 255), 2, cv2.LINE_AA)
    else:
        img[:, :] = (56, 20, 6)    # BGR: ディープネイビーブルー
        cv2.rectangle(img, (4, 4), (LCD_SIZE - 5, LCD_SIZE - 5), (145, 70, 28), 2)
        cv2.putText(img, "TwiceHope", (26, 112), cv2.FONT_HERSHEY_SIMPLEX,
                    1.05, (235, 205, 185), 2, cv2.LINE_AA)
        cv2.rectangle(img, (54, 152), (186, 196), (82, 32, 10), -1)
        cv2.rectangle(img, (54, 152), (186, 196), (215, 130, 65), 2)
        cv2.putText(img, "B L U E", (72, 182), cv2.FONT_HERSHEY_SIMPLEX,
                    0.75, (245, 175, 110), 2, cv2.LINE_AA)
    return img


def _load_blue_lcd_asset(phase: str) -> tuple[np.ndarray, bytes]:
    """blue_on.png / blue_off.png を読み込み240x240画像とPNGバイト列をキャッシュする。"""
    if phase not in ("on", "off"):
        raise ValueError(f"Invalid blue phase: {phase}")
    path = BLUE_ON_IMAGE_PATH if phase == "on" else BLUE_OFF_IMAGE_PATH
    mtime_ns: Optional[int] = None
    try:
        if path.is_file():
            mtime_ns = path.stat().st_mtime_ns
    except OSError:
        mtime_ns = None
    cached = _BLUE_IMAGE_CACHE.get(phase)
    if cached is not None and cached[0] == path and cached[1] == mtime_ns:
        return cached[2], cached[3]
    image: Optional[np.ndarray] = None
    if mtime_ns is not None:
        try:
            raw = np.fromfile(str(path), dtype=np.uint8)
            decoded = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if decoded is not None:
                image = (
                    decoded
                    if decoded.shape[:2] == (LCD_SIZE, LCD_SIZE)
                    else cv2.resize(decoded, (LCD_SIZE, LCD_SIZE), interpolation=cv2.INTER_AREA)
                )
        except Exception as exc:
            print(f"[BLUE LCD] {path} 読み込み失敗、フォールバック画像を使用: {exc}")
    if image is None:
        print(f"[BLUE LCD] {path} が未配置のため内蔵の青{phase.upper()}画面を使用")
        image = _build_fallback_blue_lcd(phase)
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError(f"BLUE ({phase}) PNGエンコード失敗")
    png_bytes = encoded.tobytes()
    _BLUE_IMAGE_CACHE[phase] = (path, mtime_ns, image, png_bytes)
    return image, png_bytes


def render_blue_lcd(phase: Optional[str] = None) -> np.ndarray:
    """青タイル確定時の点滅フレーム (blue_on.png / blue_off.png) を240x240で返す。"""
    target_phase = get_blue_display_phase() if phase is None else phase
    image, _ = _load_blue_lcd_asset(target_phase)
    return image.copy()


def publish_blue_lcd(phase: str) -> bytes:
    """青タイル点滅フレームを即座にLCDミラーPNGへ原子的に書き込む。"""
    set_blue_display_phase(phase)
    BLUE_DISPLAY_ACTIVE.set()
    _, png_bytes = _load_blue_lcd_asset(phase)
    save_display_mirror(png_bytes)
    return png_bytes


def execute_blue_tile_hold(
    *,
    tracker: BlueTileTracker,
    tile: tuple[int, int],
    heading: str,
    motors: Optional[Motors],
    view: SharedView,
    stopping: threading.Event,
    reset_requested: Optional[threading.Event] = None,
    lcd_mode: str = "map",
    hold_seconds: float = BLUE_STOP_DURATION_SECONDS,
    blink_interval: float = BLUE_BLINK_INTERVAL_SECONDS,
) -> bool:
    """青タイル中央確定時に5秒間停止し、0.5秒周期でblue_on.png/blue_off.pngを交互表示する。

    停止途中に非常停止(reset_requested)や終了(stopping)が入った場合は直ちに中断する。
    5秒完了後は通常画面へ復帰してTrueを返す。
    """
    if motors is not None:
        motors.stop(force=True)
    steps = max(1, int(round(hold_seconds / blink_interval)))
    started = time.monotonic()
    completed = False
    try:
        for idx in range(steps):
            if stopping.is_set() or (reset_requested is not None and reset_requested.is_set()):
                tracker.record_display_step(
                    tile=tile,
                    heading=heading,
                    display_event="BLUE_BLINK_INTERRUPTED",
                    stop_reason="INTERRUPTED_BY_STOP_OR_RESET",
                    motor_state="STOPPED",
                )
                return False
            if motors is not None:
                motors.stop(force=True)
            phase = "on" if (idx % 2 == 0) else "off"
            cycle_no = (idx // 2) + 1
            try:
                publish_blue_lcd(phase)
            except (OSError, RuntimeError, cv2.error) as exc:
                print(f"[BLUE LCD] 表示更新失敗: {exc}")
            tracker.record_display_step(
                tile=tile,
                heading=heading,
                display_event=f"LCD_BLUE_{phase.upper()}_{cycle_no}",
                stop_reason=f"BLUE_HOLD_{idx * blink_interval:.1f}_{(idx + 1) * blink_interval:.1f}S",
                motor_state="STOPPED_BLUE_HOLD",
            )
            step_deadline = started + (idx + 1) * blink_interval
            while True:
                if stopping.is_set() or (reset_requested is not None and reset_requested.is_set()):
                    tracker.record_display_step(
                        tile=tile,
                        heading=heading,
                        display_event="BLUE_BLINK_INTERRUPTED",
                        stop_reason="INTERRUPTED_BY_STOP_OR_RESET",
                        motor_state="STOPPED",
                    )
                    return False
                remaining = step_deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                stopping.wait(min(0.025, remaining))
        completed = True
        return True
    finally:
        BLUE_DISPLAY_ACTIVE.clear()
        with tile_map.lock:
            tile_map.revision += 1
        if completed and lcd_mode != "off" and not stopping.is_set():
            try:
                restored = render_lcd_content(view, lcd_mode if lcd_mode != "cycle" else "map", 0.0)
                ok, encoded = cv2.imencode(".png", restored)
                if ok:
                    save_display_mirror(encoded.tobytes())
            except Exception as exc:
                print(f"[BLUE LCD] 通常画面復帰時のミラー保存エラー: {exc}")
        if completed:
            tracker.record_display_step(
                tile=tile,
                heading=heading,
                display_event="LCD_BLUE_RESTORED_RESUME",
                stop_reason="BLUE_HOLD_5S_COMPLETED",
                motor_state="RESUMED",
            )
        tracker.clear_after_hold()


def render_goal_lcd() -> np.ndarray:
    """LCDマップの代わりにgoal.pngを240x240で表示。"""
    if GOAL_IMAGE_PATH.is_file():
        raw = np.fromfile(str(GOAL_IMAGE_PATH), dtype=np.uint8)
        image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
        if image is not None:
            return cv2.resize(image, (LCD_SIZE, LCD_SIZE), interpolation=cv2.INTER_AREA)
    # goal.png未設置でもモーターは再始動しない。
    fallback = np.zeros((LCD_SIZE, LCD_SIZE, 3), dtype=np.uint8)
    cv2.putText(fallback, "GOAL", (31, 122), cv2.FONT_HERSHEY_SIMPLEX,
                1.9, (10, 225, 255), 4, cv2.LINE_AA)
    return fallback


def publish_goal_lcd() -> None:
    GOAL_DISPLAY_ACTIVE.set()
    image = render_goal_lcd()
    ok, png = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError("GOAL画像PNGエンコード失敗")
    save_display_mirror(png.tobytes())
    if not GOAL_IMAGE_PATH.is_file():
        print(f"[GOAL] {GOAL_IMAGE_PATH} が未配置。内蔵GOAL画面を使用")

LCD_TEXT = cv2.FONT_HERSHEY_SIMPLEX


def _lcd_decode(payload: Optional[bytes]) -> Optional[np.ndarray]:
    if not payload:
        return None
    return cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)


def _lcd_fit(canvas: np.ndarray, source: Optional[np.ndarray],
             x: int, y: int, width: int, height: int) -> None:
    """画像比率を維持して指定領域へ収める。"""
    if source is None:
        return
    src_h, src_w = source.shape[:2]
    if not src_w or not src_h:
        return
    scale = min(width / src_w, height / src_h)
    w, h = max(1, round(src_w * scale)), max(1, round(src_h * scale))
    interpolation = cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR
    resized = cv2.resize(source, (w, h), interpolation=interpolation)
    left = x + (width - w) // 2
    top = y + (height - h) // 2
    canvas[top:top + h, left:left + w] = resized


def enqueue_wall_symbol_crops(view: SharedView, cameras: dict[str, WallSymbolCamera]) -> list[str]:
    crops = [(side, symbol, crop) for side, camera in cameras.items()
             for symbol, (_, crop) in camera.take_crops().items()]
    if not crops:
        return []
    canvas = np.full((LCD_SIZE, LCD_SIZE, 3), 245, dtype=np.uint8)
    columns = min(3, len(crops))
    rows = math.ceil(len(crops) / columns)
    width, height = LCD_SIZE // columns, LCD_SIZE // rows
    for index, (_, _, crop) in enumerate(crops):
        x, y = index % columns * width, index // columns * height
        _lcd_fit(canvas, crop, x + 4, y + 4, width - 8, height - 8)
    view.wall_symbol_display.enqueue(canvas)
    return [f"{side}:{symbol}" for side, symbol, _ in crops]


def render_lcd_tile_map(snapshot: dict, size: int = LCD_SIZE) -> np.ndarray:
    """Web /map.json の状態をLCD向けに同じ方位・色で描画する。"""
    img = np.full((size, size, 3), (43, 37, 32), dtype=np.uint8)
    pose = snapshot["pose"]
    tiles = snapshot["tiles"]
    xs = [0, pose["x"]] + [t["x"] for t in tiles]
    ys = [0, pose["y"]] + [t["y"] for t in tiles]
    min_x, max_x = min(xs) - 1, max(xs) + 1
    min_y, max_y = min(ys) - 1, max(ys) + 1
    cell = min((size - 10) / (max_x - min_x + 1),
               (size - 36) / (max_y - min_y + 1))
    if cell < 5:
        cell = 5
        half = max(1, (size - 36) // round(cell) // 2)
        min_x, max_x = pose["x"] - half, pose["x"] + half
        min_y, max_y = pose["y"] - half, pose["y"] + half
    origin_x = (size - cell * (max_x - min_x + 1)) / 2
    origin_y = 20 + (size - 36 - cell * (max_y - min_y + 1)) / 2

    def pos(tx, ty):
        return (round(origin_x + (tx - min_x) * cell),
                round(origin_y + (max_y - ty) * cell))

    colors = [(67, 57, 49), (5, 5, 5), (204, 196, 191), (168, 91, 32)]
    for tile in tiles:
        tx, ty = tile["x"], tile["y"]
        if not (min_x <= tx <= max_x and min_y <= ty <= max_y):
            continue
        x, y = pos(tx, ty)
        right, bottom = round(x + cell), round(y + cell)
        camera_color = COLOR_BGR.get(next(iter(tile.get("camera_colors", ())), None))
        fill_color = colors[3] if tile.get("A") == 3 or tile.get("blue_tile") else (camera_color or colors[tile["A"]])
        cv2.rectangle(img, (x, y), (right, bottom), fill_color, -1)
        border = (90, 90, 255) if tile["D"] else (124, 112, 102)
        cv2.rectangle(img, (x, y), (right, bottom), border, 1)
        edges = {"N": ((x, y), (right, y)),
                 "S": ((x, bottom), (right, bottom)),
                 "W": ((x, y), (x, bottom)),
                 "E": ((right, y), (right, bottom))}
        for direction, (a, b) in edges.items():
            if not tile["known"][direction]:
                # 未判定の壁は点線で表示
                length = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
                for step in range(0, length, 6):
                    r0 = step / max(length, 1)
                    r1 = min(step + 2, length) / max(length, 1)
                    cv2.line(img,
                             (round(a[0] + (b[0] - a[0]) * r0), round(a[1] + (b[1] - a[1]) * r0)),
                             (round(a[0] + (b[0] - a[0]) * r1), round(a[1] + (b[1] - a[1]) * r1)),
                             (142, 130, 120), 1)
            elif tile[direction]:
                cv2.line(img, a, b, (255, 255, 255), max(1, round(cell / 18)))
        if cell >= 28:
            ink = (17, 17, 17) if tile["A"] == 2 else (238, 238, 238)
            cv2.putText(img, f'{tx},{ty}', (x + 2, y + 11), LCD_TEXT, 0.27, ink, 1)
    x, y = pos(pose["x"], pose["y"])
    center = (round(x + cell / 2), round(y + cell / 2))
    radius = max(3, round(cell * 0.27))
    cv2.circle(img, center, radius, (47, 37, 16), -1)
    cv2.circle(img, center, radius, (255, 226, 77), 1)
    angle = math.radians(pose["angle_deg"])
    tip = (round(center[0] + math.sin(angle) * radius),
           round(center[1] - math.cos(angle) * radius))
    cv2.arrowedLine(img, center, tip, (255, 226, 77), 2, tipLength=0.4)
    img[:18, :] = (18, 18, 18)
    img[size-16:, :] = (18, 18, 18)
    cv2.putText(img, f'MAP ({pose["x"]},{pose["y"]}) {pose["heading"]}',
                (5, 13), LCD_TEXT, 0.38, (255, 255, 255), 1)
    cv2.putText(img, 'N^ E>   dashed=unknown',
                (3, size-4), LCD_TEXT, 0.28, (210, 210, 210), 1)
    return img


def _lcd_view_snapshot(view: SharedView):
    with view.lock:
        return (view.frame, dict(view.turn_frames),
                view.turn_error_deg, view.turn_message, view.turn_revision)


def render_lcd_content(view: SharedView, mode: str, elapsed: float) -> np.ndarray:
    """LCDに表示するフレーム。Webで公開するのと同じ画像と地図データを使用。"""
    if BLUE_DISPLAY_ACTIVE.is_set():
        return render_blue_lcd()
    if GOAL_DISPLAY_ACTIVE.is_set():
        return render_goal_lcd()
    frame, turns, error, message, revision = _lcd_view_snapshot(view)
    if mode == "cycle":
        # LiDAR / Map / Turn の順で切り替える（周期は呼出元の引数から切替）
        mode = ("lidar", "map", "turn")[int(elapsed) % 3]
    if mode == "lidar":
        source = _lcd_decode(frame)
        result = np.full((LCD_SIZE, LCD_SIZE, 3), 14, dtype=np.uint8)
        _lcd_fit(result, source, 0, 0, LCD_SIZE, LCD_SIZE)
        return result
    if mode == "map":
        return render_lcd_tile_map(tile_map.snapshot())
    if mode == "turn":
        result = np.full((LCD_SIZE, LCD_SIZE, 3), 18, dtype=np.uint8)
        cv2.putText(result, 'TURN / Hough', (6, 17), LCD_TEXT, 0.47, (240, 240, 240), 1)
        for i, key in enumerate(("before", "expected", "after")):
            y = 22 + i * 71
            cv2.putText(result, key.upper(), (4, y + 11), LCD_TEXT,
                        0.32, (240, 240, 240), 1)
            _lcd_fit(result, _lcd_decode(turns.get(key, frame)), 81, y, 150, 68)
        if error is not None:
            cv2.putText(result, f'angle diff {error:+.1f} deg', (5, 237),
                        LCD_TEXT, 0.38, (0, 240, 240), 1)
        return result
    # web: 画面情報の配置を縮小し、LiDAR・Map・Turnを1画面に合成する。
    # ブラウザのHTML/CSSをスクリーンショットしているわけではない。
    result = np.full((LCD_SIZE, LCD_SIZE, 3), 17, dtype=np.uint8)
    cv2.putText(result, 'MS200 LiDAR + Tile Map', (5, 14),
                LCD_TEXT, 0.42, (255, 255, 255), 1)
    cv2.rectangle(result, (0, 19), (239, 151), (70, 70, 70), 1)
    _lcd_fit(result, _lcd_decode(frame), 2, 21, 145, 128)
    map_img = render_lcd_tile_map(tile_map.snapshot())
    _lcd_fit(result, map_img, 149, 31, 89, 91)
    cv2.putText(result, 'Map', (166, 29), LCD_TEXT, 0.30, (255, 255, 255), 1)
    for i, key in enumerate(("before", "expected", "after")):
        x = i * 80
        cv2.putText(result, key.upper(), (x + 3, 163), LCD_TEXT,
                    0.31, (235, 235, 235), 1)
        _lcd_fit(result, _lcd_decode(turns.get(key, frame)), x + 2, 166, 76, 69)
    return result


def lcd_mirror_loop(view: SharedView, stopping: threading.Event,
                    mode: str, fps: float, cycle_seconds: float) -> None:
    """Web表示に使う画像・地図からLCDプレビューPNGをRAMへ保存する。

    display_manager5.py がPNGを監視・表示するため、FRAME/IMAGEのソケットは不要。
    読めない場合でもLiDARやWebは継続する。
    """
    started = time.monotonic()
    last_payload: Optional[bytes] = None
    last_saved = 0.0
    unavailable = False
    map_image_key = None
    map_png = None
    while not stopping.is_set():
        began = time.monotonic()
        target_mode = mode
        next_refresh = began + 1 / fps
        if mode == "cycle":
            target_mode = ("lidar", "map", "turn")[
                int((began - started) / cycle_seconds) % 3
            ]
        try:
            # 青の点滅を優先し、その間は壁文字の5秒に算入しない。
            blue_active = BLUE_DISPLAY_ACTIVE.is_set()
            wall_image = view.wall_symbol_display.frame(began, paused=blue_active)
            image_key = ((id(tile_map), tile_map.revision)
                         if target_mode == "map" and not GOAL_DISPLAY_ACTIVE.is_set()
                         and not blue_active and wall_image is None else None)
            if image_key is not None and image_key == map_image_key:
                payload = map_png
            else:
                lcd = wall_image if wall_image is not None else render_lcd_content(view, target_mode, began - started)
                ok, encoded = cv2.imencode(".png", lcd)
                if not ok:
                    raise RuntimeError("LCDプレビューPNGのエンコードに失敗しました")
                payload = encoded.tobytes()
                if image_key is not None:
                    map_image_key, map_png = image_key, payload
            # 静止画でも更新時刻を進め、LCD側の有効期限切れを防ぐ。
            if wall_image is not None and BLUE_DISPLAY_ACTIVE.is_set():
                continue
            if payload != last_payload or began - last_saved >= 1.0:
                save_display_mirror(payload)
                last_payload = payload
                last_saved = began
            if wall_image is not None:
                wall_end = view.wall_symbol_display.mark_visible(wall_image, time.monotonic())
                next_refresh = min(next_refresh, wall_end)
            if unavailable:
                print(f"[LCD] PNG保存を再開しました: {LCD_MIRROR_PATH}")
            unavailable = False
        except (OSError, RuntimeError, ValueError) as exc:
            if not unavailable:
                print(f"[LCD] PNG保存失敗（Webは継続）: {exc}")
            unavailable = True
            last_payload = None
            stopping.wait(3.0)
            continue
        stopping.wait(max(0.0, next_refresh - time.monotonic()))


def start_web(view: SharedView, port: int, color_camera: Optional[ColorCamera] = None,
              blue_tracker: Optional[BlueTileTracker] = None,
              red_tracker: Optional[RedForwardExtension] = None,
              wall_log: Optional[WallObservationLog] = None,
              run_logger=None,
              letter_cameras: Optional[dict[str, WallSymbolCamera]] = None) -> uvicorn.Server:
    app = FastAPI()
    map_json_key = None
    map_json = None

    @app.get("/", response_class=HTMLResponse)
    async def index() -> str:
        return """<!doctype html><meta name=viewport content='width=device-width'>
<style>
html,body{margin:0;width:100%;min-height:100%;background:#111;color:#eee;text-align:center;font-family:sans-serif}
h1,h2{margin:0;font-size:clamp(18px,2.2vw,30px)}
h1{padding:8px 12px 0}
.top-bar{position:relative;padding:0 12px}
.motor-battery{position:absolute;top:8px;right:12px;display:inline-flex;align-items:center;gap:8px;padding:5px 12px;border:1px solid #4a5a68;border-radius:6px;background:#1b232a;color:#4dff9e;font-size:clamp(12px,1.2vw,16px);font-weight:700;font-variant-numeric:tabular-nums;white-space:nowrap}
.motor-battery.low{color:#ffd166;border-color:#a88732}
.motor-battery.critical{color:#ff6b6b;border-color:#b34444}
.motor-battery.offline{color:#9aa4ae}
.batt-icon{display:inline-flex;align-items:center}
.batt-bar{width:44px;height:14px;border:2px solid currentColor;border-radius:3px;padding:1px;box-sizing:border-box;display:inline-flex;align-items:stretch}
.batt-cap{width:3px;height:7px;background:currentColor;border-radius:0 1px 1px 0;margin-left:1px}
.batt-fill{background:currentColor;height:100%;width:0%;transition:width .25s ease}
.save-settings{display:flex;justify-content:center;align-items:center;flex-wrap:wrap;gap:6px;padding:4px 12px 0}
#save-path,#save-status{margin:0}
#save-status:not(:empty){padding:4px 12px 0}
.overview{height:100vh;height:100dvh;display:grid;grid-template-rows:auto minmax(0,1fr)}
.overview-grid{display:grid;grid-template-columns:minmax(0,2fr) minmax(0,1fr);grid-template-rows:minmax(0,1fr);gap:8px;padding:8px}
.overview-grid aside{display:grid;grid-template-rows:repeat(2,minmax(0,1fr));min-width:0;min-height:0;gap:8px}
section{min-width:0;border:1px solid #555;border-radius:8px;padding:8px}
header{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;margin-bottom:8px}
.overview-grid section{display:grid;grid-template-rows:auto minmax(0,1fr);min-height:0}
.overview-grid aside section{grid-template-rows:auto minmax(0,1fr) auto}
.overview-grid header{min-height:2.35rem;gap:4px;margin-bottom:4px}
.lidar-title{display:flex;align-items:baseline;gap:12px;min-width:0;flex:1 1 auto;flex-wrap:wrap;text-align:left}
.next-action{font-size:clamp(13px,1.35vw,18px);font-weight:700;color:#4de2ff;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
button{font:inherit;padding:.45em .7em;border:1px solid #687887;border-radius:5px;background:#29343e;color:#fff;cursor:pointer}
button:disabled{opacity:.55;cursor:default}
img{display:block;width:100%;height:auto;object-fit:contain;margin:0 auto}
[hidden]{display:none!important}
.lidar-view,.camera-view,canvas{display:block;width:100%;height:100%;min-height:0;background:#20252b}
.lidar-view img,.camera-view img{height:100%}
.panel-info{min-width:0;height:2lh;margin-top:4px;font-size:.85rem;line-height:1.35}
.panel-info p{margin:0}
.map-info #pose{white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.map-info{height:auto}
#color-state{max-height:100%;overflow:auto;overflow-wrap:anywhere}
.turn{margin:0 8px 8px}.turn-images{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.turn-images figure{margin:0;min-width:0}.turn-frame{background:#20252b;aspect-ratio:1}
.turn-frame img{height:100%}
@media(max-width:640px){
 .overview-grid{grid-template-columns:minmax(0,1fr);grid-template-rows:minmax(0,1fr) minmax(0,2fr)}
 .overview-grid section{padding:5px}.overview-grid header{min-height:1.8rem}
 .overview-grid button,.save-settings,.panel-info,.next-action{font-size:.75rem}
 .motor-battery{position:static;margin:6px auto 0;font-size:.8rem}
}
</style>
<main>
<div class='overview'>
<div class='top-bar'>
<h1>MS200 LiDAR + Tile Map</h1>
<div id='motor-battery' class='motor-battery offline' title='モーター用バッテリー残量目安'>
<span id='motor-battery-text'>モーターバッテリー --.---A</span>
<span class='batt-icon'><span class='batt-bar'><span id='motor-battery-fill' class='batt-fill'></span></span><span class='batt-cap'></span></span>
</div>
<div class='save-settings'>
<form action='http://127.0.0.1:18765/save' method='post' target='_blank'>
<button type='submit'>LiDAR走行ログを保存</button>
</form>
<button type='button' data-save='wall-lidar'>ログをブラウザでダウンロード</button>
<button type='button' id='download-log'>AI解析用ログを保存 (.jsonl)</button>
<button type='button' id='choose-save-folder' hidden>保存フォルダーを選ぶ</button>
<button type='button' id='reset-save-folder' hidden>ブラウザの保存先に戻す</button>
<p id='save-path'>保存先：ブラウザのダウンロード設定</p>
</div>
<p id='save-status' role='status'></p>
</div>
<div class='overview-grid'>
<section><header><div class='lidar-title'><h2>LiDAR</h2><span id='next-action' class='next-action'>次の動作: 待機中</span></div><button type='button' data-save='lidar'>LiDAR 6表示を保存</button></header>
<div class='lidar-view'><img src='/stream' alt='LiDARの6段階処理' onerror="this.src='/stream?t='+Date.now()"></div></section>
<aside>
<section><header><h2>Map</h2></header><canvas id='map'></canvas>
<div class='panel-info map-info'><p id='pose'></p></div></section>
<section><header><h2>USBカメラ</h2><button type='button' data-save='camera' disabled>カメラ映像を保存</button></header>
<div class='camera-view'><img id='color-image' alt='USBカメラの色検出映像' hidden></div>
<div class='panel-info'><p id='color-state'>カメラ映像を待機中</p>
<p id='letter-state' aria-live='polite'>壁文字のカメラを待機中</p></div></section>
</aside>
</div>
</div>
<section class='turn'><header><h2>旋回のHough直線比較</h2>
<button type='button' data-save='turn' disabled>旋回の3表示を保存</button></header><p id='turn-error'>旋回待機中</p>
<div class='turn-images'><figure><figcaption>旋回前</figcaption><div class='turn-frame'><img id='turn-before' alt='旋回前' hidden></div></figure>
<figure><figcaption>旋回後の想定</figcaption><div class='turn-frame'><img id='turn-expected' alt='旋回後の想定' hidden></div></figure>
<figure><figcaption>旋回後の実測</figcaption><div class='turn-frame'><img id='turn-after' alt='旋回後の実測' hidden></div></figure></div></section></main>
<script>
async function updateWallLetters(){
 const label=document.getElementById('letter-state');
 try{
  const response=await fetch('/letters/state',{cache:'no-store'});
  if(!response.ok)throw new Error(response.status);
  const state=await response.json();
  const labels={left:'左',right:'右'};
  const letters={'Ω':'Ω（オメガ）','Φ':'Φ（ファイ）','Ψ':'Ψ（プサイ）'};
  const colors={black:'黒',red:'赤',yellow:'黄',green:'緑',blue:'青'};
  const text=Object.entries(state).map(([side,cam])=>{
   const found=[];
   if(cam.symbol)found.push(letters[cam.symbol]);
   if(cam.circle)found.push('色円 '+cam.circle.colors.map(color=>colors[color]).join(' → ')+'（'+cam.circle.total_score+'点）');
   return labels[side]+' '+(found.join('・')||cam.state);
  });
  const value=text.length?'壁マーカー  '+text.join(' / '):'壁文字カメラは無効';
  if(label.textContent!==value)label.textContent=value;
 }catch(error){
  label.textContent='壁文字の接続を確認中';
 }finally{
  setTimeout(updateWallLetters,500);
 }
}
updateWallLetters();
const saveCamera=document.querySelector('[data-save=camera]');
const saveTurn=document.querySelector('[data-save=turn]');
const chooseSaveFolder=document.getElementById('choose-save-folder');
const resetSaveFolder=document.getElementById('reset-save-folder');
const savePath=document.getElementById('save-path');
const saveStatus=document.getElementById('save-status');
const downloadPath='保存先：ブラウザのダウンロード設定';
let saveFolder=null;
chooseSaveFolder.hidden=!window.isSecureContext||typeof window.showDirectoryPicker!=='function';
if(chooseSaveFolder.hidden){
 savePath.textContent=downloadPath+'（保存先の変更はブラウザの設定から）';
}
chooseSaveFolder.addEventListener('click',async()=>{
 try{
  saveFolder=await window.showDirectoryPicker({mode:'readwrite',id:'ms200-images'});
  savePath.textContent='保存先：'+saveFolder.name;
  saveStatus.textContent='';
  resetSaveFolder.hidden=false;
 }catch(error){
  if(error.name!=='AbortError')saveStatus.textContent='保存フォルダーを開けませんでした。';
 }
});
resetSaveFolder.addEventListener('click',()=>{
 saveFolder=null;
 savePath.textContent=downloadPath;
 saveStatus.textContent='';
 resetSaveFolder.hidden=true;
});
for(const button of document.querySelectorAll('[data-save]')){
 button.addEventListener('click',async()=>{
  const name=button.dataset.save;
  const isLog=name==='wall-lidar';
  const extension=isLog?'.jsonl':'.jpg';
  const url='/download/'+name+extension;
  const folder=saveFolder;
  if(!folder&&!isLog){
   const link=document.createElement('a');
   link.href=url;
   link.download='';
   document.body.append(link);
   link.click();
   link.remove();
   return;
  }
  try{
   const response=await fetch(url,{cache:'no-store'});
   if(!response.ok)throw new Error(response.status===404?'保存できるデータがまだありません。':'データを取得できませんでした。');
   const data=await response.blob();
   const stamp=new Date().toISOString().replace(/[:.]/g,'-');
   const filename=response.headers.get('Content-Disposition')?.match(/filename="([^"]+)"/)?.[1]
    ||'ms200-'+name+'-'+stamp+extension;
   if(folder){
    const file=await folder.getFileHandle(filename,{create:true});
    const writable=await file.createWritable();
    try{
     await writable.write(data);
     await writable.close();
    }catch(error){
     await writable.abort().catch(()=>{});
     throw error;
    }
    saveStatus.textContent=folder.name+' に保存しました。 '+filename;
   }else{
    const address=URL.createObjectURL(data);
    const link=document.createElement('a');
    link.href=address;
    link.download=filename;
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(()=>URL.revokeObjectURL(address),30000);
    saveStatus.textContent='ダウンロードを開始しました。 '+filename;
   }
   const dropped=Number(response.headers.get('X-Wall-Log-Dropped')||0);
   if(dropped>0)saveStatus.textContent+=' 記録上限により先頭 '+dropped+' 件は含まれません。';
  }catch(error){
   saveStatus.textContent='保存できませんでした。 '+(error.message||'保存フォルダーを選び直してください。');
  }
 });
}
const downloadLogBtn=document.getElementById('download-log');
if(downloadLogBtn){
 downloadLogBtn.addEventListener('click',async()=>{
  const url='/download/log';
  const folder=saveFolder;
  if(!folder){
   const link=document.createElement('a');
   link.href=url;
   link.download='';
   document.body.append(link);
   link.click();
   link.remove();
   return;
  }
  try{
   const response=await fetch(url,{cache:'no-store'});
   if(!response.ok)throw new Error(response.status===404?'保存できるログがまだありません。':'ログを取得できませんでした。');
   const blob=await response.blob();
   const disp=response.headers.get('content-disposition')||'';
   const m=disp.match(/filename="([^"]+)"/);
   const filename=m?m[1]:`robot_log_${new Date().toISOString().replace(/[:.]/g,'-')}.jsonl`;
   const file=await folder.getFileHandle(filename,{create:true});
   const writable=await file.createWritable();
   try{
    await writable.write(blob);
    await writable.close();
   }catch(error){
    await writable.abort().catch(()=>{});
    throw error;
   }
   saveStatus.textContent=folder.name+' に保存しました。 '+filename;
  }catch(error){
   saveStatus.textContent='ログを保存できませんでした。 '+(error.message||'');
  }
 });
}
let turnRevision=-1;
let mapRevision=null;
const colorLabels={silver:'銀',blue:'青',red:'赤',black:'黒',danger:'危険ゾーン'};
const cameraTileColors={silver:'#bfc4cc',blue:'#205ba8',red:'#e62d23',black:'#161616',danger:'#fab6ab'};
let colorRevision=-1;
async function drawColors(){
 try{
 const state=await(await fetch('/color/state',{cache:'no-store'})).json();
 if(!state){
  document.getElementById('color-state').textContent='カメラは無効です';
  return;
 }
 const b=state.blue;
 const bInfo=b?` [青 連続:${b.blue_streak_mm.toFixed(0)}/50mm 候補:${b.blue_candidate||'なし'} 確定:${b.blue_confirmed?'ON':'OFF'} ${b.display_event}]`:'';
 const r=state.red;
 const rInfo=r?` [赤 連続:${r.red_streak_mm.toFixed(0)}/${r.candidate_distance_mm.toFixed(0)}mm 延長:${r.extension_applied?'適用済':'未適用'}]`:'';
 document.getElementById('color-state').textContent=state.message+(state.colors.length?' / '+state.colors.map(c=>colorLabels[c]).join('・'):'')+bInfo+rInfo;
 const image=document.getElementById('color-image');
 image.hidden=!state.has_image;
 saveCamera.disabled=!state.has_image;
 if(state.has_image&&state.revision!==colorRevision){
  image.src='/color.jpg?r='+state.revision;
  colorRevision=state.revision;
 }
 }catch(e){saveCamera.disabled=true;}
 setTimeout(drawColors,250);
}drawColors();
async function drawMap(){
 try{
 const data=await(await fetch('/map.json',{cache:'no-store'})).json();
 const c=document.getElementById('map'),g=c.getContext('2d');
 const width=Math.round(c.clientWidth*devicePixelRatio),height=Math.round(c.clientHeight*devicePixelRatio);
 if(data.revision!==mapRevision||c.width!==width||c.height!==height){
 c.width=Math.round(c.clientWidth*devicePixelRatio);c.height=Math.round(c.clientHeight*devicePixelRatio);
 const p=data.pose,tiles=data.tiles;
 const pending=data.pending_camera_colors||[],colorTiles=[...tiles,...pending];
 const xs=[0,p.x,...colorTiles.map(t=>t.x)],ys=[0,p.y,...colorTiles.map(t=>t.y)];
 const minX=Math.min(...xs)-1,maxX=Math.max(...xs)+1,minY=Math.min(...ys)-1,maxY=Math.max(...ys)+1;
 const s=Math.min(c.width/(maxX-minX+1),c.height/(maxY-minY+1));
 const ox=(c.width-s*(maxX-minX+1))/2,oy=(c.height-s*(maxY-minY+1))/2;
 const pos=(x,y)=>[ox+(x-minX)*s,oy+(maxY-y)*s];
 for(const t of pending){
  const color=cameraTileColors[t.camera_colors?.[0]];
  if(!color)continue;
  const [x,y]=pos(t.x,t.y);g.fillStyle=color;g.fillRect(x,y,s,s);
 }
 for(const t of tiles){
  const [x,y]=pos(t.x,t.y);
  const color=cameraTileColors[t.camera_colors?.[0]];
  g.fillStyle=color||['#313943','#050505','#bfc4cc','#205ba8'][t.A];g.fillRect(x,y,s,s);
  g.strokeStyle=t.D?'#ff5a5a':'#66707c';g.lineWidth=1;g.setLineDash([]);g.strokeRect(x,y,s,s);
  const edges={N:[x,y,x+s,y],S:[x,y+s,x+s,y+s],W:[x,y,x,y+s],E:[x+s,y,x+s,y+s]};
  for(const d of ['E','W','S','N']){
   if(t.known[d]&&t[d]===0)continue;
   g.setLineDash(t.known[d]?[]:[3,5]);g.strokeStyle=t.known[d]?'#fff':'#78828e';g.lineWidth=t.known[d]?4:1;
   const a=edges[d];g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(a[2],a[3]);g.stroke();
  }
  g.setLineDash([]);g.fillStyle=(['blue','black'].includes(t.camera_colors?.[0])||!(color||t.A===2))?'#eee':'#111';g.font=`${Math.max(8,s*.14)}px sans-serif`;
  g.fillText(`${t.x},${t.y}`,x+s*.1,y+s*.3);g.fillText(`B${t.B} C${t.C}`,x+s*.1,y+s*.75);
  if(t.silver_tile){g.textAlign='right';g.fillText('CP',x+s*.9,y+s*.3);g.textAlign='left';}
 }
 const [x,y]=pos(p.x,p.y);g.setLineDash([]);g.strokeStyle='#4de2ff';g.lineWidth=3;
 const cx=x+s/2,cy=y+s/2,r=s*.27;
 g.beginPath();g.arc(cx,cy,r,0,Math.PI*2);g.fillStyle='#10252fee';g.fill();g.stroke();
 const radians=p.angle_deg*Math.PI/180;
 const v=[Math.sin(radians),-Math.cos(radians)];
 const tipX=cx+v[0]*r*.72,tipY=cy+v[1]*r*.72;
 g.beginPath();g.moveTo(cx-v[0]*r*.55,cy-v[1]*r*.55);g.lineTo(tipX,tipY);
 g.moveTo(tipX-v[0]*r*.4-v[1]*r*.3,tipY-v[1]*r*.4+v[0]*r*.3);
 g.lineTo(tipX,tipY);g.lineTo(tipX-v[0]*r*.4+v[1]*r*.3,tipY-v[1]*r*.4-v[0]*r*.3);g.stroke();
 const retryTile=data.heading_confirmation?.next_tile;
 const retryTarget=Array.isArray(retryTile)?' / 次のタイル ('+retryTile.join(',')+')':'';
 const status=p.heading_status==='CHECKPOINT_RETRY'?'復帰先の中央に置き、赤で自動旋回'+retryTarget:`${p.heading_status} / tile=${data.tile_size_mm/10}cm`;
 document.getElementById('pose').textContent=`(${p.x},${p.y}) ${p.heading} / ${p.angle_deg.toFixed(1)}° / ${status}`;
 mapRevision=data.revision;
 }
 const turn=await(await fetch('/turn/state',{cache:'no-store'})).json();
 if(turn.revision!==turnRevision){
  const keys=['before','expected','after'];
  for(const key of keys){
   const image=document.getElementById('turn-'+key);
   image.hidden=!turn.images.includes(key);
   if(!image.hidden)image.src='/turn/'+key+'.jpg?r='+turn.revision;
  }
  saveTurn.disabled=!keys.every(key=>turn.images.includes(key));
  turnRevision=turn.revision;
 }
 document.getElementById('turn-error').textContent=turn.message+' / '+(turn.error_deg===null?'角度差: 未判定':`角度差: ${turn.error_deg.toFixed(1)}°`);
 document.getElementById('next-action').textContent='次の動作: '+(turn.next_action||'待機中');
 const battEl=document.getElementById('motor-battery');
 const battText=document.getElementById('motor-battery-text');
 const battFill=document.getElementById('motor-battery-fill');
 if(battEl&&battText&&battFill){
  const v=turn.motor_voltage_v;
  const pct=turn.motor_battery_pct;
  const ah=turn.motor_battery_ah;
  const capAh=turn.motor_battery_capacity_ah;
  const cells=turn.motor_battery_cells;
  if(v===null||v===undefined||ah===null||ah===undefined){
   battText.textContent='モーターバッテリー --.---A';
   battFill.style.width='0%';
   battEl.className='motor-battery offline';
   battEl.title='モーター用バッテリー残量目安';
  }else{
   const pNum=pct===null||pct===undefined?0:Math.max(0,Math.min(100,Number(pct)));
   battText.textContent=`モーターバッテリー ${Number(ah).toFixed(3)}A`;
   battFill.style.width=`${pNum}%`;
   battEl.className='motor-battery'+(pNum<15?' critical':(pNum<35?' low':''));
   const capLabel=capAh?` / ${Number(capAh).toFixed(3)}A基準`:'';
   battEl.title=`モーター用バッテリー 残量${pNum}%${capLabel}`;
  }
 }
 }catch(e){document.getElementById('pose').textContent='Map: '+e.message;}
 setTimeout(drawMap,300);
}drawMap();
</script>"""

    @app.get("/map.json")
    async def map_snapshot():
        nonlocal map_json_key, map_json
        with tile_map.lock:
            key = (id(tile_map), tile_map.revision)
            if key != map_json_key:
                map_json = json.dumps(tile_map.snapshot())
                map_json_key = key
            payload = map_json
        return Response(content=payload, media_type="application/json",
                        headers={"Cache-Control": "no-store"})

    @app.get("/color/state")
    async def color_state():
        payload = color_camera.snapshot() if color_camera else None
        if payload is not None and blue_tracker is not None:
            payload["blue"] = blue_tracker.snapshot()
        if payload is not None and red_tracker is not None:
            payload["red"] = red_tracker.snapshot()
        return Response(content=json.dumps(payload),
                        media_type="application/json", headers={"Cache-Control": "no-store"})

    @app.get("/letters/state")
    async def letter_state():
        payload = {side: camera.snapshot() for side, camera in (letter_cameras or {}).items()}
        return Response(content=json.dumps(payload, ensure_ascii=False),
                        media_type="application/json", headers={"Cache-Control": "no-store"})

    @app.get("/blue/state")
    async def blue_state():
        payload = blue_tracker.snapshot() if blue_tracker is not None else None
        if payload is not None and color_camera is not None:
            cam = color_camera.snapshot()
            payload["camera_blue_coverage_ratio"] = cam.get("blue_coverage_ratio", 0.0)
            payload["camera_blue_active"] = cam.get("blue_active", False)
        return Response(content=json.dumps(payload),
                        media_type="application/json", headers={"Cache-Control": "no-store"})

    @app.get("/color.jpg")
    async def color_image():
        if color_camera is not None:
            with color_camera.lock:
                frame = color_camera.frame
            if frame is not None:
                return Response(content=frame, media_type="image/jpeg", headers={"Cache-Control": "no-store"})
        return Response(status_code=404, headers={"Cache-Control": "no-store"})

    @app.get("/turn/state")
    async def turn_state():
        return Response(content=json.dumps(view.turn_snapshot()), media_type="application/json",
                        headers={"Cache-Control": "no-store"})

    @app.get("/turn/{name}.jpg")
    async def turn_image(name: str):
        with view.lock:
            frame = view.turn_frames.get(name, view.frame)
        return Response(content=frame or b"", media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})

    @app.get("/lcd.jpg")
    async def lcd_snapshot(mode: str = "web"):
        if mode not in ("web", "lidar", "map", "turn"):
            return Response(content=b"invalid mode", status_code=400)
        frame = render_lcd_content(view, mode, 0.0)
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
        return Response(content=encoded.tobytes() if ok else b"",
                        media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/snapshot.jpg")
    async def snapshot():
        frame = view.get()
        return Response(content=frame or b"", media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/download/wall-lidar.jsonl")
    def download_wall_log():
        headers = {"Cache-Control": "no-store"}
        if wall_log is None:
            return Response(status_code=404, headers=headers)
        lines, dropped = wall_log.snapshot()
        if not lines:
            return Response(status_code=404, headers=headers)
        filename = f"{Path(wall_log.filename).stem}-{time.time_ns()}.jsonl"
        headers["Content-Disposition"] = f'attachment; filename="{filename}"'
        headers["X-Wall-Log-Dropped"] = str(dropped)
        return StreamingResponse(iter(lines), media_type="application/x-ndjson", headers=headers)

    @app.get("/download/{name}.jpg")
    def download_image(name: str):
        headers = {"Cache-Control": "no-store"}
        frame = None
        if name == "lidar":
            frame = view.get()
        elif name == "camera" and color_camera is not None:
            with color_camera.lock:
                frame = color_camera.frame
        elif name == "turn":
            with view.lock:
                frames = tuple(view.turn_frames.get(key) for key in ("before", "expected", "after"))
            if all(frames):
                images = [cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                          for data in frames]
                if all(image is not None for image in images):
                    ok, encoded = cv2.imencode(".jpg", cv2.hconcat(images),
                                               [cv2.IMWRITE_JPEG_QUALITY, 90])
                    if ok:
                        frame = encoded.tobytes()
        if not frame:
            return Response(status_code=404, headers=headers)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        headers["Content-Disposition"] = f'attachment; filename="ms200-{name}-{stamp}.jpg"'
        return Response(content=frame, media_type="image/jpeg", headers=headers)

    @app.get("/download/log")
    def download_log():
        headers = {"Cache-Control": "no-store"}
        active_logger = run_logger if run_logger is not None else _ACTIVE_RUN_LOGGER
        if active_logger is None:
            return Response(status_code=404, headers=headers)
        lines = active_logger.snapshot()
        if not lines:
            return Response(status_code=404, headers=headers)
        headers["Content-Disposition"] = f'attachment; filename="{active_logger.filename}"'
        return StreamingResponse(iter(lines), media_type="application/x-ndjson", headers=headers)

    def frames():
        previous = None
        while True:
            frame = view.get()
            if frame is not None and frame != previous:
                previous = frame
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n"
            time.sleep(1 / WEB_FPS)

    @app.get("/stream")
    async def stream():
        return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame")

    @app.get("/lcd.png")
    async def lcd_preview():
        """LCDへ表示するのと全く同じ保存画像（ブラウザで動作確認用）。"""
        try:
            body = LCD_MIRROR_PATH.read_bytes()
        except OSError:
            return Response(status_code=503, content=b"LCD preview not ready")
        return Response(content=body, media_type="image/png",
                        headers={"Cache-Control": "no-store"})

    # ポートを事前に確保してからUvicornを起動する。起動時のbind競合を防ぎ、
    # 8000が他アプリで使われている場合は8001..8010へ順にフォールバックする。
    listener = None
    chosen_port = None
    for candidate in range(port, min(port + 10, 65535) + 1):
        trial = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            trial.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            trial.bind(("0.0.0.0", candidate))
            trial.listen(128)
        except OSError as exc:
            trial.close()
            if exc.errno == errno.EADDRINUSE:
                print(f"[WEB] port {candidate} は使用中。次のポートを試します。")
                continue
            raise RuntimeError(f"Webポート{candidate}を確保できません: {exc}") from exc
        listener = trial
        chosen_port = candidate
        break
    if listener is None:
        raise RuntimeError(
            f"Web用ポート{port}〜{min(port + 10, 65535)}がすべて使用中です。"
            " sudo ss -ltnp | grep ':800' で確認してください。"
        )

    assert chosen_port is not None
    server = uvicorn.Server(uvicorn.Config(app, host="0.0.0.0", port=chosen_port,
                                          log_level="warning"))
    server.actual_port = chosen_port
    thread = threading.Thread(target=server.run, kwargs={"sockets": [listener]},
                              name="web", daemon=True)
    try:
        thread.start()
        deadline = time.monotonic() + 5.0
        while not server.started:
            if not thread.is_alive():
                raise RuntimeError(f"Webサーバーを起動できません: port={chosen_port}")
            if time.monotonic() >= deadline:
                server.should_exit = True
                raise RuntimeError(f"Webサーバー起動タイムアウト: port={chosen_port}")
            time.sleep(0.05)
    except BaseException:
        listener.close()
        raise
    if chosen_port != port:
        print(f"[WEB] {port}が使用中のため{chosen_port}へ切り替えました。")
    print(f"[WEB] Web画面: http://<Raspberry PiのIP>:{chosen_port}/")
    server.robot_thread = thread  # 緊急再起動時に旧Webサーバーの終了を確認する
    return server

def wait_for_lidar(lidar: MS200) -> None:
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if lidar.error:
            raise RuntimeError(f"LiDAR受信エラー: {lidar.error}")
        scan = lidar.snapshot()
        if len(scan.points) >= 120 and time.monotonic() - scan.timestamp < 0.3:
            print(f"LiDAR ready: {len(scan.points)} points")
            return
        time.sleep(0.05)
    raise RuntimeError("LiDARデータを5秒以内に取得できません")


def check_lidar(lidar: MS200, scan: Scan) -> None:
    if lidar.error:
        raise RuntimeError(f"LiDAR受信エラー: {lidar.error}")
    if time.monotonic() - scan.timestamp > LIDAR_STALE_SECONDS:
        raise RuntimeError("LiDARデータが停止しました")


def render(
    lidar: MS200,
    view: SharedView,
    travelled_mm: float,
    command: str,
) -> tuple[
    Optional[float],
    Optional[float],
    Optional[float],
    Optional[float],
    Optional[float],
]:
    scan = lidar.snapshot()
    check_lidar(lidar, scan)
    (
        frame,
        _,
        front_clearance,
        left_clearance,
        right_clearance,
        left_ahead,
        right_ahead,
    ) = process_and_render(scan, travelled_mm, command, render_images=view.image_output_enabled)
    view.update(frame)
    return (
        front_clearance,
        left_clearance,
        right_clearance,
        left_ahead,
        right_ahead,
    )


def choose_turn_at_front_wall(
    lidar: MS200,
    view: SharedView,
    travelled_mm: float,
    stopping: threading.Event,
    decision_seconds: float,
) -> tuple[str, int, bool, bool]:
    """停止中だけ左右壁を複数回観測し、今回の旋回を一度だけ決める。"""
    deadline = time.monotonic() + decision_seconds
    frames = 0
    left_hits = 0
    right_hits = 0

    while not stopping.is_set() and time.monotonic() < deadline:
        _, left, right, _, _ = render(
            lidar,
            view,
            travelled_mm,
            "STOP: CHECK LEFT / RIGHT",
        )
        frames += 1
        left_hits += int(left is not None)
        right_hits += int(right is not None)
        time.sleep(RENDER_INTERVAL_SECONDS)

    required_hits = max(1, math.ceil(frames * SIDE_WALL_VOTE_RATIO))
    left_wall = left_hits >= required_hits
    right_wall = right_hits >= required_hits

    if left_wall and right_wall:
        return "LEFT", 180, left_wall, right_wall
    if not left_wall:
        # 左右とも開いている場合も、指定どおり左を優先する。
        return "LEFT", 90, left_wall, right_wall
    return "RIGHT", 90, left_wall, right_wall




def estimate_lidar_rotation_deg(
    reference_lines: HoughScan,
    current_scan: Scan,
    expected_signed_deg: float,
) -> tuple[Optional[float], float, int]:
    """エンコーダー予測から回したHough直線と現在のHough直線を照合する。"""
    expected = rotate_hough_scan(reference_lines, expected_signed_deg)
    current = capture_hough_scan(current_scan)
    diagnostics = {}
    delta = small_rotation_angle(expected, current, LIDAR_TURN_SEARCH_WINDOW_DEG, diagnostics)
    score = float(diagnostics.get("score_mm", float("inf")))
    if delta is None:
        return None, score, len(current.lines)
    return expected_signed_deg + delta, score, len(current.lines)


def turn_in_place(
    motors: Motors,
    lidar: MS200,
    view: SharedView,
    travelled_mm: float,
    stopping: threading.Event,
    direction: str,
    angle_deg: float,
    power: int,
    counts_per_90: float,
    timeout_seconds: float,
) -> Optional[float]:
    """エンコーダーで範囲を絞り、LiDAR照合で目標角へ合わせて旋回する。"""
    target_counts = counts_per_90 * angle_deg / 90.0
    target_signed_deg = float(angle_deg if direction == "LEFT" else -angle_deg)
    print(
        f"旋回開始: direction={direction}, target={angle_deg} deg, "
        f"encoder_target={target_counts:.0f}, comparison=Hough lines"
    )
    reference_scan = lidar.snapshot()
    check_lidar(lidar, reference_scan)
    reference_lines = capture_hough_scan(reference_scan)
    previous_left, previous_right = motors.encoder_pair()
    accumulated_left = 0.0
    accumulated_right = 0.0
    started = time.monotonic()
    effective_timeout = timeout_seconds * angle_deg / 90.0
    last_render = 0.0
    lidar_rotation: Optional[float] = None
    lidar_score = float("inf")
    lidar_matches = 0
    finish_reason = "ENCODER SAFETY LIMIT"

    if direction == "LEFT":
        left_power, right_power = power, -power
    elif direction == "RIGHT":
        left_power, right_power = -power, power
    else:
        raise ValueError(f"不明な旋回方向: {direction}")

    command = f"TURN {direction} {angle_deg} deg"
    motors.drive(left_power, right_power, force=True)
    try:
        while not stopping.is_set():
            now = time.monotonic()
            if now - started > effective_timeout:
                raise RuntimeError(
                    f"{direction} {angle_deg}度旋回が"
                    f"{effective_timeout:.1f}秒以内に完了しません"
                )

            current_left, current_right = motors.encoder_pair()
            accumulated_left += abs(signed_encoder_delta(current_left, previous_left))
            accumulated_right += abs(signed_encoder_delta(current_right, previous_right))
            previous_left, previous_right = current_left, current_right
            average_counts = (accumulated_left + accumulated_right) / 2.0
            encoder_angle = average_counts / counts_per_90 * 90.0
            expected_signed_deg = encoder_angle if direction == "LEFT" else -encoder_angle

            scan = lidar.snapshot()
            check_lidar(lidar, scan)
            lidar_rotation, lidar_score, lidar_matches = estimate_lidar_rotation_deg(
                reference_lines,
                scan,
                expected_signed_deg,
            )
            # 許容角は停止後の補正要否にだけ使う。通常旋回は目標への到達・通過で終了。
            reached_target = (lidar_rotation is not None and
                              (lidar_rotation if direction == "LEFT" else -lidar_rotation) >= angle_deg)
            if reached_target:
                finish_reason = "LIDAR TARGET REACHED"
                break

            if now - last_render >= RENDER_INTERVAL_SECONDS:
                lidar_text = (
                    "---"
                    if lidar_rotation is None
                    else f"{lidar_rotation:+.0f}deg"
                )
                frame, _, _, _, _, _, _ = process_and_render(
                    scan,
                    travelled_mm,
                    f"{command} "
                    f"ENC={encoder_angle:.0f} LIDAR={lidar_text}",
                    render_images=view.image_output_enabled,
                )
                view.update(frame)
                last_render = now

            # LiDAR照合が成立しない環境では、較正済みエンコーダー値で停止する。
            if lidar_rotation is None and average_counts >= target_counts:
                finish_reason = "ENCODER FALLBACK"
                break

            # 照合不能や環境の対称性があっても回り続けないための最終安全限界。
            if average_counts >= target_counts * TURN_ENCODER_SAFETY_RATIO:
                break
            stopping.wait(0.02)
    finally:
        motors.stop(force=True)

    print(
        f"旋回完了: direction={direction}, angle={angle_deg}, "
        f"reason={finish_reason}, "
        f"encoder={((accumulated_left + accumulated_right) / 2.0):.0f}/{target_counts:.0f}, "
        f"lidar={lidar_rotation}, score={lidar_score:.3f}, matches={lidar_matches}"
    )
    return lidar_rotation


def wait_after_turn(
    lidar: MS200,
    view: SharedView,
    stopping: threading.Event,
    seconds: float,
) -> None:
    """旋回前の古い点群が消えるまで停止し、新しい向きの画面を更新する。"""
    deadline = time.monotonic() + seconds
    next_render = 0.0
    while not stopping.is_set() and time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_render:
            render(lidar, view, 0.0, "TURN COMPLETE: LIDAR REFRESH")
            next_render = time.monotonic() + 0.20
        stopping.wait(max(0.0, min(0.02, deadline - time.monotonic())))








def small_rotation_angle(reference, current, search_degrees: int = 35,
                         diagnostics: Optional[dict] = None) -> Optional[float]:
    """Hough線分だけを回転・位置照合し、想定直線と実測直線の角度差を返す。"""
    original = capture_hough_scan(reference)
    observed = capture_hough_scan(current)
    if diagnostics is not None:
        diagnostics.clear()
        diagnostics.update(reference_lines=len(original.lines), current_lines=len(observed.lines),
                           source="HOUGH_LINES")
    ref_points = sample_hough_lines(original)
    cur_points = sample_hough_lines(observed)
    if len(ref_points) < 12 or len(cur_points) < 12:
        if diagnostics is not None:
            diagnostics["reason"] = "比較できるHough直線が不足"
        return None
    ref_distance = cv2.distanceTransform(255 - hough_line_image(original), cv2.DIST_L2, 3)
    cur_distance = cv2.distanceTransform(255 - hough_line_image(observed), cv2.DIST_L2, 3)
    center = float(SOURCE_SIZE // 2)
    candidates = {}

    def evaluate(angle):
        radians = math.radians(angle)
        rotation = np.array([[math.cos(radians), -math.sin(radians)],
                             [math.sin(radians), math.cos(radians)]])
        rotated = (ref_points - center) @ rotation.T + center
        best = (float("inf"), 0.0, 0.0, 0.0)
        # バンプによる中心移動を角度差と混同しないよう、各軸±60mmを同時探索。
        for tx in (-36.0, -18.0, 0.0, 18.0, 36.0):
            for ty in (-36.0, -18.0, 0.0, 18.0, 36.0):
                shift = np.array([tx, ty])
                forward = np.rint(rotated + shift).astype(int)
                reverse = np.rint((cur_points - center - shift) @ rotation + center).astype(int)
                valid_f = np.all((forward >= 0) & (forward < SOURCE_SIZE), axis=1)
                valid_r = np.all((reverse >= 0) & (reverse < SOURCE_SIZE), axis=1)
                if valid_f.sum() < len(ref_points) * 0.4 or valid_r.sum() < len(cur_points) * 0.4:
                    continue
                f, r = forward[valid_f], reverse[valid_r]
                errors = np.concatenate((cur_distance[f[:, 1], f[:, 0]],
                                         ref_distance[r[:, 1], r[:, 0]]))
                coverage = float(np.mean(errors <= 6.0))
                clipped = np.sort(np.minimum(errors, 25.0))
                score = float(np.mean(clipped[:max(1, int(len(clipped) * 0.6))]))
                score += 4.0 * (1.0 - coverage)
                if score < best[0]:
                    best = (score, coverage, tx, ty)
        candidates[int(angle)] = best

    for angle in range(-search_degrees, search_degrees + 1, 3):
        evaluate(angle)
    # 粗探索の最良候補の周囲だけを1度刻みで調べる。
    coarse = min(candidates, key=lambda a: candidates[a][0])
    for angle in range(max(-search_degrees, coarse - 3), min(search_degrees, coarse + 3) + 1):
        evaluate(angle)
    angle = min(candidates, key=lambda a: candidates[a][0])
    score, coverage, tx, ty = candidates[angle]
    alternatives = [value[0] for a, value in candidates.items() if abs(a - angle) >= 12]
    margin = min(alternatives) - score if alternatives else 0.0
    if diagnostics is not None:
        diagnostics.update(best_angle=angle, score_mm=round(score * REAL_SIZE_MM / SOURCE_SIZE, 2),
                           coverage=round(coverage, 3),
                           translation_mm=[round(tx * REAL_SIZE_MM / SOURCE_SIZE, 1),
                                           round(ty * REAL_SIZE_MM / SOURCE_SIZE, 1)],
                           alternative_margin_mm=round(margin * REAL_SIZE_MM / SOURCE_SIZE, 2))
    if abs(angle) >= search_degrees - 1:
        if diagnostics is not None:
            diagnostics["reason"] = "最良角度が探索範囲の端にあり未確定"
        return None
    if not math.isfinite(score) or score > 8.0 or coverage < 0.45:
        if diagnostics is not None:
            diagnostics["reason"] = "Hough直線の一致不足"
        return None
    if margin < 0.6:
        # 再測定はせず、同程度に一致する有力候補だけの中央値を採用する。
        # 最良角付近だけ細かく探索しているため、他の候補付近も同じ1度刻みに揃える。
        promising = [a for a, value in candidates.items()
                     if math.isfinite(value[0]) and value[0] <= score + 0.6
                     and value[1] >= 0.45 and abs(a) < search_degrees - 1]
        for a in promising:
            for refined in range(max(-search_degrees + 2, a - 2),
                                 min(search_degrees - 2, a + 2) + 1):
                if refined not in candidates:
                    evaluate(refined)
        best_score = min(value[0] for a, value in candidates.items()
                         if math.isfinite(value[0]) and value[1] >= 0.45
                         and abs(a) < search_degrees - 1)
        eligible = sorted(a for a, value in candidates.items()
                          if math.isfinite(value[0]) and value[0] <= min(8.0, best_score + 0.6)
                          and value[1] >= 0.45 and abs(a) < search_degrees - 1)
        angle = float(np.median(eligible))
        if diagnostics is not None:
            diagnostics.update(selection="CANDIDATE_MEDIAN", candidate_angles_deg=eligible,
                               selected_angle_deg=angle)
        print(f"HOUGH: 角度候補が複数のため中央値を採用: {angle:+.1f} deg; candidates={eligible}")
    elif diagnostics is not None:
        diagnostics.update(selection="BEST_SCORE", selected_angle_deg=float(angle))
    return float(angle)


def front_turn_ready(lidar: MS200, stop_command_mm: float) -> bool:
    """処理後Houghの前壁が通常の旋回開始距離にあるか。生点群は使わない。"""
    scan = lidar.snapshot()
    check_lidar(lidar, scan)
    distance, _ = front_wall_measurement(capture_hough_scan(scan).lines, stop_command_mm)
    return distance is not None and distance <= stop_command_mm


def align_before_forward(motors: Motors, lidar: MS200, view: SharedView,
                         stopping: threading.Event, power: int,
                         stop_command_mm: float = STOP_COMMAND_CLEARANCE_MM) -> bool:
    """記録方位を目標とし、推定車体角との差をLiDAR閉ループで補正する。"""
    target = float(tile_map.heading * 90)
    estimated = tile_map.heading_angle_deg
    error = (target - estimated + 180.0) % 360.0 - 180.0
    # モーターの最小回転量より小さい誤差を追い込まない。
    if abs(error) <= INITIAL_HEADING_TOLERANCE_DEG:
        return True
    if front_turn_ready(lidar, stop_command_mm):
        motors.stop(force=True)
        print("ALIGN: 前壁が旋回距離内のため単独補正を省略。次の旋回へ角度差を反映")
        view.set_turn_message("前壁が近いため先行補正なし。次の旋回で角度を補正")
        return True
    try:
        for attempt in range(14):
            if stopping.is_set():
                return False
            error = (target - estimated + 180.0) % 360.0 - 180.0
            print(f"ALIGN TO HEADING: target={target:.0f}, estimated={estimated:.1f}, "
                  f"error={error:+.1f} deg, attempt={attempt + 1}")
            if abs(error) <= TURN_ALIGN_TOLERANCE_DEG:
                with tile_map.lock:
                    # 目標値を代入して合わせたことにせず、実測の残差をそのまま残す。
                    tile_map.heading_angle_deg = estimated
                    tile_map.heading_status = "ALIGNED"
                    tile_map.save()
                return True

            motors.stop(force=True)
            reference = lidar.snapshot()
            check_lidar(lidar, reference)
            # target/estimatedは時計回り正。実機の右旋回は左輪負・右輪正。
            signed_left_power = -power if error > 0 else power
            end = time.monotonic() + min(0.10, max(0.035, abs(error) * 0.004))
            motors.drive(signed_left_power, -signed_left_power, force=True)
            try:
                while not stopping.is_set() and time.monotonic() < end:
                    check_lidar(lidar, lidar.snapshot())
                    time.sleep(0.005)
            finally:
                motors.stop(force=True)

            measured_angles = []
            for _ in range(3):
                wait_after_turn(lidar, view, stopping, POINT_LIFETIME_SECONDS + 0.10)
                if stopping.is_set():
                    return False
                current = lidar.snapshot()
                check_lidar(lidar, current)
                delta = small_rotation_angle(reference, current)
                if delta is not None:
                    measured_angles.append(delta)
            if len(measured_angles) < 2 or max(measured_angles) - min(measured_angles) > 4.0:
                with tile_map.lock:
                    tile_map.heading_status = "UNCONFIRMED"
                    tile_map.save()
                print("ALIGN: 補正旋回の実角度を確認できないため前進せず停止")
                return False
            delta = float(np.median(measured_angles))
            estimated = (estimated - delta) % 360.0
            with tile_map.lock:
                tile_map.heading_angle_deg = estimated
                tile_map.heading_confirmation = {
                    "source": "LIDAR_ALIGNMENT", "target_heading_deg": target,
                    "measured_delta_deg": delta, "estimated_body_angle_deg": estimated,
                }
                tile_map.save()
            # 次のパルス前に、目標方位との残差を再計算する。
        print("ALIGN: 記録方位への角度補正が収束しないため前進せず停止")
        return False
    finally:
        motors.stop(force=True)


def expected_turn_scan(reference, rotation_deg: float) -> HoughScan:
    """抽出済みHough直線を回転。想定画像へ再度の前処理は適用しない。"""
    return rotate_hough_scan(capture_hough_scan(reference), rotation_deg)


def correct_once_by_encoder(motors: Motors, lidar: MS200,
                            stopping: threading.Event, residual: float,
                            power: int, counts_per_90: float,
                            timeout_seconds: float) -> Optional[float]:
    """1回のLiDAR測定角を、10ms監視＋微小空走先読みでエンコーダー回し切りする。"""
    target_counts = abs(residual) / 90.0 * counts_per_90
    coast_lead_counts = min(target_counts * 0.25, 22.0 if abs(residual) <= 8.0 else 38.0)
    stop_threshold = max(8.0, target_counts - coast_lead_counts)
    previous_left, previous_right = motors.encoder_pair()
    accumulated = 0.0
    # 残差が負なら左旋回不足。左輪正・右輪負で不足を補う。
    left_power = power if residual < 0 else -power
    deadline = time.monotonic() + timeout_seconds * max(1.0, abs(residual) / 90.0)
    motors.drive(left_power, -left_power, force=True, scaled=False)
    try:
        while not stopping.is_set():
            check_lidar(lidar, lidar.snapshot())
            if time.monotonic() >= deadline:
                print("TURN SINGLE: エンコーダー補正がタイムアウトしたため停止")
                return None
            left, right = motors.encoder_pair()
            accumulated += (
                abs(signed_encoder_delta(left, previous_left))
                + abs(signed_encoder_delta(right, previous_right))
            ) / 2.0
            previous_left, previous_right = left, right
            if accumulated >= stop_threshold:
                motors.stop(force=True)
                stopping.wait(0.04)
                if not stopping.is_set():
                    final_left, final_right = motors.encoder_pair()
                    accumulated += (
                        abs(signed_encoder_delta(final_left, previous_left))
                        + abs(signed_encoder_delta(final_right, previous_right))
                    ) / 2.0
                magnitude = accumulated / counts_per_90 * 90.0
                return magnitude if residual < 0 else -magnitude
            stopping.wait(0.01)
        return None
    finally:
        motors.stop(force=True)


def align_to_expected_scan(motors: Motors, lidar: MS200, view: SharedView,
                           stopping: threading.Event, expected: HoughScan,
                           expected_rotation: float, power: int,
                           counts_per_90: float = TURN_90_ENCODER_COUNTS * TURN_90_SCALE,
                           timeout_seconds: float = TURN_TIMEOUT_SECONDS,
                           stop_command_mm: float = STOP_COMMAND_CLEARANCE_MM, *,
                           verify_uturn: bool = False) -> bool:
    """旋回後に新鮮なHough点群を複数回照合し、必要なら少しずつ再補正。

    角度の2回測定が食い違う場合には誤旋回を防ぐため補正しない。
    Uターンでは予測との照合が成立し、許容角に入るまで前進を許可しない。
    """
    motors.stop(force=True)
    if stopping.is_set():
        return False
    target_heading = float(tile_map.heading * 90)
    max_passes = UTURN_ALIGN_MAX_PASSES if verify_uturn else TURN_ALIGN_MAX_PASSES
    search = UTURN_HOUGH_SEARCH_DEG if verify_uturn else 24
    trusted_error = UTURN_MAX_TRUSTED_ERROR_DEG if verify_uturn else TURN_ALIGN_MAX_TRUSTED_ERROR_DEG
    for attempt in range(max_passes + int(verify_uturn)):
        if stopping.is_set():
            return False
        samples = []
        diagnostics = []
        near_wall = False
        for _ in range(2):
            stopping.wait(POINT_LIFETIME_SECONDS + 0.05)
            if stopping.is_set():
                return False
            scan = lidar.snapshot()
            check_lidar(lidar, scan)
            measured = capture_hough_scan(scan)
            view.update_turn_scan("after", measured)
            front, _ = front_wall_measurement(measured.lines, stop_command_mm)
            if front is not None and front <= stop_command_mm:
                near_wall = True
                if not verify_uturn:
                    break
            detail = {}
            error = small_rotation_angle(expected, measured, search_degrees=search,
                                         diagnostics=detail)
            diagnostics.append(detail)
            # 候補があっても一致率・平均残差が悪い画像では角度を採用しない。
            confidence_ok = (detail.get("coverage", 1.0) >= 0.55 and
                             detail.get("score_mm", 0.0) <= 12.0)
            if error is not None and confidence_ok:
                samples.append(float(error))
        if near_wall and not verify_uturn:
            view.set_turn_message("旋回後: 正面障害物が近いため追加旋回を省略")
            return True
        if len(samples) != 2:
            if verify_uturn:
                print(f"[UTURN CHECK] Hough照合不足: {diagnostics}")
                view.set_turn_message("Uターン待機: 予測と実測の照合が不十分")
                return False
            with tile_map.lock:
                tile_map.heading_status = "ENCODER_ONLY_HOUGH_UNAVAILABLE"
                tile_map.heading_confirmation = {
                    "source": "ENCODER_FALLBACK", "measurements_deg": samples,
                    "reason": "Hough点群不足/マッチング不成立",
                }
                tile_map.save()
            print(f"[TURN ALIGN] Hough不足、旋回補正を省略: {diagnostics}")
            view.set_turn_message("Hough不足: エンコーダ旋回で続行")
            return not stopping.is_set()
        if abs(samples[0] - samples[1]) > TURN_ALIGN_MEASUREMENT_SPREAD_DEG:
            print(f"[TURN ALIGN] 測定値不一致、追加旋回を省略: {samples}")
            if verify_uturn:
                view.set_turn_message("Uターン待機: LiDARの2回の角度が不一致")
                return False
            view.set_turn_message("旋回後: LiDAR角度が不安定、補正省略")
            return not stopping.is_set()
        residual = float(np.median(samples))
        print(f"[TURN ALIGN] pass={attempt+1}, residual={residual:+.2f}° samples={samples}")
        with view.lock:
            view.turn_error_deg = residual
        if verify_uturn:
            aligned = (abs(residual) < FORWARD_ALIGN_TRIGGER_DEG if attempt == 0
                       else abs(residual) <= FORWARD_ALIGN_RESUME_DEG)
            if aligned:
                view.set_turn_message(f"Uターン確認: 予測との差 {residual:+.1f}°")
                return True
            if near_wall or attempt == max_passes or abs(residual) > trusted_error:
                view.set_turn_message(f"Uターン待機: 予測との差 {residual:+.1f}°を補正できず")
                return False
        elif abs(residual) <= TURN_ALIGN_TOLERANCE_DEG:
            with tile_map.lock:
                tile_map.heading_status = "HOUGH_VERIFIED"
                tile_map.heading_angle_deg = target_heading
                tile_map.heading_confirmation = {
                    "source": "HOUGH_MULTI_VERIFIED", "residual_deg": residual,
                    "samples_deg": samples, "passes": attempt+1,
                }
                tile_map.save()
            view.set_turn_message(f"旋回角度確認: 誤差{residual:+.1f}°")
            return True
        if abs(residual) > trusted_error:
            print(f"[TURN ALIGN] 疑わしい大角度差 {residual:+.1f}° / 補正は行わない")
            view.set_turn_message("角度差が大きすぎて未確定、エンコーダ値を採用")
            return not stopping.is_set()
        step = float(np.clip(residual, -TURN_ALIGN_MAX_STEP_DEG,
                             TURN_ALIGN_MAX_STEP_DEG))
        applied = correct_once_by_encoder(
            motors, lidar, stopping, step, power, counts_per_90, timeout_seconds)
        if applied is None:
            view.set_turn_message("角度補正のモーター異常により停止")
            return False
        print(f"[TURN ALIGN] 補正 {applied:+.2f}°, 再測定")
        view.set_turn_message(f"旋回再補正: {applied:+.1f}° → 再測定")
    # 再測定が収束しなければ次へ盲目的な大旋回をしない。
    view.set_turn_message("旋回後: 補正回数上限。以降はエンコーダ推定で継続")
    with tile_map.lock:
        tile_map.heading_status = "HOUGH_CORRECTION_UNCONFIRMED"
        tile_map.save()
    return not stopping.is_set()


def forward_wall_angle(scan: Scan, fallback: Optional[tuple] = None) -> tuple[Optional[float], dict]:
    """車体付近の側壁で傾きを測り、遠方の側壁測定は補助に使う。"""
    result = pipeline_for_scan(scan)
    center = SOURCE_SIZE // 2
    candidates = []
    for x1, y1, x2, y2 in result.lines + result.recovered_side_lines:
        dx, dy = x2 - x1, y2 - y1
        if abs(dy) < HOUGH_MIN_LINE_LENGTH:
            continue
        angle = math.degrees(math.atan(-dx / dy))
        if abs(angle) > 40.0 or not min(y1, y2) <= center <= max(y1, y2):
            continue
        x_at_center = x1 + dx * (center - y1) / dy
        distance = abs(x_at_center - center) * REAL_SIZE_MM / SOURCE_SIZE
        if ROBOT_RADIUS_MM + 20.0 <= distance <= RUN_DISTANCE_MM:
            candidates.append((distance, angle))
    if candidates:
        nearest, angle = min(candidates)
        agreeing = [value for distance, value in candidates
                    if distance <= nearest + 60.0 and abs(value-angle) <= 5.0]
        return float(np.median(agreeing)), {"source": "LOCAL_SIDE_HOUGH", "count": len(agreeing)}
    return fallback if fallback is not None else measure_sidewall_parallel_unlimited(scan)


def measure_sidewall_parallel_unlimited(scan: Scan) -> tuple[Optional[float], dict]:
    """全距離の生LiDAR点群から側壁の角度を求める（Hough直線数に依存しない）。

    角度は、壁の x = m*y+b の atan(m)。正なら車体は壁に対して左へ傾き、
    右旋回で平行になる。LiDARの物理的な有効距離以上の推定はしない。
    """
    diagnostics: dict = {"source": "RAW_LIDAR_ALL_VALID_RANGES", "sides": {}}
    if len(scan.points) < TILE_PARALLEL_MIN_INLIERS:
        diagnostics["reason"] = "側壁推定に十分なLiDAR点群がない"
        return None, diagnostics
    polar = np.asarray(scan.points, dtype=np.float32)
    mask = np.isfinite(polar[:, 0]) & np.isfinite(polar[:, 1]) & (polar[:, 1] > 0)
    valid = polar[mask]
    if len(valid) < TILE_PARALLEL_MIN_INLIERS:
        diagnostics["reason"] = "有効距離の点群が少ない"
        return None, diagnostics
    xy = polar_to_xy(valid)
    # 距離上限(MAX_DISTANCE_MM/REAL_SIZE_MM)は意図的に適用しない。
    estimates: list[tuple[float, int, float, str]] = []
    rng = np.random.default_rng(20261024)
    for side_name, sign in (("left", -1), ("right", 1)):
        side = xy[xy[:, 0] * sign > ROBOT_RADIUS_MM + 25.0]
        if len(side) > 220:
            side = side[np.linspace(0, len(side)-1, 220, dtype=int)]
        if len(side) < TILE_PARALLEL_MIN_INLIERS:
            diagnostics["sides"][side_name] = "no_points"
            continue
        best = None
        fitted_groups: set[bytes] = set()
        # 水平な前壁や離れた点の偶然の組合せを側壁と誤認しないよう、
        # 壁方向±30度、200mm以上の縦方向スパン、7点以上の支持を要求する。
        for _ in range(min(190, max(90, 3 * len(side)))):
            i, j = rng.integers(0, len(side), 2)
            if i == j:
                continue
            x1, y1 = map(float, side[i]); x2, y2 = map(float, side[j])
            dy = y2 - y1
            if abs(dy) < TILE_PARALLEL_MIN_SPAN_MM:
                continue
            slope = (x2 - x1) / dy
            if abs(slope) > math.tan(math.radians(30.0)):
                continue
            intercept = x1 - slope * y1
            if intercept * sign <= ROBOT_RADIUS_MM + 20.0:
                continue
            residual = np.abs(side[:,0] - (slope * side[:,1] + intercept)) / math.hypot(1.0, slope)
            inside = residual <= TILE_PARALLEL_INLIER_MM
            n = int(inside.sum())
            if n < TILE_PARALLEL_MIN_INLIERS:
                continue
            inliers = side[inside]
            span = float(np.ptp(inliers[:,1]))
            if span < TILE_PARALLEL_MIN_SPAN_MM:
                continue
            group = inside.tobytes()
            if group in fitted_groups:
                continue
            fitted_groups.add(group)
            # 必ず元の生点群に回帰。近い側壁をやや優先するが、最低7点が必要。
            fitted = np.polyfit(inliers[:,1], inliers[:,0], 1)
            slope_refined, intercept_refined = map(float, fitted)
            if abs(slope_refined) > math.tan(math.radians(30.0)):
                continue
            error = float(np.median(np.abs(inliers[:,0] - (slope_refined * inliers[:,1] + intercept_refined))))
            # 強い長い壁を優先し、類似の壁なら近いものを優先。
            merit = n * 2.0 + min(span, 1500.0) / 200.0 - error / 5.0 - abs(intercept_refined) / 500.0
            clearance = abs(intercept_refined) / math.hypot(1.0, slope_refined) - ROBOT_RADIUS_MM
            candidate = (merit, math.degrees(math.atan(slope_refined)), n, span, clearance)
            if best is None or merit > best[0]:
                best = candidate
        if best is None:
            diagnostics["sides"][side_name] = "insufficient_consistent_wall"
            continue
        _, angle, inliers, span, clearance = best
        diagnostics["sides"][side_name] = {
            "angle_deg": round(angle, 2), "inliers": inliers,
            "span_mm": round(span, 1), "clearance_mm": round(clearance, 1),
        }
        estimates.append((angle, inliers, span, side_name))
    if not estimates:
        diagnostics["reason"] = "距離制限なしでも信頼できる側壁が見つからない"
        return None, diagnostics
    if len(estimates) == 2 and abs(estimates[0][0] - estimates[1][0]) > 5.0:
        # 片方が長く強い本壁、もう片方が短い角・出入口ノイズの場合は強い本壁を採用する。
        strong, weak = (estimates[0], estimates[1]) if estimates[0][1] >= estimates[1][1] else (estimates[1], estimates[0])
        if strong[1] >= max(14, int(weak[1] * 1.8)) and strong[2] >= weak[2] * 1.35:
            diagnostics["selected_dominant_side"] = strong[3]
            diagnostics["angle_deg"] = round(strong[0], 2)
            return float(strong[0]), diagnostics
        diagnostics["reason"] = "左右の側壁角度が一致せず未確定"
        return None, diagnostics
    angles = [v[0] for v in estimates]
    weights = [v[1] for v in estimates]
    angle = float(np.average(angles, weights=weights))
    diagnostics["angle_deg"] = round(angle, 2)
    diagnostics["total_inliers"] = int(sum(weights))
    return angle, diagnostics


def measure_orthogonal_wall_angle_unlimited(scan: Scan) -> tuple[Optional[float], dict]:
    """全有効距離の生LiDAR点群から、進行方向に垂直な前後横壁の傾き角を求める。

    前後横壁は y = m*x + b となるため、側壁の x = m_s*y + b_s と符号を揃えた
    angle = atan(-m) を返す（正なら車体が左へ傾き、右旋回で平行になる）。
    """
    diagnostics: dict = {"source": "RAW_LIDAR_UNLIMITED_ORTHOGONAL", "walls": {}}
    if len(scan.points) < TILE_PARALLEL_MIN_INLIERS:
        diagnostics["reason"] = "前後横壁の傾き推定に十分なLiDAR点群がない"
        return None, diagnostics
    polar = np.asarray(scan.points, dtype=np.float32)
    mask = np.isfinite(polar[:, 0]) & np.isfinite(polar[:, 1]) & (polar[:, 1] > ROBOT_RADIUS_MM + 25.0)
    valid = polar[mask]
    if len(valid) < TILE_PARALLEL_MIN_INLIERS:
        diagnostics["reason"] = "有効距離の点群が少ない"
        return None, diagnostics
    xy = polar_to_xy(valid)
    estimates: list[tuple[float, int, float, str]] = []
    rng = np.random.default_rng(20261213)
    for wall_name, sign in (("front", 1), ("rear", -1)):
        zone = xy[xy[:, 1] * sign > ROBOT_RADIUS_MM + 25.0]
        if len(zone) > 260:
            zone = zone[np.linspace(0, len(zone) - 1, 260, dtype=int)]
        if len(zone) < TILE_PARALLEL_MIN_INLIERS:
            diagnostics["walls"][wall_name] = "no_points"
            continue
        best = None
        fitted_groups: set[bytes] = set()
        for _ in range(min(220, max(100, 3 * len(zone)))):
            i, j = rng.integers(0, len(zone), 2)
            if i == j:
                continue
            x1, y1 = map(float, zone[i])
            x2, y2 = map(float, zone[j])
            dx = x2 - x1
            if abs(dx) < TILE_PARALLEL_ORTHOGONAL_MIN_SPAN_MM:
                continue
            slope = (y2 - y1) / dx
            if abs(slope) > math.tan(math.radians(30.0)):
                continue
            intercept = y1 - slope * x1
            if intercept * sign <= ROBOT_RADIUS_MM + 20.0:
                continue
            residual = np.abs(zone[:, 1] - (slope * zone[:, 0] + intercept)) / math.hypot(1.0, slope)
            inside = residual <= TILE_PARALLEL_INLIER_MM
            n = int(inside.sum())
            if n < TILE_PARALLEL_MIN_INLIERS:
                continue
            inliers = zone[inside]
            span = float(np.ptp(inliers[:, 0]))
            if span < TILE_PARALLEL_ORTHOGONAL_MIN_SPAN_MM:
                continue
            group = inside.tobytes()
            if group in fitted_groups:
                continue
            fitted_groups.add(group)
            fitted = np.polyfit(inliers[:, 0], inliers[:, 1], 1)
            slope_refined, intercept_refined = map(float, fitted)
            if abs(slope_refined) > math.tan(math.radians(30.0)):
                continue
            error = float(np.median(np.abs(inliers[:, 1] - (slope_refined * inliers[:, 0] + intercept_refined))))
            if error > 14.0:
                continue
            merit = n * 2.0 + min(span, 1500.0) / 180.0 - error / 4.0 - abs(intercept_refined) / 600.0
            angle = math.degrees(math.atan(-slope_refined))
            candidate = (merit, angle, n, span, abs(intercept_refined) / math.hypot(1.0, slope_refined))
            if best is None or merit > best[0]:
                best = candidate
        if best is None:
            diagnostics["walls"][wall_name] = "insufficient_consistent_wall"
            continue
        _, angle, inliers, span, distance_mm = best
        diagnostics["walls"][wall_name] = {
            "angle_deg": round(angle, 2),
            "inliers": inliers,
            "span_mm": round(span, 1),
            "distance_mm": round(distance_mm, 1),
        }
        estimates.append((angle, inliers, span, wall_name))
    if not estimates:
        diagnostics["reason"] = "無制限距離でも信頼できる前後横壁が見つからない"
        return None, diagnostics
    if len(estimates) == 2 and abs(estimates[0][0] - estimates[1][0]) > 5.0:
        strong, weak = (estimates[0], estimates[1]) if estimates[0][1] >= estimates[1][1] else (estimates[1], estimates[0])
        if strong[1] >= max(12, int(weak[1] * 1.6)):
            diagnostics["selected_dominant_wall"] = strong[3]
            diagnostics["angle_deg"] = round(strong[0], 2)
            diagnostics["total_inliers"] = int(strong[1])
            return float(strong[0]), diagnostics
        diagnostics["reason"] = "前後の横壁角度が一致せず未確定"
        return None, diagnostics
    angles = [v[0] for v in estimates]
    weights = [v[1] for v in estimates]
    angle = float(np.average(angles, weights=weights))
    diagnostics["angle_deg"] = round(angle, 2)
    diagnostics["total_inliers"] = int(sum(weights))
    return angle, diagnostics


def measure_tilt_angle_unlimited(scan: Scan) -> tuple[Optional[float], dict]:
    """全有効距離の生LiDAR点群から側壁と前後横壁を統合して左右の傾き角を求める。"""
    side_angle, side_diag = measure_sidewall_parallel_unlimited(scan)
    orth_angle, orth_diag = measure_orthogonal_wall_angle_unlimited(scan)
    diagnostics: dict = {
        "source": "RAW_LIDAR_UNLIMITED_360_TILT",
        "sidewall": side_diag,
        "orthogonal": orth_diag,
    }
    if side_angle is not None and orth_angle is not None:
        side_w = max(1, int(side_diag.get("total_inliers", 10)))
        orth_w = max(1, int(orth_diag.get("total_inliers", 10)))
        if abs(side_angle - orth_angle) <= 5.0:
            merged = float((side_angle * side_w + orth_angle * orth_w) / (side_w + orth_w))
            diagnostics["mode"] = "sidewall+orthogonal"
            diagnostics["angle_deg"] = round(merged, 2)
            return merged, diagnostics
        # 角度が乖離する場合は支持点数の多い側を採用（同程度なら側壁優先）
        if orth_w >= int(side_w * 1.5):
            diagnostics["mode"] = "orthogonal_dominant"
            diagnostics["angle_deg"] = round(orth_angle, 2)
            return orth_angle, diagnostics
        diagnostics["mode"] = "sidewall_dominant"
        diagnostics["angle_deg"] = round(side_angle, 2)
        return side_angle, diagnostics
    if side_angle is not None:
        diagnostics["mode"] = "sidewall_only"
        diagnostics["angle_deg"] = round(side_angle, 2)
        return side_angle, diagnostics
    if orth_angle is not None:
        diagnostics["mode"] = "orthogonal_only"
        diagnostics["angle_deg"] = round(orth_angle, 2)
        return orth_angle, diagnostics
    diagnostics["reason"] = "無制限距離で側壁・前後横壁のいずれも傾き未確定"
    return None, diagnostics


def estimate_tile_center_unlimited(scan: Scan) -> tuple[dict[str, Optional[float]], dict]:
    """生LiDAR全有効距離から4方向のタイル壁を確認して車体の中心ずれを求める。

    片側壁・未検出・想定タイル幅と合わない測定は採用しない。
    x=右寄り正、y=前寄り正（ロボット座標）。
    """
    xy = polar_to_xy(scan.points[np.isfinite(scan.points[:, 1]) &
                                  np.isfinite(scan.points[:, 0]) &
                                  (scan.points[:, 1] > 0)])
    distances: dict[str, float] = {}
    diagnostics: dict = {"source": "RAW_LIDAR_ALL_VALID_RANGES", "walls": {}}
    for name, axis, sign in (("right", 0, 1), ("left", 0, -1),
                             ("front", 1, 1), ("back", 1, -1)):
        if not len(xy):
            continue
        along = xy[:, axis] * sign
        cross = xy[:, 1 - axis]
        candidate = (np.abs(cross) <= 120) & (along >= 65) & (along <= 285)
        v = along[candidate]
        t = cross[candidate]
        if len(v) < 6:
            continue
        # 遠方や近隣別タイルの壁ではなく、最も近い安定平面を測定する。
        nearest = float(np.quantile(v, 0.17))
        inlier = np.abs(v - nearest) <= 25
        if int(inlier.sum()) < 6 or float(np.ptp(t[inlier])) < 55:
            continue
        d = float(np.median(v[inlier]))
        distances[name] = d
        diagnostics["walls"][name] = {"distance_mm": round(d, 1),
                                      "points": int(inlier.sum())}
    offsets: dict[str, Optional[float]] = {"x_mm": None, "y_mm": None}
    for axis, pos, neg, key in ((0, "right", "left", "x_mm"),
                                 (1, "front", "back", "y_mm")):
        if pos not in distances or neg not in distances:
            continue
        full_width = distances[pos] + distances[neg]
        if abs(full_width - RUN_DISTANCE_MM) > CENTERING_WALL_PAIR_TOLERANCE_MM:
            diagnostics[key] = f"壁間隔が不一致: {full_width:.1f}mm"
            continue
        value = (distances[neg] - distances[pos]) / 2.0
        if abs(value) <= CENTERING_MAX_ADJUST_MM:
            offsets[key] = value
        else:
            diagnostics[key] = f"中心ずれが想定より大きい: {value:.1f}mm"
    diagnostics["offsets_mm"] = offsets.copy()
    return offsets, diagnostics


_MAZE_INNER_WIDTH_MM: Optional[float] = None


def _update_maze_inner_width(width_mm: float) -> None:
    """単一タイルの対向壁間隔(左右和または前後和)から実迷路の内幅を学習する。

    左右壁の和(d_left + d_right)は左右ずれに依存しないため、左右ずれは一切使わない。
    """
    global _MAZE_INNER_WIDTH_MM
    if not (255.0 <= width_mm <= 335.0):
        return
    if _MAZE_INNER_WIDTH_MM is None:
        _MAZE_INNER_WIDTH_MM = float(width_mm)
    else:
        _MAZE_INNER_WIDTH_MM = 0.7 * _MAZE_INNER_WIDTH_MM + 0.3 * float(width_mm)


def _maze_tile_geometry() -> tuple[float, float, float]:
    """(タイル中心から壁面までの基準距離, 推定タイルピッチ, 推定壁厚)を返す。"""
    inner = (RUN_DISTANCE_MM - 20.0) if _MAZE_INNER_WIDTH_MM is None else _MAZE_INNER_WIDTH_MM
    wall_thick = 18.0
    pitch = min(330.0, max(292.0, inner + wall_thick))
    return inner / 2.0, pitch, wall_thick


def _calibrate_inner_width_from_sides(across: np.ndarray, along: np.ndarray) -> Optional[float]:
    """現在タイルの左右対向壁の合計幅のみを計測して内幅校正に使う（左右ずれは捨てる）。"""
    side_dists: dict[str, float] = {}
    for name, sign in (("right", 1), ("left", -1)):
        signed_across = across * sign
        mask = (np.abs(along) <= 110.0) & (signed_across >= 65.0) & (signed_across <= 235.0)
        u = signed_across[mask]
        v = along[mask]
        if len(u) < POST_TURN_CENTER_MIN_POINTS:
            continue
        nearest = float(np.quantile(u, 0.2))
        inlier = np.abs(u - nearest) <= 22.0
        if int(inlier.sum()) < POST_TURN_CENTER_MIN_POINTS:
            continue
        if float(np.ptp(v[inlier])) < 55.0 or float(np.std(u[inlier])) > 12.0:
            continue
        side_dists[name] = float(np.median(u[inlier]))
    if "left" in side_dists and "right" in side_dists:
        width = side_dists["left"] + side_dists["right"]
        if 255.0 <= width <= 335.0:
            _update_maze_inner_width(width)
            return width
    return None


def _extract_transverse_clusters(
    signed_along: np.ndarray,
    across: np.ndarray,
    *,
    min_dist: float,
    min_points: int = POST_TURN_CENTER_MIN_POINTS,
    min_span: float = POST_TURN_CENTER_MIN_SPAN_MM,
    max_std: float = POST_TURN_CENTER_MAX_STD_MM,
    require_center_band: bool = False,
) -> list[dict]:
    """距離上限なしで、進行方向に垂直な横壁クラスタをすべて抽出する。"""
    mask = signed_along >= min_dist
    u = signed_along[mask]
    v = across[mask]
    if len(u) < min_points:
        return []
    order = np.argsort(u)
    u, v = u[order], v[order]
    clusters: list[dict] = []
    used_until = -1.0
    i = 0
    n_pts = len(u)
    while i < n_pts:
        if u[i] <= used_until:
            i += 1
            continue
        end = int(np.searchsorted(u, u[i] + POST_TURN_CENTER_WALL_BAND_MM, side="right"))
        if end - i < min_points:
            i += 1
            continue
        v_win = v[i:end]
        if float(np.ptp(v_win)) < min_span:
            i += 1
            continue
        if require_center_band and int(np.sum(np.abs(v_win) <= POST_TURN_CENTER_CENTER_BAND_MM)) < 2:
            i += 1
            continue
        seed = float(np.median(u[i:end]))
        inlier = np.abs(u - seed) <= (POST_TURN_CENTER_WALL_BAND_MM / 2.0)
        u_in = u[inlier]
        v_in = v[inlier]
        if len(u_in) < min_points:
            i += 1
            continue
        span = float(np.ptp(v_in))
        std = float(np.std(u_in))
        if span < min_span or std > max_std:
            i += 1
            continue
        if require_center_band and int(np.sum(np.abs(v_in) <= POST_TURN_CENTER_CENTER_BAND_MM)) < 2:
            i += 1
            continue
        dist = float(np.median(u_in))
        clusters.append({
            "distance_mm": dist,
            "points": int(len(u_in)),
            "span_mm": round(span, 1),
            "std_mm": round(std, 1),
        })
        used_until = dist + POST_TURN_CENTER_WALL_BAND_MM * 1.4
        i = int(np.searchsorted(u, used_until, side="right"))
    return clusters


def _measure_side_zone_transverse_walls(across: np.ndarray, along: np.ndarray) -> dict[str, list[dict]]:
    """進行方向から左右の空間にある「前後境界と平行な横壁」を距離上限なしで360度周囲から検出する。

    横壁の前後位置(along)のみを取得し、左右位置(across)のずれは一切使わない。
    """
    result: dict[str, list[dict]] = {"front": [], "rear": []}
    min_dist = ROBOT_RADIUS_MM + 25.0
    for name, sign in (("front", 1), ("rear", -1)):
        signed_along = along * sign
        found: list[dict] = []
        for side_sign in (-1, 1):
            side_mask = (across * side_sign >= 115.0) & (signed_along >= min_dist)
            if int(side_mask.sum()) < POST_TURN_CENTER_MIN_POINTS:
                continue
            clusters = _extract_transverse_clusters(
                signed_along[side_mask],
                across[side_mask],
                min_dist=min_dist,
                min_points=POST_TURN_CENTER_MIN_POINTS,
                min_span=70.0,
                max_std=12.0,
                require_center_band=False,
            )
            for cand in clusters:
                cand["zone"] = "right" if side_sign > 0 else "left"
                found.append(cand)
        found.sort(key=lambda item: item["distance_mm"])
        result[name] = found
    return result


def measure_post_turn_front_rear_walls(scan: Scan) -> tuple[dict[str, dict], Optional[float], dict]:
    """生LiDAR全有効距離（無制限）から、進行方向に垂直な前後壁・周囲横壁の前後距離を測る。

    進行方向から見た左右のずれは無視し、前後の位置情報のみを抽出する。
    """
    diagnostics: dict = {
        "source": "LIDAR_LONGITUDINAL_UNLIMITED_360",
        "walls": {},
        "side_transverse": {},
        "all_front_count": 0,
        "all_rear_count": 0,
    }
    polar = np.asarray(scan.points, dtype=np.float32)
    if len(polar) == 0:
        diagnostics["reason"] = "LiDAR点群なし"
        return {}, None, diagnostics
    valid = np.isfinite(polar[:, 0]) & np.isfinite(polar[:, 1]) & (polar[:, 1] > 0)
    xy = polar_to_xy(polar[valid])
    if len(xy) < POST_TURN_CENTER_MIN_POINTS:
        diagnostics["reason"] = "有効点群が不足"
        return {}, None, diagnostics
    # 無制限距離の側壁＋前後横壁から傾き角を求め、水平補正してから前後距離を測る。
    angle, tilt_diag = measure_tilt_angle_unlimited(scan)
    diagnostics["sidewall_angle_deg"] = None if angle is None else round(angle, 2)
    diagnostics["tilt_mode"] = tilt_diag.get("mode")
    if angle is not None and abs(angle) > 25.0:
        diagnostics["reason"] = f"車体傾きが大きすぎる: {angle:.1f}deg"
        return {}, angle, diagnostics
    radians = math.radians(0.0 if angle is None else angle)
    across = xy[:, 0] * math.cos(radians) - xy[:, 1] * math.sin(radians)
    along = xy[:, 0] * math.sin(radians) + xy[:, 1] * math.cos(radians)
    # 左右壁の合計幅のみからタイル内幅を校正（左右の偏りは完全に無視）
    side_width = _calibrate_inner_width_from_sides(across, along)
    if side_width is not None:
        diagnostics["calibrated_inner_width_mm"] = round(side_width, 1)
    walls: dict[str, dict] = {}
    min_dist = ROBOT_RADIUS_MM + 25.0
    all_front: list[dict] = []
    all_rear: list[dict] = []
    for name, sign in (("front", 1), ("rear", -1)):
        signed_along = along * sign
        corridor_mask = (np.abs(across) <= POST_TURN_CENTER_CORRIDOR_HALF_MM) & (signed_along >= min_dist)
        if POST_TURN_CENTER_MAX_RANGE_MM is not None:
            corridor_mask &= signed_along <= POST_TURN_CENTER_MAX_RANGE_MM
        clusters = _extract_transverse_clusters(
            signed_along[corridor_mask],
            across[corridor_mask],
            min_dist=min_dist,
            min_points=POST_TURN_CENTER_MIN_POINTS,
            min_span=POST_TURN_CENTER_MIN_SPAN_MM,
            max_std=POST_TURN_CENTER_MAX_STD_MM,
            require_center_band=True,
        )
        if clusters:
            nearest = clusters[0]
            walls[name] = nearest
            diagnostics["walls"][name] = {
                "distance_mm": round(nearest["distance_mm"], 1),
                "points": nearest["points"],
                "span_mm": nearest["span_mm"],
                "std_mm": nearest["std_mm"],
            }
            for item in clusters:
                tagged = dict(item, source="corridor")
                if name == "front":
                    all_front.append(tagged)
                else:
                    all_rear.append(tagged)
    side_transverse = _measure_side_zone_transverse_walls(across, along)
    for name in ("front", "rear"):
        side_list = side_transverse.get(name, [])
        if side_list:
            walls[f"side_{name}"] = side_list[0]
            diagnostics["side_transverse"][name] = {
                "distance_mm": round(side_list[0]["distance_mm"], 1),
                "points": side_list[0]["points"],
                "span_mm": side_list[0]["span_mm"],
                "std_mm": side_list[0]["std_mm"],
                "clusters": len(side_list),
            }
            for item in side_list:
                tagged = dict(item, source=f"side_{item.get('zone', 'any')}")
                if name == "front":
                    all_front.append(tagged)
                else:
                    all_rear.append(tagged)
    walls["_all_front"] = {"clusters": all_front}
    walls["_all_rear"] = {"clusters": all_rear}
    diagnostics["all_front_count"] = len(all_front)
    diagnostics["all_rear_count"] = len(all_rear)
    return walls, angle, diagnostics


def _weighted_median(values: list[float], weights: list[float]) -> float:
    order = np.argsort(values)
    v_sorted = np.asarray(values, dtype=np.float64)[order]
    w_sorted = np.asarray(weights, dtype=np.float64)[order]
    cumulative = np.cumsum(w_sorted)
    cutoff = 0.5 * float(cumulative[-1])
    idx = int(np.searchsorted(cumulative, cutoff))
    return float(v_sorted[min(idx, len(v_sorted) - 1)])


def estimate_post_turn_longitudinal_center(scan: Scan) -> tuple[Optional[float], dict]:
    """全有効距離（無制限）LiDARから目標タイル中央に対する「前後ずれ y_mm」を求める。

    y_mm > 0 は進行方向側へ前寄り（後退微調整／次前進量を短縮）、
    y_mm < 0 は後壁側へ後ろ寄り（前進微調整／次前進量を延長）。
    直前後壁だけでなく左右空間の遠方横壁まで無制限距離で統合し、タイルピッチ誤差も自動校正する。
    """
    walls, _, diagnostics = measure_post_turn_front_rear_walls(scan)
    if "reason" in diagnostics:
        return None, diagnostics
    front = walls.get("front")
    rear = walls.get("rear")
    all_front: list[dict] = walls.get("_all_front", {}).get("clusters", [])
    all_rear: list[dict] = walls.get("_all_rear", {}).get("clusters", [])
    half_inner, est_pitch, wall_thick = _maze_tile_geometry()
    diagnostics["half_inner_mm"] = round(half_inner, 1)
    diagnostics["est_pitch_mm"] = round(est_pitch, 1)

    # 1) 直前・直後の対向ペア（無制限距離）：1タイルは幅無関係、複数タイルは実測ピッチで誤差相殺
    if front is not None and rear is not None:
        d_front = front["distance_mm"]
        d_rear = rear["distance_mm"]
        total = d_front + d_rear
        total_tiles = int(round((total + wall_thick) / est_pitch))
        diagnostics["total_mm"] = round(total, 1)
        diagnostics["total_tiles"] = total_tiles
        if total_tiles == 1 and 220.0 <= total <= 360.0:
            _update_maze_inner_width(total)
            y_offset = (d_rear - d_front) / 2.0
            diagnostics["mode"] = "front+rear_1tile"
            diagnostics["y_mm"] = round(y_offset, 1)
            if abs(y_offset) <= POST_TURN_CENTER_MAX_ADJUST_MM:
                return y_offset, diagnostics
            diagnostics["reason"] = f"前後中心ずれが上限超過: {y_offset:+.1f}mm"
            return None, diagnostics
        if total_tiles >= 2:
            measured_pitch = (total + wall_thick) / total_tiles
            diagnostics["measured_pitch_mm"] = round(measured_pitch, 1)
            if 280.0 <= measured_pitch <= 340.0:
                n_front = int(round((d_front + wall_thick / 2.0) / measured_pitch - 0.5))
                n_rear = int(round((d_rear + wall_thick / 2.0) / measured_pitch - 0.5))
                if n_front >= 0 and n_rear >= 0 and (n_front + n_rear + 1) == total_tiles:
                    if total_tiles <= 6 and abs(measured_pitch - est_pitch) <= 22.0:
                        _update_maze_inner_width(measured_pitch - wall_thick)
                    y_offset = ((d_rear - d_front) - (n_rear - n_front) * measured_pitch) / 2.0
                    diagnostics["mode"] = "front+rear_unlimited"
                    diagnostics["n_front"] = n_front
                    diagnostics["n_rear"] = n_rear
                    diagnostics["y_mm"] = round(y_offset, 1)
                    if abs(y_offset) <= POST_TURN_CENTER_MAX_ADJUST_MM:
                        return y_offset, diagnostics
                    diagnostics["reason"] = f"前後中心ずれが上限超過: {y_offset:+.1f}mm"
                    return None, diagnostics

    # 2) 全周囲（直前後＋左右空間の無制限横壁）から前後ペアを探索し、ピッチ校正済み前後ずれを統合
    pair_estimates: list[float] = []
    pair_weights: list[float] = []
    for f_wall in all_front:
        d_f = f_wall["distance_mm"]
        for r_wall in all_rear:
            d_r = r_wall["distance_mm"]
            total = d_f + d_r
            total_tiles = int(round((total + wall_thick) / est_pitch))
            if total_tiles == 1 and 220.0 <= total <= 360.0:
                _update_maze_inner_width(total)
                y_cand = (d_r - d_f) / 2.0
                if abs(y_cand) <= POST_TURN_CENTER_MAX_ADJUST_MM:
                    w = float(min(f_wall["points"], r_wall["points"])) * (
                        3.5 if f_wall.get("source") == "corridor" or r_wall.get("source") == "corridor" else 2.2
                    )
                    pair_estimates.append(y_cand)
                    pair_weights.append(w)
            elif total_tiles >= 2:
                m_pitch = (total + wall_thick) / total_tiles
                if not (282.0 <= m_pitch <= 338.0):
                    continue
                n_f = int(round((d_f + wall_thick / 2.0) / m_pitch - 0.5))
                n_r = int(round((d_r + wall_thick / 2.0) / m_pitch - 0.5))
                if n_f >= 0 and n_r >= 0 and (n_f + n_r + 1) == total_tiles:
                    if total_tiles <= 5 and abs(m_pitch - est_pitch) <= 22.0:
                        _update_maze_inner_width(m_pitch - wall_thick)
                    y_cand = ((d_r - d_f) - (n_r - n_f) * m_pitch) / 2.0
                    if abs(y_cand) <= POST_TURN_CENTER_MAX_ADJUST_MM:
                        w = float(min(f_wall["points"], r_wall["points"])) / (1.0 + 0.35 * (n_f + n_r))
                        pair_estimates.append(y_cand)
                        pair_weights.append(w)
    if pair_estimates:
        med = _weighted_median(pair_estimates, pair_weights)
        in_v = [v for v in pair_estimates if abs(v - med) <= 28.0]
        in_w = [w for v, w in zip(pair_estimates, pair_weights) if abs(v - med) <= 28.0]
        y_offset = _weighted_median(in_v, in_w) if in_v else med
        diagnostics["mode"] = "unlimited_360_pairs"
        diagnostics["pair_count"] = len(in_v)
        diagnostics["y_mm"] = round(y_offset, 1)
        if abs(y_offset) <= POST_TURN_CENTER_MAX_ADJUST_MM:
            return y_offset, diagnostics

    # 3) 片側開放時：全有効距離（距離上限なし）の横壁クラスタ群からタイル格子位相のコンセンサスを算出
    # 同一方向に複数タイルの横壁が見える場合は、隣接間隔から実測ピッチも補正する。
    same_side_pitches: list[float] = []
    for group in (all_front, all_rear):
        for i in range(len(group)):
            for j in range(i + 1, len(group)):
                delta_d = abs(group[j]["distance_mm"] - group[i]["distance_mm"])
                k_diff = int(round(delta_d / est_pitch))
                if 1 <= k_diff <= 4:
                    cand_p = delta_d / k_diff
                    if 285.0 <= cand_p <= 335.0 and abs(cand_p - est_pitch) <= 22.0:
                        same_side_pitches.append(cand_p)
    used_pitch = float(np.median(same_side_pitches)) if same_side_pitches else est_pitch
    used_half_inner = max(125.0, min(168.0, (used_pitch - wall_thick) / 2.0)) if same_side_pitches else half_inner
    pitch_calibrated = (_MAZE_INNER_WIDTH_MM is not None) or bool(same_side_pitches)
    if same_side_pitches:
        diagnostics["same_side_pitch_mm"] = round(used_pitch, 1)

    single_estimates: list[float] = []
    single_weights: list[float] = []
    for direction_sign, group in ((1, all_front), (-1, all_rear)):
        for wall in group:
            d = wall["distance_mm"]
            if (POST_TURN_CENTER_SINGLE_WALL_MAX_RANGE_MM is not None
                    and d > POST_TURN_CENTER_SINGLE_WALL_MAX_RANGE_MM):
                continue
            if wall.get("source") == "corridor":
                if (wall["points"] < POST_TURN_CENTER_SINGLE_MIN_POINTS
                        or wall["span_mm"] < POST_TURN_CENTER_SINGLE_MIN_SPAN_MM
                        or wall["std_mm"] > POST_TURN_CENTER_SINGLE_MAX_STD_MM):
                    continue
            n_tiles = max(0, int(round((d - used_half_inner) / used_pitch)))
            # ピッチ未校正の初期状態では遠方単独壁(n>=2)の累積ピッチ誤差で誤補正しない。
            if not pitch_calibrated and n_tiles >= 2:
                continue
            expected = used_half_inner + n_tiles * used_pitch
            y_cand = (expected - d) if direction_sign > 0 else (d - expected)
            if abs(y_cand) > POST_TURN_CENTER_MAX_ADJUST_MM:
                continue
            base_w = float(wall["points"]) * (1.6 if wall.get("source") == "corridor" else 1.0)
            # 現在タイル壁(n=0)はピッチ誤差0のため最優先、遠方壁もピッチ校正後は無制限で活用
            weight = base_w / (1.0 + 0.55 * n_tiles)
            single_estimates.append(y_cand)
            single_weights.append(weight)
    if single_estimates:
        med = _weighted_median(single_estimates, single_weights)
        in_v = [v for v in single_estimates if abs(v - med) <= 28.0]
        in_w = [w for v, w in zip(single_estimates, single_weights) if abs(v - med) <= 28.0]
        y_offset = _weighted_median(in_v, in_w) if in_v else med
        diagnostics["mode"] = "unlimited_single_consensus"
        diagnostics["wall_count"] = len(in_v)
        diagnostics["y_mm"] = round(y_offset, 1)
        if abs(y_offset) <= POST_TURN_CENTER_MAX_ADJUST_MM:
            return y_offset, diagnostics
        diagnostics["reason"] = f"無制限前後ずれが上限超過: {y_offset:+.1f}mm"
        return None, diagnostics

    diagnostics["reason"] = "無制限距離でも前後基準壁を周囲から検出できず"
    return None, diagnostics


def adopt_lidar_center_estimate(m: TileMap, offsets: dict[str, Optional[float]],
                                *, reset_lateral: bool = True) -> bool:
    """検証済みの現在タイル「前後ずれ(y_mm)のみ」を位置モデルへ反映する。

    進行方向から見た左右のずれ(x_mm)は無視し、前進距離(distance_to_next_center)には
    前後のずれだけを反映する。
    """
    with m.lock:
        if m._suspended or (m.x, m.y) not in m.visited:
            return False
        y = offsets.get("y_mm")
        if y is None and not reset_lateral:
            return False
        local_front = m.STEPS[m.heading]
        cx, cy = m.x * RUN_DISTANCE_MM, m.y * RUN_DISTANCE_MM
        old_front = ((m.position_mm[0] - cx) * local_front[0]
                     + (m.position_mm[1] - cy) * local_front[1])
        new_front = float(y) if y is not None else old_front
        if not math.isfinite(new_front) or abs(new_front) >= RUN_DISTANCE_MM / 2.0:
            return False
        # 左右方向は常に0(無視)とし、現在進行方向の前後ずれのみを保持する。
        m.position_mm[0] = cx + local_front[0] * new_front
        m.position_mm[1] = cy + local_front[1] * new_front
        m.partial_mm = new_front
        if y is not None:
            m.last_motion_source = "LIDAR_CENTER_ESTIMATE"
        m.save()  # 停止状態だけで呼ぶ
        return True


def fine_center_tile_longitudinally(motors: Motors, lidar: MS200, view: SharedView,
                                    stopping: threading.Event, args: argparse.Namespace,
                                    initial_y: float, initial_info: dict) -> bool:
    """無制限距離LiDARの前後ずれ測定に応じて低速テーパ微調整し、目標タイル中央へ収める。

    y < 0（手前不足）なら低速前進、y > 0（行き過ぎ）なら低速後退で中央へ戻す。
    壁マップは変更せず、前後の安全停止距離(stop_command_cm)を厳守する。
    """
    stop_mm = args.stop_command_cm * 10.0
    y_offset = initial_y
    info = initial_info
    for attempt in range(TILE_CENTER_FINE_MAX_PASSES):
        if stopping.is_set():
            return False
        if abs(y_offset) <= TILE_CENTER_FINE_TOLERANCE_MM:
            return True
        direction_sign = 1 if y_offset < 0.0 else -1
        move_mm = min(abs(y_offset), TILE_CENTER_FINE_MAX_STEP_MM)
        check_scan = lidar.snapshot()
        check_lidar(lidar, check_scan)
        if direction_sign > 0:
            front_clear = front_wall_clearance_mm(pipeline_for_scan(check_scan).lines)
            if ((front_clear is not None and front_clear <= stop_mm)
                    or raw_corridor_has_obstacle(check_scan, 0.0, ROBOT_RADIUS_MM + stop_mm)):
                print(f"[TILE CENTER FINE] 前壁近接のため前進微調整を中止 (front={front_clear}mm)")
                return False
        else:
            rear_guard_mm = ROBOT_RADIUS_MM + min(stop_mm, 75.0)
            if raw_corridor_has_obstacle(check_scan, 180.0, rear_guard_mm):
                print("[TILE CENTER FINE] 後壁近接のため後退微調整を中止")
                return False
        action_word = "前進" if direction_sign > 0 else "後退"
        view.set_next_action(f"中心微調整 {action_word} {move_mm / 10.0:.1f}cm ({move_mm:.0f}mm)")
        print(f"[TILE CENTER FINE] pass={attempt + 1}: ずれ={y_offset:+.1f}mm ({info.get('mode')}) "
              f"-> {action_word}{move_mm:.1f}mmで中央へ補正")
        prev_left, prev_right = motors.encoder_pair()
        moved_mm = 0.0
        ema_speed = 0.0
        last_tick = time.monotonic()
        last_progress_mm = 0.0
        last_progress_time = last_tick
        deadline = last_tick + TILE_CENTER_FINE_TIMEOUT_SECONDS
        aborted_by_wall = False
        try:
            init_power = int(np.clip(
                TILE_CENTER_FINE_MIN_POWER + (TILE_CENTER_FINE_POWER - TILE_CENTER_FINE_MIN_POWER) * min(1.0, move_mm / 65.0),
                TILE_CENTER_FINE_MIN_POWER,
                TILE_CENTER_FINE_POWER,
            ))
            motors.drive(direction_sign * init_power, direction_sign * init_power, force=True, scaled=False)
            while not stopping.is_set():
                stopping.wait(TILE_CENTER_FINE_POLL_SECONDS)
                if stopping.is_set():
                    break
                now = time.monotonic()
                dt = max(0.005, now - last_tick)
                last_tick = now
                cur_left, cur_right = motors.encoder_pair()
                step_mm = ((abs(signed_encoder_delta(cur_left, prev_left))
                            + abs(signed_encoder_delta(cur_right, prev_right))) / 2.0
                           * (math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS))
                prev_left, prev_right = cur_left, cur_right
                moved_mm += step_mm
                inst_speed = step_mm / dt
                ema_speed = inst_speed if ema_speed <= 0.0 else (0.55 * ema_speed + 0.45 * inst_speed)
                if moved_mm - last_progress_mm >= 1.5:
                    last_progress_mm = moved_mm
                    last_progress_time = now
                remaining_move = move_mm - moved_mm
                fine_stop_lead = float(np.clip(ema_speed * 0.04, 2.0, 10.0)) if ema_speed > 20.0 else 2.0
                if remaining_move <= fine_stop_lead:
                    break
                if now >= deadline or (now - last_progress_time) >= 0.65:
                    print(f"[TILE CENTER FINE] 時間上限/停止検出のため終了 (moved={moved_mm:.1f}mm)")
                    break
                live_scan = lidar.snapshot()
                check_lidar(lidar, live_scan)
                if direction_sign > 0:
                    front_clear = front_wall_clearance_mm(pipeline_for_scan(live_scan).lines)
                    if ((front_clear is not None and front_clear <= stop_mm)
                            or raw_corridor_has_obstacle(live_scan, 0.0, ROBOT_RADIUS_MM + stop_mm)):
                        aborted_by_wall = True
                        break
                else:
                    if raw_corridor_has_obstacle(live_scan, 180.0, ROBOT_RADIUS_MM + min(stop_mm, 75.0)):
                        aborted_by_wall = True
                        break
                taper_ratio = min(1.0, max(0.0, remaining_move / 65.0))
                cmd_power = int(np.clip(
                    TILE_CENTER_FINE_MIN_POWER + (TILE_CENTER_FINE_POWER - TILE_CENTER_FINE_MIN_POWER) * taper_ratio,
                    TILE_CENTER_FINE_MIN_POWER,
                    TILE_CENTER_FINE_POWER,
                ))
                motors.drive(direction_sign * cmd_power, direction_sign * cmd_power, scaled=False)
        finally:
            motors.stop(force=True)
        if stopping.is_set():
            return False
        # 停止後の車体振動と古い点群が完全に消えるのを待ってから無制限LiDARで再計測する。
        stopping.wait(remaining_stop_settle(motors, POINT_LIFETIME_SECONDS + 0.12))
        if stopping.is_set():
            return False
        after_scan = lidar.snapshot()
        check_lidar(lidar, after_scan)
        left, right = motors.encoder_pair()
        coast = (abs(signed_encoder_delta(left, prev_left))
                 + abs(signed_encoder_delta(right, prev_right))) / 2.0
        moved_mm += coast * (math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
        encoder_y = y_offset + direction_sign * moved_mm
        new_y, new_info = estimate_post_turn_longitudinal_center(after_scan)
        # 空転・初期姿勢差があっても新しい無制限LiDAR測定を優先採用（極端な異常値のみ除外）。
        sanity_margin = max(45.0, 0.65 * moved_mm + 25.0)
        if (new_y is None or not math.isfinite(new_y)
                or abs(new_y - encoder_y) > sanity_margin):
            new_y, new_info = encoder_y, {"mode": "center_correction_encoder"}
        if not adopt_lidar_center_estimate(tile_map, {"x_mm": None, "y_mm": new_y}):
            return False
        print(f"[TILE CENTER FINE] 補正後: {y_offset:+.1f}mm -> {new_y:+.1f}mm "
              f"(実移動={moved_mm:.1f}mm, mode={new_info.get('mode')})")
        if abs(new_y) <= TILE_CENTER_FINE_TOLERANCE_MM:
            return True
        if aborted_by_wall or abs(new_y) >= abs(y_offset) - 2.0:
            return False
        y_offset, info = new_y, new_info
    return abs(y_offset) <= TILE_CENTER_FINE_TOLERANCE_MM


def next_heading_lateral_offset_mm(m: TileMap, heading: int) -> float:
    """次の進行方向から見た車体の右寄り量を計算。"""
    with m.lock:
        right = m.STEPS[(heading + 1) % 4]
        cx, cy = m.x * RUN_DISTANCE_MM, m.y * RUN_DISTANCE_MM
        return (m.position_mm[0] - cx)*right[0] + (m.position_mm[1] - cy)*right[1]


def align_sidewalls_unlimited(motors: Motors, lidar: MS200, view: SharedView,
                              stopping: threading.Event, args: argparse.Namespace,
                              phase: str = "TILE") -> bool:
    """前進・通常旋回の終了後、生LiDAR全有効距離から側壁平行を補正する。

    壁が見えない/Hough直線が少ない場合は補正をスキップして進行する。
    LiDAR通信異常・モーター回転不能の場合は既存の安全停止を維持する。
    """
    label = f"{phase} ALIGN"
    forward_pause = phase == "FORWARD"
    tolerance_deg = {"TURN": TURN_PARALLEL_TOLERANCE_DEG,
                     "FORWARD": FORWARD_ALIGN_RESUME_DEG}.get(phase, TILE_PARALLEL_TOLERANCE_DEG)
    max_measured_deg = {"TURN": TURN_PARALLEL_MAX_MEASURED_DEG,
                        "FORWARD": 40.0}.get(phase, TILE_PARALLEL_MAX_MEASURED_DEG)
    motors.stop(force=True)
    for attempt in range(TILE_PARALLEL_RETRIES + int(forward_pause)):
        if stopping.is_set():
            return False
        # 停止後の車体振動を待ち、旋回後は古いLiDAR点群が消えるのを待つ。
        stopping.wait(remaining_stop_settle(motors, POINT_LIFETIME_SECONDS + 0.08))
        if stopping.is_set():
            return False
        angles = []
        last_diagnostic = {}
        front_close = False
        for sample_index in range(2):
            if stopping.is_set():
                return False
            scan = lidar.snapshot()
            check_lidar(lidar, scan)
            if phase == "TURN":
                view.update_turn_scan("after", scan)  # 表示用Hough。補正角は全距離の生点から求める。
            # その場旋回で接触する極近接域（クリアランス55mm未満）のみ補正を回避。
            # 通常の前壁100mm停止時は接触しないため、左右傾き補正を実行する。
            spin_guard_mm = ROBOT_RADIUS_MM + min(55.0, max(35.0, args.stop_command_cm * 10.0 - 40.0))
            bearing = (scan.points[:,0] + 180.0) % 360.0 - 180.0
            close_front = (np.abs(bearing) <= 18.0) & (scan.points[:,1] > 0) & (
                scan.points[:,1] <= spin_guard_mm)
            if np.count_nonzero(close_front) >= 3:
                front_close = True
                if not forward_pause:
                    print(f"[{label}] 正面に極近接障害物(<{spin_guard_mm - ROBOT_RADIUS_MM:.0f}mm)。安全のため平行補正を省略")
                    view.set_turn_message(f"{label}: 正面極近接のため追加補正なし")
                    return True
            angle, last_diagnostic = (forward_wall_angle(scan) if forward_pause
                                      else measure_tilt_angle_unlimited(scan))
            if angle is not None:
                angles.append(angle)
            if sample_index == 0:
                stopping.wait(0.10)
        if len(angles) < 2 or abs(angles[0] - angles[1]) > FORWARD_ALIGN_MEASUREMENT_SPREAD_DEG:
            print(f"[{label}] 有効な角度測定が不十分: {last_diagnostic}")
            if forward_pause and attempt < TILE_PARALLEL_RETRIES:
                view.set_turn_message(f"{label}: 停止中に側壁を再測定 ({attempt + 1}/{TILE_PARALLEL_RETRIES})")
                continue
            view.set_turn_message(f"{label}: 傾き未確定、{'停止継続' if forward_pause else '補正省略'}")
            return not forward_pause
        measured = float(np.median(angles))
        print(f"[{label}] 無制限LiDAR左右傾き={measured:+.2f} deg (mode={last_diagnostic.get('mode')}), attempt={attempt+1}")
        if abs(measured) <= tolerance_deg:
            with tile_map.lock:
                tile_map.heading_status = f"{phase}_PARALLEL"
                tile_map.heading_angle_deg = (tile_map.heading * 90 - measured) % 360.0
                tile_map.heading_confirmation = {
                    "source": "RAW_LIDAR_UNLIMITED_360_TILT", "phase": phase,
                    "residual_deg": measured, "tolerance_deg": tolerance_deg,
                    "diagnostics": last_diagnostic,
                }
                tile_map.save()
            view.set_turn_message(f"{label}: 許容範囲内 {measured:+.1f}°、追加旋回なし")
            return True
        if abs(measured) > max_measured_deg:
            print(f"[{label}] 傾き偏差が大きすぎるため誤検出の可能性。省略: {measured:+.1f}°")
            return not forward_pause
        if forward_pause and (front_close or attempt == TILE_PARALLEL_RETRIES):
            view.set_turn_message(f"{label}: {measured:+.1f}°、再開条件を満たせず停止")
            return False
        correction = float(np.clip(measured, -TILE_PARALLEL_MAX_CORRECTION_DEG,
                                   TILE_PARALLEL_MAX_CORRECTION_DEG))
        # correct_once_by_encoder: 正の残差->右旋回、負->左旋回。
        applied = correct_once_by_encoder(
            motors, lidar, stopping, correction,
            min(ALIGNMENT_POWER, args.turn_power),
            args.turn_90_counts * args.turn_90_scale, args.turn_timeout_seconds,
        )
        if applied is None:
            print(f"[{label}] エンコーダ回転失敗。走行を中止")
            return False
        with tile_map.lock:
            tile_map.heading_angle_deg = (tile_map.heading * 90 - (measured + applied)) % 360.0
            tile_map.heading_status = f"{phase}_PARALLEL_CORRECTED"
            tile_map.heading_confirmation = {
                "source": "RAW_LIDAR_UNLIMITED_360_TILT", "phase": phase, "before_deg": measured,
                "applied_signed_left_deg": applied, "estimated_residual_deg": measured + applied,
            }
            tile_map.save()
        view.set_turn_message(f"{label}: {measured:+.1f}° -> 回転 {applied:+.1f}°")
    # 補正旋回の直後に前後ずれを測るため、古い回転点群が完全に消えるまで整定待機する。
    stopping.wait(remaining_stop_settle(motors, POINT_LIFETIME_SECONDS + 0.12))
    return not stopping.is_set()


def align_tile_end_unlimited(motors: Motors, lidar: MS200, view: SharedView,
                             stopping: threading.Event, args: argparse.Namespace) -> bool:
    """既存の前進停止後の側壁平行補正。通常旋回後と同じ処理を使う。"""
    return align_sidewalls_unlimited(motors, lidar, view, stopping, args, phase="TILE")


@dataclass(frozen=True)
class ExplorationPlan:
    """現在地から最短の未到達タイルまでの座標列。最初の要素は現在地。"""
    target: tuple[int, int]
    path: tuple[tuple[int, int], ...]
    known_walls: int
    bootstrap: bool


def _edge_key(a: tuple[int, int], b: tuple[int, int]) \
        -> frozenset[tuple[int, int]]:
    return frozenset((a, b))


def _map_edges(m: TileMap, node: tuple[int, int],
               live_open: Optional[set[int]] = None,
               blocked_edges: Optional[set[frozenset]] = None):
    """既知の地図を優先。live_openは未確認辺だけ探索候補へ追加する。"""
    x, y = node
    tile = m.tiles.get(node)
    if tile is None:
        return
    is_current = node == (m.x, m.y)
    for i, d in enumerate(m.DIRECTIONS):
        from_live = (is_current and live_open is not None and i in live_open
                     and not tile["known"].get(d, False))
        if not from_live:
            if not tile["known"].get(d, False) or tile[d] != 0:
                continue
        dx, dy = m.DELTAS[d]
        other = (x + dx, y + dy)
        if other in m.black_tiles or (blocked_edges and _edge_key(node, other) in blocked_edges):
            continue
        neighbor = m.tiles.get(other)
        opposite = m.OPPOSITE[d]
        if not from_live and neighbor is not None and neighbor["known"].get(opposite, False) and neighbor[opposite] != 0:
            continue
        yield other


def _frontier_known_walls(m: TileMap, node: tuple[int, int]) -> int:
    """未到達マスの4辺のうち、到達済みタイルから判定できる辺の数。"""
    x, y = node
    count = 0
    for d in m.DIRECTIONS:
        dx, dy = m.DELTAS[d]
        neighbor = (x + dx, y + dy)
        if neighbor not in m.visited:
            continue
        tile = m.tiles.get(neighbor)
        if tile and tile["known"].get(m.OPPOSITE[d], False):
            count += 1
    return count


def mapped_forward_unvisited_plan(m: TileMap, min_known: int = 2,
                                  blocked_edges: Optional[set[frozenset]] = None) \
        -> Optional[ExplorationPlan]:
    """地図で開放確認済みの未到達の前方は、一時センサー候補より先に確定する。

    物理的な前進許可ではない。停止距離内の障害物は別途停止・再観測する。
    現在地／隣接側の壁ありは引き続き拒否する。
    """
    with m.lock:
        here = (m.x, m.y)
        tile = m.tiles.get(here)
        direction = m.DIRECTIONS[m.heading]
        if here not in m.visited or tile is None:
            return None
        if not tile["known"].get(direction, False) or tile[direction] != 0:
            return None
        dx, dy = m.STEPS[m.heading]
        target = (m.x + dx, m.y + dy)
        if target in m.visited or target not in set(_map_edges(m, here, blocked_edges=blocked_edges)):
            return None
        known = _frontier_known_walls(m, target)
        return ExplorationPlan(target, (here, target), known, known < min_known)


def shortest_unvisited_plan(m: TileMap, min_known: int = 2,
                            live_open: Optional[set[int]] = None,
                            blocked_edges: Optional[set[frozenset]] = None) \
        -> Optional[ExplorationPlan]:
    """現在地の未到達1マスを優先し、直進→左→右→Uターンを守る。

    Hough線が見えず壁が未確認でも、生LiDARが実際に開放を裏付けた現在地の
    辺は前方優先候補とする。帰路は既知の通行可能な辺だけでBFSする。
    """
    with m.lock:
        start = (m.x, m.y)
        if start not in m.visited:
            return None
        adjacent_edges = set(_map_edges(m, start, live_open, blocked_edges))
        for relative in (0, 3, 1, 2):
            direction = (m.heading + relative) % 4
            dx, dy = m.STEPS[direction]
            dst = (start[0] + dx, start[1] + dy)
            if dst not in m.visited and dst in adjacent_edges:
                known = _frontier_known_walls(m, dst)
                return ExplorationPlan(dst, (start, dst), known, known < min_known)
        queue = deque([start])
        paths = {start: (start,)}
        targets: list[ExplorationPlan] = []
        while queue:
            current = queue.popleft()
            for nxt in _map_edges(m, current, live_open, blocked_edges):
                if nxt in m.visited:
                    if nxt not in paths:
                        paths[nxt] = paths[current] + (nxt,)
                        queue.append(nxt)
                else:
                    count = _frontier_known_walls(m, nxt)
                    targets.append(ExplorationPlan(nxt, paths[current] + (nxt,),
                                                   count, count < min_known))
        qualified = [t for t in targets if t.known_walls >= min_known]
        options = qualified if qualified else targets
        if not options:
            return None
        preference = {(m.heading + rel) % 4: i for i, rel in
                      enumerate((0, 3, 1, 2))}
        def key(plan):
            first_heading = heading_toward(start, plan.path[1])
            return (len(plan.path), preference[first_heading],
                    -plan.known_walls, plan.target)
        return min(options, key=key)


def shortest_observation_path(m: TileMap, blocked_edges: Optional[set[frozenset]] = None) \
        -> Optional[tuple[tuple[int, int], ...]]:
    """既知の通路だけを通って、未到達方向に未確認辺がある既訪問タイルへ戻る。

    未確認辺そのものは経路に含めない。現在地は直前に再観測済みなので除外。
    """
    with m.lock:
        start = (m.x, m.y)
        queue = deque([start])
        paths = {start: (start,)}
        while queue:
            current = queue.popleft()
            tile = m.tiles.get(current)
            if current != start and tile is not None:
                for d in m.DIRECTIONS:
                    dx, dy = m.DELTAS[d]
                    other = (current[0] + dx, current[1] + dy)
                    if (other not in m.visited and other not in m.black_tiles
                            and not tile["known"].get(d, False)):
                        return paths[current]
            for nxt in _map_edges(m, current, blocked_edges=blocked_edges):
                if nxt in m.visited and nxt not in paths:
                    paths[nxt] = paths[current] + (nxt,)
                    queue.append(nxt)
        return None


def enclosed_exploration_complete(m: TileMap, threshold: int = 8) -> bool:
    """到達済み8以上で、形状を問わず全ての境界辺が確認済みの壁で閉じている。"""
    with m.lock:
        if len(m.visited) < threshold:
            return False
        coords = set(m.tiles) - m.black_tiles
        if not m.visited.issubset(coords):
            return False
        # 開放済みの辺の先に未到達マスがあれば、まだ探索中。
        # 外周が未確認でも完了と判定すると、前方開放時に帰還を始めてしまう。
        if coords != m.visited:
            return False
        for x, y in coords:
            tile = m.tiles[(x, y)]
            for direction in m.DIRECTIONS:
                dx, dy = m.DELTAS[direction]
                neighbor = (x + dx, y + dy)
                if neighbor not in coords and neighbor not in m.black_tiles:
                    if not tile["known"][direction] or tile[direction] != 1:
                        return False
        return True


def shortest_return_path(m: TileMap, destination: tuple[int, int] = (0, 0),
                         blocked_edges: Optional[set[frozenset]] = None) \
        -> Optional[tuple[tuple[int, int], ...]]:
    """到達済みかつ通行確認済みの隣接タイルだけを通るBFS。"""
    with m.lock:
        start = (m.x, m.y)
        if start not in m.visited or destination not in m.visited:
            return None
        queue = deque([start])
        paths = {start: (start,)}
        while queue:
            current = queue.popleft()
            if current == destination:
                return paths[current]
            for nxt in _map_edges(m, current, blocked_edges=blocked_edges):
                if nxt in m.visited and nxt not in paths:
                    paths[nxt] = paths[current] + (nxt,)
                    queue.append(nxt)
        return None


def heading_toward(start: tuple[int, int], target: tuple[int, int]) -> int:
    delta = (target[0] - start[0], target[1] - start[1])
    if delta not in TileMap.STEPS:
        raise ValueError(f"隣接していない経路: {start} -> {target}")
    return TileMap.STEPS.index(delta)


def goal_backtrack_step(m: TileMap, blocked: set[frozenset], allow_reorient: bool):
    """ゴール経路の1辺だけ選択。必要なら、その場で向き直って前方を再確認する。"""
    route = shortest_return_path(m, blocked_edges=blocked)
    if route is not None and len(route) > 1:
        return route[:2], False
    if allow_reorient:
        route = shortest_return_path(m)
        if route is not None and len(route) > 1 and heading_toward(*route[:2]) != m.heading:
            return route[:2], True
    return None, False


def distance_to_next_center(m: TileMap, target: tuple[int, int]) -> float:
    """現在の推定位置から次のタイル中心までの必要前進量。"""
    with m.lock:
        direction = heading_toward((m.x, m.y), target)
        dx, dy = m.STEPS[direction]
        remaining = ((target[0]*RUN_DISTANCE_MM - m.position_mm[0])*dx
                     + (target[1]*RUN_DISTANCE_MM - m.position_mm[1])*dy)
        return remaining


@dataclass
class BlackRetreatBudget:
    remaining_seconds: float = BLACK_RETREAT_TIMEOUT_SECONDS


def retreat_from_black(motors: Motors, lidar: MS200, stopping: threading.Event,
                       reverse_mm: float, budget: BlackRetreatBudget) -> bool:
    """共有する後退時間の残り内で、指定距離だけ後退する。"""
    started = time.monotonic()
    budget_seconds = budget.remaining_seconds
    deadline = started + budget_seconds
    last_progress_at = started
    progress_reference = remaining = reverse_mm
    reason = "BLACK_RETREAT_TIMEOUT"
    try:
        if reverse_mm <= 0.0:
            return not stopping.is_set()
        previous_left, previous_right = motors.encoder_pair()
        while not stopping.is_set() and time.monotonic() < deadline:
            scan = lidar.snapshot()
            check_lidar(lidar, scan)
            if raw_corridor_has_obstacle(scan, 180.0, ROBOT_RADIUS_MM + BLACK_RETREAT_REAR_CLEARANCE_MM):
                reason = "BLACK_RETREAT_REAR_OBSTACLE"
                break
            if time.monotonic() >= deadline:
                break
            motors.drive(-BLACK_RETREAT_POWER, -BLACK_RETREAT_POWER, scaled=False)
            wait_seconds = max(0.0, min(CONTROL_INTERVAL_SECONDS, deadline - time.monotonic()))
            if stopping.wait(wait_seconds):
                break
            left, right = motors.encoder_pair()
            counts = (abs(signed_encoder_delta(left, previous_left))
                      + abs(signed_encoder_delta(right, previous_right))) / 2.0
            remaining -= counts * (math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
            if remaining <= 0.0:
                reason = "BLACK_RETREAT_DISTANCE_REACHED"
                break
            now = time.monotonic()
            if progress_reference - remaining >= BLACK_RETREAT_MIN_PROGRESS_MM:
                progress_reference = remaining
                last_progress_at = now
            elif now - last_progress_at >= BLACK_RETREAT_STALL_SECONDS:
                reason = "BLACK_RETREAT_NO_ENCODER_PROGRESS"
                break
            previous_left, previous_right = left, right
    finally:
        try:
            motors.stop(force=True)
        finally:
            elapsed = time.monotonic() - started
            budget.remaining_seconds = max(0.0, budget_seconds - elapsed)
    if stopping.is_set() and reason == "BLACK_RETREAT_TIMEOUT":
        reason = "BLACK_RETREAT_INTERRUPTED"
    print(f"[BLACK] {reason}: 後退 {reverse_mm - remaining:.1f}/{reverse_mm:.1f}mm "
          f"({elapsed:.2f}s / 上限 {budget_seconds:.2f}s)")
    log_black_recovery(lidar, None, reason, requested_mm=reverse_mm,
                       reversed_mm=reverse_mm - remaining, remaining_mm=max(0.0, remaining),
                       elapsed_seconds=elapsed, budget_seconds=budget_seconds,
                       remaining_budget_seconds=budget.remaining_seconds)
    return reason == "BLACK_RETREAT_DISTANCE_REACHED" and not stopping.is_set()


def remember_black_center(lidar: MS200, scan: Scan) -> None:
    with tile_map.lock:
        coord = (tile_map.x, tile_map.y)
        if (coord not in tile_map.visited or abs(tile_map.partial_mm) > TILE_CENTER_FINE_TOLERANCE_MM
                or tile_map.heading_status == "UNCONFIRMED"):
            return
        heading_angle = tile_map.heading_angle_deg
        tile_map.black_center_reference = (coord, heading_angle, scan)
    wall_log = vars(lidar).get("wall_observation_log")
    if wall_log is not None:
        wall_log.record("BLACK_CENTER_REFERENCE", tile_map, {"center": (scan, {})}, {})


def match_black_center(reference: Scan, scan: Scan, reference_yaw: float,
                       current_yaw: float, logical_yaw: float) -> Optional[tuple[float, float, float]]:
    """点群を登録し、横ずれ・前後ずれ・基準方位への差を求める。前寄りの位置はyが正。"""
    def xy(points, yaw):
        valid = np.isfinite(points[:, :2]).all(axis=1) & (points[:, 1] >= 115) & (points[:, 1] <= 1200)
        polar = points[valid, :2].copy()
        polar[:, 0] += yaw - logical_yaw
        return polar_to_xy(polar)

    cell = BLACK_CENTER_GRID_MM
    half = 175
    side = 2 * half + 1
    earlier = xy(reference.points, reference_yaw)
    current = xy(scan.points, current_yaw)
    if min(len(earlier), len(current)) < 45:
        return None
    pixels = np.rint(earlier / cell).astype(int) + half
    image = np.full((side, side), 255, dtype=np.uint8)
    image[pixels[:, 1], pixels[:, 0]] = 0
    distance = cv2.distanceTransform(image, cv2.DIST_L2, 3)
    xs = np.arange(-BLACK_CENTER_LATERAL_MM / cell, BLACK_CENTER_LATERAL_MM / cell + 1, dtype=int)
    ys = np.arange(-BLACK_CENTER_LONGITUDINAL_MM / cell, BLACK_CENTER_LONGITUDINAL_MM / cell + 1, dtype=int)
    scores = []
    for yaw in range(-BLACK_CENTER_YAW_DEG, BLACK_CENTER_YAW_DEG + 1, 3):
        t = math.radians(yaw)
        rotation = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
        bins = np.unique(np.rint(current @ rotation / cell).astype(int), axis=0) + half
        x = bins[:, 0][None, None, :] + xs[:, None, None]
        y = bins[:, 1][None, None, :] + ys[None, :, None]
        errors = distance[y, x]
        scores.append(np.mean(np.maximum(0.0, 1.0 - errors / 4.0), axis=2))
    scores = np.asarray(scores)
    best = np.unravel_index(np.argmax(scores), scores.shape)
    yaw_i, x_i, y_i = best
    # 平行な長い側壁だけでは前後位置が絞れない。異なる前後位置の候補と比較する。
    far = np.abs(ys - ys[y_i]) >= 4
    if scores[best] < 0.55 or scores[best] - np.max(scores[:, :, far]) < 0.055:
        return None
    return (float(xs[x_i] * cell), float(ys[y_i] * cell), float(3 * yaw_i - BLACK_CENTER_YAW_DEG))


def black_center_measurement(lidar: MS200, motors: Motors, stopping: threading.Event,
                             reference: tuple[tuple[int, int], float, Scan]) -> Optional[tuple[float, float, float]]:
    interval = POINT_LIFETIME_SECONDS + 0.05
    if stopping.wait(remaining_stop_settle(motors, interval)):
        return None
    first = lidar.snapshot()
    check_lidar(lidar, first)
    if stopping.wait(interval):
        return None
    second = lidar.snapshot()
    check_lidar(lidar, second)
    if second.timestamp - first.timestamp < POINT_LIFETIME_SECONDS:
        return None
    _, ref_yaw, ref_scan = reference
    angles = tile_map.heading_angle_deg, tile_map.heading * 90.0
    a = match_black_center(ref_scan, first, ref_yaw, *angles)
    b = match_black_center(ref_scan, second, ref_yaw, *angles)
    if a is None or b is None or any(abs(u - v) > tol for u, v, tol in zip(a, b, (16, 12, 6))):
        return None
    return tuple((u + v) / 2.0 for u, v in zip(a, b))


def back_out_of_black_tile(motors: Motors, lidar: MS200, stopping: threading.Event,
                           target: tuple[int, int], forward_mm: float, budget: BlackRetreatBudget, *,
                           reserve_mm: float = 0.0) -> bool:
    """停止までに実測した前進量を基準に、照合を始める位置まで後退する。"""
    with tile_map.lock:
        origin_x, origin_y = tile_map._segment_origin or tile_map.position_mm
        dx, dy = tile_map.STEPS[tile_map.heading]
        reserved = min(forward_mm, reserve_mm)
        returned_position = (origin_x + reserved * dx, origin_y + reserved * dy)
    returned = False
    try:
        if not math.isfinite(forward_mm) or forward_mm < 0.0:
            print(f"[BLACK] エンコーダーの前進距離が不正: {forward_mm:.1f}mm")
            return False
        initial_reverse_mm = forward_mm - reserved
        print(f"[BLACK] 初回後退 {initial_reverse_mm:.1f}mm (実測前進量 {forward_mm:.1f}mm)")
        returned = retreat_from_black(motors, lidar, stopping, initial_reverse_mm, budget)
        return returned
    finally:
        try:
            tile_map.record_black_tile(target, returned_position_mm=returned_position if returned else None)
        except OSError as exc:
            # 黒タイルはRAM上で登録済み。ファイル書き込み異常を走行ログに表示する。
            print(f"[BLACK] 地図ファイル保存に失敗: {exc}", flush=True)


def log_black_recovery(lidar: MS200, view: Optional[SharedView], event: str, **details) -> None:
    """停止時のLiDARログと走行診断ログのどちらからも後退を確認できるようにする。"""
    _log_active_event(event, view=view, **details)
    wall_log = vars(lidar).get("wall_observation_log")
    if wall_log is not None:
        wall_log.record(event, tile_map, {}, {}, **details)


def recover_from_black_tile(motors: Motors, lidar: MS200, view: SharedView,
                            stopping: threading.Event, args: argparse.Namespace,
                            target: tuple[int, int], forward_mm: float) -> bool:
    """中央を照合しながら、合計10秒の上限内で後退する。"""
    budget = BlackRetreatBudget()
    with tile_map.lock:
        origin_position = tile_map._segment_origin or tuple(tile_map.position_mm)
        reference = tile_map.black_center_reference
        if reference is not None and reference[0] != (tile_map.x, tile_map.y):
            reference = None
    reserve = BLACK_CENTER_APPROACH_RESERVE_MM if reference is not None else 0.0
    view.set_next_action("黒タイル検知: 後退")
    log_black_recovery(lidar, view, "BLACK_RETREAT_START", target=target, forward_mm=forward_mm,
                       initial_reverse_mm=max(0.0, forward_mm - reserve), center_reference=reference is not None,
                       budget_seconds=BLACK_RETREAT_TIMEOUT_SECONDS, power=BLACK_RETREAT_POWER)
    if not back_out_of_black_tile(motors, lidar, stopping, target, forward_mm,
                                  budget, reserve_mm=reserve):
        log_black_recovery(lidar, view, "BLACK_RETREAT_INCOMPLETE", target=target)
        return False
    if stopping.is_set():
        return False
    if reference is None:
        log_black_recovery(lidar, view, "BLACK_CENTER_REFERENCE_MISSING", target=target)
        return False
    view.set_next_action("黒タイル後退: 前タイル中央と照合")
    if not align_tile_end_unlimited(motors, lidar, view, stopping, args):
        log_black_recovery(lidar, view, "BLACK_RECOVERY_ALIGNMENT_FAILED", target=target)
        return False

    previous_y = None
    for attempt in range(BLACK_CENTER_MAX_STEPS + 1):
        matched = black_center_measurement(lidar, motors, stopping, reference)
        if matched is None and not stopping.is_set():
            matched = black_center_measurement(lidar, motors, stopping, reference)
        if matched is None and attempt == 0 and not stopping.is_set():
            # 最初の照合位置で特徴を拾えない場合は、取り置いた距離だけ戻して再照合。
            # エンコーダーで測った前進量を超える後退は、LiDARが位置を確認してから行う。
            reserved_mm = min(forward_mm, reserve)
            if reserved_mm > 0.0:
                view.set_next_action("黒タイル後退: 出発位置まで戻して再照合")
                log_black_recovery(lidar, view, "BLACK_CENTER_ENCODER_FALLBACK", target=target,
                                   extra_reverse_mm=reserved_mm)
                if not retreat_from_black(motors, lidar, stopping, reserved_mm, budget):
                    log_black_recovery(lidar, view, "BLACK_RETREAT_INCOMPLETE", target=target)
                    return False
                try:
                    tile_map.record_black_tile(target, returned_position_mm=origin_position)
                except OSError as exc:
                    print(f"[BLACK] 地図ファイル保存に失敗: {exc}", flush=True)
                matched = black_center_measurement(lidar, motors, stopping, reference)
        if matched is None or stopping.is_set():
            log_black_recovery(lidar, view, "BLACK_CENTER_UNCONFIRMED", target=target)
            return False
        x, y, yaw = matched
        log_black_recovery(lidar, view, "BLACK_CENTER_MATCH", target=target,
                           lateral_mm=x, forward_mm=y, yaw_delta_deg=yaw, attempt=attempt)
        if abs(y) <= TILE_CENTER_FINE_TOLERANCE_MM:
            adopt_lidar_center_estimate(tile_map, {"x_mm": None, "y_mm": y})
            log_black_recovery(lidar, view, "BLACK_RETREAT_COMPLETE", target=target, estimated_y_mm=y)
            return not stopping.is_set()
        if (y < 0.0 or attempt == BLACK_CENTER_MAX_STEPS
                or (previous_y is not None and y >= previous_y - BLACK_RETREAT_MIN_PROGRESS_MM)):
            log_black_recovery(lidar, view, "BLACK_CENTER_OUTSIDE_TOLERANCE", target=target, estimated_y_mm=y)
            return False
        previous_y = y
        if not retreat_from_black(motors, lidar, stopping,
                                  min(y, BLACK_CENTER_BACK_STEP_MM), budget):
            log_black_recovery(lidar, view, "BLACK_RETREAT_INCOMPLETE", target=target)
            return False
    return False


def approach_front_before_turn(motors: Motors, lidar: MS200, view: SharedView,
                               stopping: threading.Event, args: argparse.Namespace,
                               initial_clearance: float,
                               color_camera: Optional[ColorCamera] = None,
                               ) -> Optional[float]:
    """同じタイルの前壁まで接近し、実測で停止距離に達した場合だけ移動量を返す。"""
    stop_mm = args.stop_command_cm * 10.0
    max_travel = max(0.0, initial_clearance - stop_mm) + FRONT_APPROACH_EXTRA_MM
    deadline = time.monotonic() + args.turn_timeout_seconds
    previous_left, previous_right = motors.encoder_pair()
    travelled = 0.0
    verify_after = None
    started_at = time.monotonic()
    dx, dy = tile_map.STEPS[tile_map.heading]
    origin_tile = (tile_map.x, tile_map.y)
    front_tile = (tile_map.x + dx, tile_map.y + dy)
    check_black = (origin_tile not in tile_map.blue_tiles and front_tile not in tile_map.blue_tiles)
    try:
        while not stopping.is_set():
            current_left, current_right = motors.encoder_pair()
            travelled += (abs(signed_encoder_delta(current_left, previous_left))
                          + abs(signed_encoder_delta(current_right, previous_right))) / 2.0 * (
                              math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
            previous_left, previous_right = current_left, current_right
            if check_black and color_camera is not None and color_camera.black_seen_since(started_at):
                motors.stop(force=True)
                left, right = motors.encoder_pair()
                latest_blue = color_camera.latest_blue_at()
                if latest_blue is not None and latest_blue >= started_at:
                    continue
                coast = (abs(signed_encoder_delta(left, previous_left))
                         + abs(signed_encoder_delta(right, previous_right))) / 2.0
                travelled += coast * (math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
                if not recover_from_black_tile(motors, lidar, view, stopping, args, front_tile, travelled):
                    raise RuntimeError("前壁接近中の黒タイルからの後退または補正が完了しませんでした")
                return 0.0
            scan = lidar.snapshot()
            check_lidar(lidar, scan)
            frame, _, front, left, right, left_ahead, right_ahead = process_and_render(
                scan, travelled, "BEFORE TURN: APPROACH FRONT", render_images=view.image_output_enabled)
            view.update(frame)
            if front is None:
                front, _ = front_wall_measurement(pipeline_for_scan(scan).lines,
                                                  initial_clearance + FRONT_TURN_BOUNDARY_TOLERANCE_MM)
            now = time.monotonic()
            if now >= deadline:
                print("[TURN APPROACH] 停止距離を確認できず時間上限。旋回せず停止")
                return None
            if verify_after is not None and now < verify_after:
                stopping.wait(CONTROL_INTERVAL_SECONDS)
                continue
            if front is None or not math.isfinite(front):
                motors.stop()
                stopping.wait(CONTROL_INTERVAL_SECONDS)
                continue
            if front <= stop_mm:
                if verify_after is not None:
                    print(f"[TURN APPROACH] 停止した状態で規定距離を確認: front={front:.1f}mm")
                    return travelled
                motors.stop(force=True)
                verify_after = time.monotonic() + POINT_LIFETIME_SECONDS + CONTROL_INTERVAL_SECONDS
                stopping.wait(CONTROL_INTERVAL_SECONDS)
                continue
            verify_after = None
            if travelled >= max_travel or front > initial_clearance + FRONT_APPROACH_EXTRA_MM:
                print("[TURN APPROACH] 未到達で接近上限。旋回せず停止")
                return None
            distance_error, angle_error, _ = running_wall_guidance(
                scan, left, right, left_ahead, right_ahead)
            correction = int(np.clip(args.steering_sign * (
                KP_WALL_DISTANCE * distance_error + KP_WALL_ANGLE * angle_error),
                -MAX_STEERING, MAX_STEERING))
            motors.drive(*mix_motor_power(NEAR_WALL_POWER, correction), scaled=False)
            stopping.wait(CONTROL_INTERVAL_SECONDS)
        return None
    finally:
        motors.stop(force=True)


def navigation_turn(motors: Motors, lidar: MS200, view: SharedView,
                    stopping: threading.Event, desired_heading: int,
                    args: argparse.Namespace, color_camera: Optional[ColorCamera] = None) -> Optional[bool]:
    """True=完了、False=失敗、None=接近後の地図で進路の再選択が必要。"""
    relative = (desired_heading - tile_map.heading) % 4
    if relative == 0:
        return True
    direction, nominal = {1: ("RIGHT", 90), 2: ("LEFT", 180),
                          3: ("LEFT", 90)}[relative]
    reference = lidar.snapshot()
    check_lidar(lidar, reference)
    before_lines = capture_hough_scan(reference)
    stop_mm = args.stop_command_cm * 10.0
    wall_limit = tile_boundary_clearance_mm(tile_map, 0) + FRONT_TURN_BOUNDARY_TOLERANCE_MM
    front, _ = front_wall_measurement(before_lines.lines, wall_limit)
    # 地図の「現タイルに壁あり」と走行の「停止距離へ到達」を分離する。
    # 次タイル奥の壁が見えているだけの分岐・探索旋回には適用しない。
    dx, dy = tile_map.STEPS[tile_map.heading]
    front_tile = (tile_map.x + dx, tile_map.y + dy)
    if (front is not None and math.isfinite(front)
            and stop_mm < front <= wall_limit and front_tile not in tile_map.black_tiles):
        approach_mm = max(0.0, front - stop_mm)
        view.set_next_action(f"前壁接近 前進 {approach_mm / 10.0:.1f}cm ({approach_mm:.0f}mm)")
        print(f"[TURN APPROACH] front={front:.1f}mm > stop={stop_mm:.1f}mm。先に接近")
        tile_map.begin_forward_segment()
        distance = approach_front_before_turn(motors, lidar, view, stopping, args, front,
                                              color_camera=color_camera)
        if stopping.is_set():
            return False
        if front_tile in tile_map.black_tiles:
            view.set_next_action("黒タイルから後退・進路再探索")
            return None
        if distance is None:
            view.set_turn_message("前壁の規定距離を確認できないため旋回待機")
            view.set_next_action("前壁未確認のため旋回待機")
            return False
        stopped_at = motors.stopped_since
        walls = observe_tile_walls(lidar, view, stopping, front_stop=False, motors=motors)
        if stopping.is_set():
            return False
        colors = (color_camera.arrival_colors(stopped_at, reached_target=False)
                  if color_camera is not None and stopped_at is not None else ())
        tile_map.finish_forward(distance, {}, camera_colors=colors)
        walls = observe_tile_walls(lidar, view, stopping, motors=motors)
        # 接近が5cm未満でも、新規辺の記録と独立2回一致辺の訂正を反映する。
        tile_map.refresh_wall_observation(walls)
        approach_latest = lidar.snapshot()
        check_lidar(lidar, approach_latest)
        tile_map.reconcile_verified_walls(walls, classify_scan_walls(approach_latest))
        print("[TURN APPROACH] 停止観測後に進路を再探索")
        view.set_turn_message("接近完了: 地図更新・進路再探索")
        view.set_next_action("接近完了・進路再探索")
        return None
    # 通常旋回は既存のHough＋エンコーダ処理。終了後は全距離の側壁で補正する。
    turn_label = {1: "右90°旋回", 2: "180°Uターン", 3: "左90°旋回"}[relative]
    view.set_next_action(turn_label)
    coarse, expected_rot, _ = front_wall_turn_plan(
        before_lines.lines, direction, nominal, args.stop_command_cm * 10.0)
    expected = expected_turn_scan(before_lines, expected_rot)
    view.reset_turn()
    view.update_turn_scan("before", before_lines)
    view.update_turn_scan("expected", expected)
    tile_map.begin_turn()
    rotation = turn_in_place(
        motors, lidar, view, 0.0, stopping, direction, coarse,
        args.turn_power,
        args.turn_90_counts * (args.turn_180_scale if nominal == 180 else args.turn_90_scale),
        args.turn_timeout_seconds,
    )
    if stopping.is_set():
        return False
    if nominal != 180:
        tile_map.turn(direction, nominal, rotation)
    wait_after_turn(lidar, view, stopping, args.turn_settle_seconds)
    if stopping.is_set():
        return False
    if nominal == 180:
        verified = align_to_expected_scan(
            motors, lidar, view, stopping, expected, expected_rot,
            min(ALIGNMENT_POWER, args.turn_power),
            args.turn_90_counts * args.turn_180_scale,
            args.turn_timeout_seconds, stop_mm, verify_uturn=True,
        )
        if stopping.is_set():
            return False
        if verified:
            with view.lock:
                residual = view.turn_error_deg
            tile_map.turn(direction, nominal, rotation, verified_residual=residual)
            return True
        with view.lock:
            motor_failed = (view.turn_message == "角度補正のモーター異常により停止")
        if motor_failed:
            return False
        # Uターン後のHough照合が不成立でも停止固着させず、
        # 方位を180度更新したうえで全距離側壁平行補正へフォールバックする。
        print(f"[UTURN FALLBACK] Hough照合未確定 ({view.turn_message})。"
              "全距離側壁平行補正へ切替えて続行します")
        tile_map.turn(direction, nominal, rotation)
        return align_sidewalls_unlimited(motors, lidar, view, stopping, args, phase="TURN")
    # 同じ誤差へHough追加補正と側壁補正を二重適用しない。
    return align_sidewalls_unlimited(motors, lidar, view, stopping, args, phase="TURN")

# display_manager5.pyだけがGPIO17を物理的に確保する。
ROBOT_BUTTON_SOCKET = Path(os.environ.get("ROBOT_BUTTON_SOCKET", "/dev/shm/robocup_gpio22_press.sock"))


class RobotButtonPressReceiver:
    """UNIX datagramでGPIO17の押下を受け取る。GPIO17ピンは操作しない。"""

    def __init__(self, callback):
        self.callback = callback
        self.stop_event = threading.Event()
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.thread = None
        try:
            ROBOT_BUTTON_SOCKET.parent.mkdir(parents=True, exist_ok=True)
            # 排他ロックを確保したrobot_mapping5だけが起動するため、残骸を除去可能。
            try:
                ROBOT_BUTTON_SOCKET.unlink()
            except FileNotFoundError:
                pass
            self.socket.bind(str(ROBOT_BUTTON_SOCKET))
            os.chmod(ROBOT_BUTTON_SOCKET, 0o666)
            self.socket.settimeout(0.2)
            self.thread = threading.Thread(target=self._listen, name="gpio22-button-ipc", daemon=True)
            self.thread.start()
            print(f"[GPIO17] display_managerからの押下受信を開始: {ROBOT_BUTTON_SOCKET}")
        except BaseException:
            self.socket.close()
            raise

    def _listen(self):
        while not self.stop_event.is_set():
            try:
                message = self.socket.recv(32)
            except socket.timeout:
                continue
            except OSError:
                if not self.stop_event.is_set():
                    print("[GPIO17] ボタン受信ソケットが閉じました")
                return
            if message == b"PRESS":
                try:
                    self.callback()
                except Exception as exc:
                    print(f"[GPIO17] 押下コールバックでエラー: {exc}")

    def close(self):
        self.stop_event.set()
        self.socket.close()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        try:
            ROBOT_BUTTON_SOCKET.unlink()
        except FileNotFoundError:
            pass


def notify_retry_display() -> None:
    """GPIO27で停止した後、display_managerへ2秒のRETRY優先表示を通知。"""
    try:
        RETRY_SIGNAL_PATH.parent.mkdir(parents=True, exist_ok=True)
        tmp = RETRY_SIGNAL_PATH.with_name(RETRY_SIGNAL_PATH.name + f".{os.getpid()}.tmp")
        tmp.write_text(str(time.time_ns()), encoding="ascii")
        os.replace(tmp, RETRY_SIGNAL_PATH)
    except OSError as exc:
        print(f"[RETRY LOGO] 通知失敗（停止動作は継続）: {exc}")


class EmergencyRestartButtons:
    """GPIO27の緊急停止を走行ループより優先し、ソフト再起動を要求する。"""

    def __init__(self):
        try:
            from gpiozero import Button
        except ImportError as exc:
            raise RuntimeError(
                "gpiozeroが必要です。Raspberry Piで .venv/bin/python -m pip install gpiozero "
                "または環境に合わせて apt install python3-gpiozero を実行してください"
            ) from exc
        self.reset_requested = threading.Event()
        self.start_requested = threading.Event()
        self.exit_requested = threading.Event()
        self._last_start_press: Optional[float] = None
        self._lock = threading.RLock()
        self._stopping: Optional[threading.Event] = None
        self._motors: Optional[Motors] = None
        # GPIO17の赤ボタンはdisplay_managerが所有。走行側はGPIO27のみを確保する。
        self.btn3 = Button(27, pull_up=True, bounce_time=0.05)
        self.btn3.when_pressed = self._emergency_press
        try:
            self.btn1_receiver = RobotButtonPressReceiver(self._start_press)
        except Exception:
            self.btn3.close()
            raise
        print("[GPIO] 赤ボタン=GPIO17: display_manager経由 / Button3=GPIO27: 緊急停止と再待機")

    def _start_press(self) -> None:
        """0.5秒以内の2連打は、始動操作よりも優先して終了する。"""
        now = time.monotonic()
        with self._lock:
            double = (self._last_start_press is not None
                      and now - self._last_start_press <= 0.5)
            self._last_start_press = None if double else now
        if double:
            print("[GPIO] Button1 x2 / 0.5s: 終了・モーター最優先停止")
            self.exit_requested.set()
            self.reset_requested.set()  # 再加速ガードと同じラッチを使用する
            self.start_requested.clear()
            with self._lock:
                stopping, motors = self._stopping, self._motors
            if stopping is not None:
                stopping.set()
            if motors is not None:
                try:
                    motors.emergency_stop()
                except Exception as exc:
                    print(f"[EXIT] モーター停止命令エラー: {exc}")
            tile_map.suspend_updates()
        elif not self.reset_requested.is_set() and not self.btn3.is_pressed:
            self.start_requested.set()
            print("[GPIO] Button 1 pressed: single/ダブル判定待ち")

    def _emergency_press(self) -> None:
        # 最初にラッチ。以降、モーターのdrive()は非ゼロ出力を無視する。
        self.reset_requested.set()
        self.start_requested.clear()
        with self._lock:
            stopping = self._stopping
            motors = self._motors
        if stopping is not None:
            stopping.set()
        print("[EMERGENCY] GPIO27 Button3: 全輪停止→再初期化→待機")
        if motors is not None:
            try:
                motors.emergency_stop()
            except Exception as exc:
                print(f"[EMERGENCY] モーターへの停止命令に失敗: {exc}")
                # 通信断でも停止保証はできないため外部モーター電源の遮断が必要。
        # 最優先のモーター停止命令を妨げないよう、その後でマップを凍結する。
        tile_map.suspend_updates()
        notify_retry_display()  # モーター停止命令を優先した後に表示要求
        print("[EMERGENCY] 現在のタイル地図・方位・JSONを変更せず保持")

    def begin_cycle(self, stopping: threading.Event) -> None:
        with self._lock:
            self._stopping = stopping
            self._motors = None
            self.reset_requested.clear()
            self.start_requested.clear()
        self._last_start_press = None

    def attach_motors(self, motors: Motors) -> None:
        with self._lock:
            self._motors = motors
            if self.reset_requested.is_set():
                motors.emergency_stop()

    def detach_motors(self) -> None:
        with self._lock:
            self._motors = None

    def wait_for_start(self, stopping: threading.Event, allow_enter: bool = True) -> bool:
        """待機中は駆動しない。ボタン1またはVS CodeターミナルのEnterで開始。"""
        self.start_requested.clear()  # 走行中に押されたボタン1を持ち越さない
        message = ("赤ボタン(GPIO17)またはEnter" if allow_enter else "赤ボタン(GPIO17)のみ")
        print(f"[STANDBY] モーター停止中。{message}で走行開始。")
        stdin_enabled = allow_enter and sys.stdin is not None and sys.stdin.isatty()
        while not stopping.is_set() and not self.reset_requested.is_set():
            if self.btn3.is_pressed:
                stopping.wait(0.05)
                continue
            if self.start_requested.is_set():
                # ダブル押下が成立する0.5秒間はモーター起動しない。
                with self._lock:
                    first_press = self._last_start_press
                if first_press is not None and time.monotonic() - first_press < 0.5:
                    stopping.wait(0.02)
                    continue
                self.start_requested.clear()
                return not self.exit_requested.is_set()
            if stdin_enabled:
                try:
                    readable, _, _ = select.select([sys.stdin], [], [], 0)
                    if readable:
                        if sys.stdin.readline():
                            return not stopping.is_set() and not self.reset_requested.is_set()
                        stdin_enabled = False  # EOF時はGPIO入力のみ
                except (OSError, ValueError):
                    stdin_enabled = False
            stopping.wait(0.03)
        return False

    def wait_button3_release(self) -> None:
        if self.btn3.is_pressed:
            print("[EMERGENCY] Button3を離すと待機モードで再初期化します")
        while self.btn3.is_pressed:
            time.sleep(0.05)

    def close(self) -> None:
        # 先に受信スレッドを終了してからボタンと制御状態を破棄する。
        self.btn1_receiver.close()
        self.btn3.when_pressed = None
        self.btn3.close()


def _robot_process_ancestors() -> set[int]:
    """現在の実行を起動した親プロセス群を調べる（VS Code/debugpy対策）。

    debugpy launcher のコマンドラインにも robot_mapping5.py が含まれるが、
    この launcher は同じ実行の親であり、別のロボット制御プロセスではない。
    """
    ignored = {os.getpid()}
    pid = os.getpid()
    for _ in range(64):
        try:
            status = Path(f"/proc/{pid}/status").read_text(encoding="ascii")
            ppid_line = next((line for line in status.splitlines()
                              if line.startswith("PPid:")), None)
            if ppid_line is None:
                break
            parent = int(ppid_line.split()[1])
        except (OSError, ValueError, IndexError):
            break
        if parent <= 1 or parent in ignored:
            break
        ignored.add(parent)
        pid = parent
    return ignored


def _active_robot_processes() -> list[tuple[int, str]]:
    """本当に別に動いている robot_mapping5.py の実行を検出する。"""
    found = []
    proc = Path("/proc")
    if not proc.exists():
        return found
    ignored_pids = _robot_process_ancestors()
    for item in proc.iterdir():
        if not item.name.isdecimal():
            continue
        candidate_pid = int(item.name)
        if candidate_pid in ignored_pids:
            continue
        try:
            arguments = (item / "cmdline").read_bytes().split(b"\0")
            arguments = [os.fsdecode(arg) for arg in arguments if arg]
        except (OSError, ValueError):
            continue
        if not arguments:
            continue
        try:
            if (item / "stat").read_text(encoding="ascii").split(") ", 1)[1].split()[0] == "Z":
                continue
        except (OSError, IndexError):
            continue
        binary = os.path.basename(arguments[0]).lower()
        if not ("python" in binary or "debugpy" in binary):
            continue
        if any(os.path.basename(arg) in {"robot_mapping5.py", "robot_mapping6.py"} for arg in arguments[1:]):
            found.append((candidate_pid, " ".join(arguments)[:200]))
    return found


def _acquire_robot_instance_lock():
    """二重起動を禁止する。debugpyの親プロセスは除外して判定する。"""
    lock_path = "/tmp/robocup_robot_mapping5.lock"
    writable = True
    try:
        # sticky /tmp (fs.protected_regular=1) で他UID所有の既存ファイルにO_CREATするとPermissionErrorになるのを回避
        fd = os.open(lock_path, os.O_RDWR | os.O_CLOEXEC)
    except FileNotFoundError:
        fd = os.open(lock_path, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o666)
        try:
            os.chmod(lock_path, 0o666)
        except OSError:
            pass
    except PermissionError:
        fd = os.open(lock_path, os.O_RDONLY | os.O_CLOEXEC)
        writable = False
    lock = os.fdopen(fd, "r+" if writable else "r", encoding="ascii")
    try:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        others = _active_robot_processes()
        if others:
            details = "; ".join(f"PID={pid}: {cmd}" for pid, cmd in others[:5])
            raise RuntimeError(
                "robot_mapping5.pyが既に実行されています。二重起動はモーター競合の危険があるため停止しました。 "
                + details + "。既存プログラムを安全に停止してから再実行してください。"
            )
        if writable:
            try:
                lock.seek(0)
                lock.truncate()
                lock.write(str(os.getpid()) + "\n")
                lock.flush()
            except OSError:
                pass
    except BaseException:
        lock.close()
        raise
    return lock


def run(args: argparse.Namespace) -> None:
    # プロセス・モーターの二重起動を防止。リスタート時も同じロックを維持。
    instance_lock = _acquire_robot_instance_lock()
    color_camera = None
    letter_cameras = {}
    try:
        buttons = EmergencyRestartButtons()
        try:
            if args.color_camera is not None:
                color_camera = ColorCamera(args.color_camera, tuple(args.color_roi),
                                           red_threshold=args.red_coverage_threshold,
                                           blue_threshold=args.blue_coverage_threshold)
                color_camera.thread.start()
            if not getattr(args, "no_letter_cameras", False):
                # 同一デバイスを複数の用途で開かない。
                sources = set()
                if color_camera is not None:
                    floor_source = color_camera.source
                    sources.add(Path(f"/dev/video{floor_source}" if floor_source.isdecimal() else floor_source).resolve())
                for side in ("left", "right"):
                    source = getattr(args, f"{side}_letter_camera", None)
                    if source is None:
                        continue
                    path = Path(f"/dev/video{source}" if source.isdecimal() else source).resolve()
                    if path not in sources:
                        camera = WallSymbolCamera(source)
                        letter_cameras[side] = camera
                        sources.add(path)
                        camera.thread.start()
            wall_log = WallObservationLog(args.angle_offset) if not args.no_log else None
            restarting = False
            while True:
                if restarting:
                    buttons.wait_button3_release()
                stopping = threading.Event()
                buttons.begin_cycle(stopping)
                GOAL_DISPLAY_ACTIVE.clear()
                BLUE_DISPLAY_ACTIVE.clear()
                try:
                    _run_unlocked(args, buttons, stopping, restart_standby=restarting,
                                  color_camera=color_camera, wall_log=wall_log,
                                  letter_cameras=letter_cameras)
                except Exception as exc:
                    if not buttons.reset_requested.is_set():
                        raise
                    print(f"[EMERGENCY] 停止要求中の例外は再初期化で回復します: {exc}")
                if buttons.exit_requested.is_set():
                    print("[EXIT] Button1 double press: 終了")
                    break
                if not buttons.reset_requested.is_set():
                    break
                # 同一プロセスでLiDAR・Web・地図・モーターを再生成する。
                # debugpy接続を維持でき、プロセスが二重起動することもない。
                restarting = True
                print("[EMERGENCY] 再初期化してSTANDBYへ移行します")
        finally:
            buttons.close()
    finally:
        cameras = list(letter_cameras.values())
        if color_camera is not None:
            cameras.append(color_camera)
        for camera in cameras:
            camera.stopping.set()
        for camera in cameras:
            if camera.thread.ident is not None:
                camera.thread.join(timeout=2.0)
        instance_lock.close()


def _json_safe(value):
    """JSON直列化できないnumpy型・set・Path・NaN等を安全なPython型へ変換する。"""
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, np.generic):
        return _json_safe(value.item())
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    if isinstance(value, (set, frozenset)):
        items = [_json_safe(v) for v in value]
        try:
            return sorted(items)
        except TypeError:
            return items
    return str(value)


def summarize_lidar_scan(scan: Optional[Scan], include_center: bool = True) -> Optional[dict]:
    """MS200の360°LiDARスキャンをAI解析向けに軽量・高密度な辞書へ要約する。"""
    if scan is None:
        return None
    try:
        points = np.asarray(scan.points)
        if points.ndim != 2 or points.shape[1] < 2 or len(points) == 0:
            return {"ts": round(float(getattr(scan, "timestamp", 0.0)), 3), "n_pts": 0}
        valid = (np.isfinite(points[:, 0]) & np.isfinite(points[:, 1])
                 & (points[:, 1] > ROBOT_RADIUS_MM))
        n_pts = int(np.count_nonzero(valid))
        summary: dict = {
            "ts": round(float(getattr(scan, "timestamp", 0.0)), 3),
            "n_pts": n_pts,
            "maze_inner_mm": (round(float(_MAZE_INNER_WIDTH_MM), 1)
                              if _MAZE_INNER_WIDTH_MM is not None else None),
        }
        if n_pts == 0:
            return summary
        ang = points[valid, 0] % 360.0
        dist = points[valid, 1]
        # 15°刻み24セクター(0°=前, 90°=右, 180°=後, 270°=左): [min_mm, median_mm, count]
        sector_idx = (((ang + 7.5) % 360.0) // 15.0).astype(int)
        sectors: dict[str, list] = {}
        for idx in range(24):
            d_sec = dist[sector_idx == idx]
            if len(d_sec) > 0:
                sectors[str(idx * 15)] = [
                    round(float(np.min(d_sec)), 1),
                    round(float(np.median(d_sec)), 1),
                    int(len(d_sec)),
                ]
        summary["sectors_deg15"] = sectors
        # 前右後左(±10°)の最小・中央値・点数
        cardinal: dict[str, Optional[list]] = {}
        for label, deg in (("F", 0.0), ("R", 90.0), ("B", 180.0), ("L", 270.0)):
            diff = np.abs((ang - deg + 180.0) % 360.0 - 180.0)
            d_c = dist[diff <= 10.0]
            if len(d_c) > 0:
                cardinal[label] = [
                    round(float(np.min(d_c)), 1),
                    round(float(np.median(d_c)), 1),
                    int(len(d_c)),
                ]
            else:
                cardinal[label] = None
        summary["cardinal_mm"] = cardinal
        try:
            walls = classify_scan_walls(scan)
            summary["classified_walls"] = {
                "F": walls.get(0), "R": walls.get(1),
                "B": walls.get(2), "L": walls.get(3),
            }
        except Exception:
            pass
        try:
            front_hough = front_wall_clearance_mm(pipeline_for_scan(scan).lines)
            summary["front_hough_mm"] = (round(float(front_hough), 1)
                                         if front_hough is not None else None)
        except Exception:
            pass
        try:
            sw_angle, sw_count = measure_sidewall_parallel_unlimited(scan)
            summary["sidewall_deg"] = (round(float(sw_angle), 2)
                                       if sw_angle is not None and math.isfinite(sw_angle) else None)
            summary["sidewall_walls"] = int(sw_count) if sw_count is not None else 0
        except Exception:
            pass
        if include_center:
            try:
                cy, cinfo = estimate_post_turn_longitudinal_center(scan)
                summary["long_center"] = {
                    "y_mm": round(float(cy), 1) if cy is not None else None,
                    "info": _json_safe(cinfo),
                }
            except Exception:
                pass
        return summary
    except Exception:
        return None


def summarize_tile_map(tmap: TileMap, include_all_tiles: bool = False) -> dict:
    """タイルマップと現在姿勢をコンパクトな辞書へ要約する。"""
    def _compact_tile(tx: int, ty: int, t: dict) -> dict:
        known_map = t.get("known") or {}
        rec = {
            "N": t.get("N"), "E": t.get("E"), "S": t.get("S"), "W": t.get("W"),
            "known": "".join(d for d in ("N", "E", "S", "W") if known_map.get(d, False)),
            "A": t.get("A"), "B": t.get("B"), "C": t.get("C"), "D": t.get("D"),
            "visited": (tx, ty) in tmap.visited,
        }
        if t.get("silver_tile"):
            rec["silver"] = True
        if (tx, ty) in tmap.blue_tiles:
            rec["blue"] = True
        if t.get("camera_colors"):
            rec["colors"] = list(t.get("camera_colors"))
        return rec

    with tmap.lock:
        here_key = (tmap.x, tmap.y)
        here_tile = tmap.tiles.get(here_key)
        out: dict = {
            "rev": tmap.revision,
            "pose": {
                "x": tmap.x,
                "y": tmap.y,
                "heading": tmap.DIRECTIONS[tmap.heading],
                "angle_deg": round(float(tmap.heading_angle_deg), 1),
                "pos_mm": [round(float(tmap.position_mm[0]), 1),
                           round(float(tmap.position_mm[1]), 1)],
                "partial_mm": round(float(tmap.partial_mm), 1),
                "status": tmap.heading_status,
                "src": tmap.last_motion_source,
            },
            "here": _compact_tile(tmap.x, tmap.y, here_tile) if here_tile else None,
            "visited_n": len(tmap.visited),
            "tile_n": len(tmap.tiles),
            "cp": list(next(reversed(tmap.checkpoints))) if tmap.checkpoints else None,
        }
        if include_all_tiles:
            out["tiles"] = {
                f"{tx},{ty}": _compact_tile(tx, ty, t)
                for (tx, ty), t in sorted(tmap.tiles.items())
            }
            out["passages"] = [
                [f"{p[0]},{p[1]}" for p in sorted(edge)]
                for edge in sorted(tmap.confirmed_passages, key=lambda e: sorted(e))
            ]
        return out


class RunDiagnosticLogger:
    """v2の走行診断をRAMに保持し、ブラウザへJSONLで配信する。"""

    def __init__(self, enabled: bool = True) -> None:
        self._lock = threading.Lock()
        self.enabled = enabled
        self.started_at = time.monotonic()
        self.seq = 0
        self.filename = time.strftime("robot_log_%Y%m%d-%H%M%S.jsonl")
        self._lines: deque[bytes] = deque(maxlen=512)

    def snapshot(self) -> tuple[bytes, ...]:
        with self._lock:
            return tuple(self._lines)

    def log(self, event: str, *, scan: Optional[Scan] = None,
            include_all_tiles: bool = False, include_center: bool = True,
            view: Optional[SharedView] = None, **extra) -> None:
        if not self.enabled:
            return
        try:
            now_wall = time.time()
            ms = int((now_wall - int(now_wall)) * 1000)
            ts_str = time.strftime("%H:%M:%S", time.localtime(now_wall)) + f".{ms:03d}"
            with self._lock:
                self.seq += 1
                record: dict = {
                    "seq": self.seq,
                    "t": round(time.monotonic() - self.started_at, 3),
                    "ts": ts_str,
                    "event": event,
                    "map": summarize_tile_map(tile_map, include_all_tiles=include_all_tiles),
                }
                if view is not None:
                    with view.lock:
                        if view.motor_voltage_v is not None or view.motor_battery_ah is not None:
                            record["battery"] = {
                                "ah": view.motor_battery_ah,
                                "pct": view.motor_battery_pct,
                                "v": view.motor_voltage_v,
                                "cells": view.motor_battery_cells,
                            }
                if scan is not None:
                    record["lidar"] = summarize_lidar_scan(scan, include_center=include_center)
                for k, v in extra.items():
                    if v is not None:
                        record[k] = _json_safe(v)
                line = json.dumps(_json_safe(record), ensure_ascii=False, separators=(",", ":"))
                self._lines.append(line.encode("utf-8") + b"\n")
        except Exception:
            pass


def backup_previous_map(path: Path) -> Optional[Path]:
    """新規探索が既存のJSONを無断消去しないよう、起動前のマップを退避する。"""
    if not path.is_file():
        return None
    backup = path.with_name(
        f"{path.stem}.backup-{time.strftime('%Y%m%d-%H%M%S')}-{os.getpid()}{path.suffix}")
    backup.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(path, backup)  # 失敗時は例外。既存マップへ上書きを始めない。
    print(f"[MAP BACKUP] previous map preserved: {backup}")
    return backup


def _run_unlocked(args: argparse.Namespace, buttons: EmergencyRestartButtons,
                  stopping: threading.Event, restart_standby: bool = False,
                  color_camera: Optional[ColorCamera] = None,
                  wall_log: Optional[WallObservationLog] = None,
                  letter_cameras: Optional[dict[str, WallSymbolCamera]] = None) -> None:
    """停止を起点とした最短frontier探索。再起動時のマップは保持。"""
    global tile_map, _ACTIVE_RUN_LOGGER
    checkpoint_restored = False
    if restart_standby:
        tile_map.suspend_updates()
        checkpoint_restored = tile_map.restore_checkpoint()
        if not checkpoint_restored:
            print("[MAP] GPIO27: 銀タイル未記録のためスタート (0,0) に復帰")
    else:
        tile_map = TileMap()
        # LiDARを見るだけ／スタートボタンを押す前には既存JSONを書き換えない。
        # 開始決定後に旧JSONをバックアップし、新規探索用に初期化する。
    run_logger = RunDiagnosticLogger(enabled=not getattr(args, "no_log", False))
    _ACTIVE_RUN_LOGGER = run_logger
    lidar = MS200(args.lidar_port, args.lidar_baud, args.angle_offset)
    lidar.wall_observation_log = wall_log
    motors: Optional[Motors] = None
    view = SharedView(
        image_output_enabled=(args.browser_display or args.lcd_mode in
                              ("web", "lidar", "turn", "cycle")),
        battery_capacity_ah=args.battery_ah,
    )
    server: Optional[uvicorn.Server] = None
    lcd_thread: Optional[threading.Thread] = None
    previous_sigint, previous_sigterm = signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    command = "WAIT" if not args.view_only else "VIEW ONLY"
    black_check_since = 0.0
    last_blue_sample: Optional[float] = None
    distance_at_blue = 0.0
    returning = False
    last_route: Optional[tuple[tuple[int, int], ...]] = None
    current_target: Optional[tuple[int, int]] = None
    target_mm = RUN_DISTANCE_MM
    blue_center_mm = RUN_DISTANCE_MM
    forward_progress_mm = 0.0
    forward_progress_at = 0.0
    blue_entry_mm = math.inf
    blue_at_entry: Optional[float] = None
    last_held_blue_tile: Optional[tuple[int, int]] = None
    travelled = 0.0
    total_travelled = 0.0
    segment_no = 0
    last_render = 0.0
    last_control = 0.0
    last_guidance = 0.0
    pending_forward_angle: Optional[float] = None
    forward_align_cooldown_until = 0.0
    cached_guidance = (0.0, 0.0, "ANGLE ONLY: WAIT")
    center_retry_count = 0
    front_approach = FrontWallApproach()
    side_filter = SideWallFilter()
    blue_tracker = BlueTileTracker(
        coverage_threshold=args.blue_coverage_threshold,
        candidate_distance_mm=args.blue_candidate_mm,
    )
    red_tracker = RedForwardExtension(coverage_threshold=args.red_coverage_threshold)
    wall_clearance = None
    left_clearance = right_clearance = left_ahead = right_ahead = None
    previous_left = previous_right = 0
    segment_start_scan: Optional[Scan] = None
    start_lateral_error_mm = 0.0
    battery_thread: Optional[threading.Thread] = None
    standby_battery_stop = threading.Event()
    standby_battery_thread: Optional[threading.Thread] = None

    def record_navigation(event: str, **details) -> None:
        if wall_log is not None:
            with view.lock:
                turn_message = view.turn_message
            wall_log.record(event, tile_map, {}, {}, command=command,
                            target=current_target, segment_no=segment_no,
                            travelled_mm=round(travelled, 2), turn_message=turn_message, **details)

    try:
        if args.browser_display:
            server = start_web(view, args.web_port, color_camera, blue_tracker, red_tracker,
                               wall_log=wall_log, run_logger=run_logger, letter_cameras=letter_cameras)
        if args.lcd_mode != "off":
            lcd_thread = threading.Thread(
                target=lcd_mirror_loop,
                args=(view, stopping, args.lcd_mode, args.lcd_fps, args.lcd_cycle_seconds),
                daemon=True, name="lcd-file-mirror")
            lcd_thread.start()
        lidar.start()
        wait_for_lidar(lidar)
        if stopping.is_set():
            return
        print(f"{PROGRAM_VERSION}: Web={'ON' if args.browser_display else 'OFF'} / "
              f"ST7789={args.lcd_mode} / 最短frontier探索")
        # 待機中・view-only中もWeb右上のモーター用バッテリー残量をリアルタイム更新する。
        init_v, init_vs = probe_motor_battery_once(args.motor_port)
        if init_v is not None:
            view.set_motor_battery(init_v, init_vs)
            ah_str = f"{view.motor_battery_ah:.3f}A" if view.motor_battery_ah is not None else "--.---A"
            pct_str = f"{view.motor_battery_pct}%" if view.motor_battery_pct is not None else "--%"
            print(f"[BATTERY] モーター電圧={init_v:.2f}V -> 推定残量={ah_str} ({pct_str})")
        standby_battery_thread = threading.Thread(
            target=standby_battery_monitor_loop,
            args=(args.motor_port, view, standby_battery_stop),
            daemon=True, name="standby-battery-monitor")
        standby_battery_thread.start()
        run_logger.log(
            "RUN_START",
            scan=lidar.snapshot(),
            include_all_tiles=True,
            view=view,
            version=PROGRAM_VERSION,
            restart_standby=restart_standby,
            checkpoint_restored=checkpoint_restored,
            config={
                "tile_size_mm": RUN_DISTANCE_MM,
                "stop_command_cm": args.stop_command_cm,
                "turn_power": args.turn_power,
                "turn_90_counts": args.turn_90_counts,
                "turn_90_scale": args.turn_90_scale,
                "turn_180_scale": args.turn_180_scale,
                "battery_ah": args.battery_ah,
                "view_only": args.view_only,
            },
        )
        if args.view_only:
            while not stopping.is_set():
                render(lidar, view, 0.0, "VIEW ONLY")
                stopping.wait(RENDER_INTERVAL_SECONDS)
            return
        def start_motors() -> None:
            nonlocal motors, standby_battery_thread
            standby_battery_stop.set()
            if standby_battery_thread is not None:
                standby_battery_thread.join(timeout=2.0)
                standby_battery_thread = None
            if not stopping.is_set():
                motors = Motors(args.motor_port, emergency=buttons.reset_requested)
                buttons.attach_motors(motors)
                motors.start()

        if restart_standby:
            x, y = tile_map.x, tile_map.y
            retry_label = f"CP({x},{y})" if checkpoint_restored else "スタート(0,0)"
            view.set_next_action(f"{retry_label}の中央に置き、赤ボタンで自動旋回")
        else:
            view.set_next_action("スタート待機（赤ボタンで開始）")
        if view.image_output_enabled and not stopping.is_set():
            render(lidar, view, 0.0, "STANDBY: RED BUTTON")
        def show_wall_symbols_at_center():
            if args.lcd_mode == "off" or stopping.is_set() or not letter_cameras:
                return
            symbols = enqueue_wall_symbol_crops(view, letter_cameras)
            if symbols:
                record_navigation("WALL_SYMBOL_LCD_QUEUED", symbols=symbols,
                                  display_seconds=WALL_SYMBOL_DISPLAY_SECONDS)

        while True:
            if not buttons.wait_for_start(stopping, allow_enter=not restart_standby):
                return
            if stopping.is_set() or buttons.exit_requested.is_set():
                return
            for camera in (letter_cameras or {}).values():
                camera.take_crops(reset=True)
            if not restart_standby:
                break
            yaw, retry_scan = measure_retry_pose(lidar, view, stopping, motors)
            if stopping.is_set():
                return
            if yaw is not None:
                if motors is None:
                    start_motors()
                if stopping.is_set():
                    return
                view.set_next_action(f"復帰旋回 {tile_map.DIRECTIONS[tile_map.heading]}")
                try:
                    aligned_yaw = orient_retry(motors, lidar, view, stopping, args, yaw, retry_scan)
                except (RuntimeError, OSError) as exc:
                    view.set_next_action("リトライの旋回異常。黒ボタンで再待機")
                    record_navigation("RETRY_ROTATION_ERROR", error=str(exc))
                    while not stopping.is_set() and not buttons.exit_requested.is_set():
                        stopping.wait(0.1)
                    return
                if aligned_yaw is not None:
                    with tile_map.lock:
                        tile_map.heading_angle_deg = aligned_yaw
                        tile_map.heading_confirmation.update(
                            placed_angle_deg=yaw, verified_angle_deg=aligned_yaw)
                    record_navigation("RETRY_HEADING_VERIFIED", placed_angle_deg=yaw,
                                      verified_angle_deg=aligned_yaw)
                    show_wall_symbols_at_center()
                    break
            if stopping.is_set():
                return
            message = "方位や旋回を確認できません。中央に置き直して赤ボタン"
            record_navigation("RETRY_HEADING_BLOCKED", reason=message)
            view.set_next_action(message)
            print(f"[CHECKPOINT] {message}", flush=True)
        start_colors = color_camera.colors_since(0.0) if color_camera and not restart_standby else ()
        if tile_map.path is None:
            destination = Path(args.map_file).expanduser()
            if not destination.is_absolute():
                destination = DATA_ROOT / "tile_datafile" / destination
            destination = destination.resolve()
            backup_previous_map(destination)
            tile_map.path = destination
            tile_map.save()
        if motors is None:
            start_motors()
        if stopping.is_set():
            return
        run_v, run_vs, run_amps = motors.read_battery_state()
        if run_v is not None:
            view.set_motor_battery(run_v, run_vs, total_current_a=run_amps, dt_seconds=0.0)
        battery_thread = threading.Thread(
            target=motor_battery_monitor_loop,
            args=(motors, view, stopping),
            daemon=True, name="motor-battery-monitor")
        battery_thread.start()
        if restart_standby:
            tile_map.resume_updates()
            with tile_map.lock:
                tile_map.heading_status = "CHECKPOINT_RESUMED" if checkpoint_restored else "START_RESUMED"
                tile_map.save()
            run_logger.log("CHECKPOINT_RESUMED", scan=lidar.snapshot(), view=view, include_all_tiles=True)
            print("[MAP] GPIO27後はマップ保持。5cm以上前進して通常停止するまで更新しない")
        else:
            # 元の初回スタート姿勢合わせは維持する。
            # 初回姿勢合わせは保持。タイル末の平行補正は専用処理で行う。
            if not align_before_forward(motors, lidar, view, stopping,
                                        min(ALIGNMENT_POWER, args.turn_power),
                                        args.stop_command_cm * 10.0):
                return
            # スタートタイルだけ0cmの停止観測で作成する。
            observed_since = motors.stopped_since if motors.stopped_since is not None else time.monotonic()
            start_walls = observe_tile_walls(lidar, view, stopping, motors=motors)
            if stopping.is_set():
                return
            colors = color_camera.arrival_colors(observed_since, reached_target=True) if color_camera else ()
            if not colors and "silver" in start_colors:
                colors = start_colors
            tile_map.finish_forward(0.0, start_walls, camera_colors=colors)
            # 初期タイルの観測直後も進行方向の前後ずれのみを推定して次の進行量へ反映（左右ずれは無視）。
            initial_scan = lidar.snapshot()
            check_lidar(lidar, initial_scan)
            initial_y, initial_center_info = estimate_post_turn_longitudinal_center(initial_scan)
            if (initial_y is not None
                    and adopt_lidar_center_estimate(tile_map, {"x_mm": None, "y_mm": initial_y}, reset_lateral=True)):
                print(f"[CENTER] START前後座標補正（左右ずれ無視）: {initial_center_info}")
            remember_retry_scan(initial_scan)
            remember_black_center(lidar, initial_scan)
            run_logger.log(
                "START_OBSERVED",
                scan=initial_scan,
                include_all_tiles=True,
                view=view,
                start_walls=dict(start_walls),
                start_confirmed=sorted(getattr(start_walls, "confirmed_edges", ())),
                camera_colors=list(colors),
                initial_y_mm=initial_y,
                initial_center_info=initial_center_info,
            )

        navigation_retryable = False
        ema_speed_mm_s = 0.0
        prev_lateral_error = 0.0
        has_prev_lateral = False

        def next_step() -> bool:
            """停止位置で再観測して経路を決定。障害物なら別候補へ再探索。"""
            nonlocal returning, last_route, current_target, target_mm
            nonlocal blue_entry_mm, blue_center_mm, blue_at_entry, last_held_blue_tile
            nonlocal forward_progress_at, forward_progress_mm
            nonlocal travelled, previous_left, previous_right, segment_start_scan
            nonlocal last_control, last_render, segment_no, command, side_filter
            nonlocal wall_clearance, left_clearance, right_clearance, left_ahead, right_ahead
            nonlocal start_lateral_error_mm, navigation_retryable
            nonlocal center_retry_count, last_guidance, cached_guidance
            nonlocal pending_forward_angle, forward_align_cooldown_until
            nonlocal front_approach, black_check_since, last_blue_sample, distance_at_blue
            nonlocal ema_speed_mm_s, prev_lateral_error, has_prev_lateral
            navigation_retryable = False
            if stopping.is_set():
                return False
            motors.stop(force=True)
            if mapped_forward_unvisited_plan(tile_map) is not None:
                # 帰還フラグや一時禁止辺より、地図に記録済みの未到達前方を優先する。
                if returning:
                    print("[NAV] 地図で前方が未到達・壁なし。帰還を解除して直進探索")
                returning = False
            # 壁で囲まれた条件を満たしていても、新しく見通せる未到達方向があれば
            # 早すぎる帰還判定を取り消して探索を優先する。
            if not returning and enclosed_exploration_complete(tile_map):
                completion_scan = lidar.snapshot()
                check_lidar(lidar, completion_scan)
                completion_live = live_open_directions(completion_scan, tile_map)
                with tile_map.lock:
                    here = (tile_map.x, tile_map.y)
                    outside_frontier = any(
                        (here[0] + tile_map.STEPS[d][0],
                         here[1] + tile_map.STEPS[d][1]) not in tile_map.visited
                        for d in completion_live
                    )
                if outside_frontier:
                    print("[NAV] 現在地から未到達方向を実測。GOAL判定より探索を優先します")
                else:
                    returning = True
            blocked: set[frozenset] = set()
            backtrack_reoriented = False
            # 通路手前に実障害物があれば、別方向を試す。無限旋回は避ける。
            for attempt in range(8):
                if stopping.is_set():
                    return False
                fresh = lidar.snapshot()
                check_lidar(lidar, fresh)
                # 再観測は未知辺だけ追加。既存の壁あり/なしは保持する。
                confirmed_walls = observe_tile_walls(lidar, view, stopping, motors=motors)
                if stopping.is_set():
                    return False
                tile_map.refresh_wall_observation(confirmed_walls)
                fresh = lidar.snapshot()
                check_lidar(lidar, fresh)
                fresh_walls = classify_scan_walls(fresh)
                reference = tile_map.black_center_reference
                if reference is None or reference[0] != (tile_map.x, tile_map.y):
                    remember_black_center(lidar, fresh)
                map_changed = tile_map.reconcile_verified_walls(confirmed_walls, fresh_walls)
                if wall_log is not None:
                    wall_log.record("WALL_MAP_RECONCILE", tile_map,
                                    {"latest": (fresh, fresh_walls)}, fresh_walls,
                                    observation_seq=wall_log.last_observation_seq,
                                    map_changed=map_changed)
                merged_live_walls = {}
                merged_confirmed = set(confirmed_walls.confirmed_edges)
                for relative in range(4):
                    if fresh_walls.get(relative) in (0, 1):
                        merged_live_walls[relative] = fresh_walls[relative]
                        if confirmed_walls.get(relative) == fresh_walls[relative]:
                            merged_confirmed.add(relative)
                    elif confirmed_walls.get(relative) in (0, 1):
                        merged_live_walls[relative] = confirmed_walls[relative]
                # 独立観測で一致した新規辺だけをマッピングし、単発ノイズでの誤固定を防ぐ。
                tile_map.sync_live_lidar_walls(ObservedWalls(merged_live_walls, merged_confirmed))
                live, live_blocked = navigation_directions(fresh, tile_map, walls=merged_live_walls)
                with tile_map.lock:
                    here = (tile_map.x, tile_map.y)
                    for d in live_blocked:
                        dx, dy = tile_map.STEPS[d]
                        blocked.add(_edge_key(here, (here[0] + dx, here[1] + dy)))
                    for d in live:
                        if d not in live_blocked:
                            dx, dy = tile_map.STEPS[d]
                            blocked.discard(_edge_key(here, (here[0] + dx, here[1] + dy)))
                forward_plan = mapped_forward_unvisited_plan(tile_map, blocked_edges=blocked)
                with tile_map.lock:
                    here = (tile_map.x, tile_map.y)
                    front_delta = tile_map.STEPS[tile_map.heading]
                    front_target = (here[0] + front_delta[0], here[1] + front_delta[1])
                    front_direction = tile_map.DIRECTIONS[tile_map.heading]
                    local_tile = tile_map.tiles.get(here, {})
                    print(f"[NAV FRONT] here={here}, heading={front_direction}, "
                          f"front={front_target}, visited={front_target in tile_map.visited}, "
                          f"known={local_tile.get('known', {}).get(front_direction, False)}, "
                          f"wall={local_tile.get(front_direction)}, "
                          f"mapped_priority={forward_plan is not None}")
                if forward_plan is not None:
                    returning = False
                verify_backtrack_front = False
                if returning:
                    route = shortest_return_path(tile_map, blocked_edges=blocked)
                    if route is None:
                        command = "RETURN: WAIT PATH"
                        view.set_next_action("帰還経路を再探索中")
                        navigation_retryable = True
                        print("[NAV] 帰還経路が未確定。停止してLiDAR再観測を待ちます")
                        return False
                    if len(route) == 1:
                        print("[GOAL] (0,0)到着。モーター停止・goal.png表示・待機")
                        run_logger.log("GOAL_REACHED", scan=fresh, include_all_tiles=True, view=view)
                        motors.stop(force=True)
                        motors.close()
                        buttons.detach_motors()
                        tile_map.suspend_updates()
                        if view.wall_symbol_display.has_pending():
                            GOAL_DISPLAY_ACTIVE.set()
                        else:
                            publish_goal_lcd()
                        command = "GOAL / STANDBY"
                        view.set_next_action("ゴール到達・停止待機")
                        while not stopping.is_set() and not buttons.exit_requested.is_set():
                            stopping.wait(0.05)
                        return False
                    decision = route
                    rule = "RETURN ORIGIN"
                else:
                    plan = forward_plan or shortest_unvisited_plan(
                        tile_map, min_known=2, live_open=live, blocked_edges=blocked)
                    if plan is None:
                        decision, verify_backtrack_front = goal_backtrack_step(
                            tile_map, blocked, allow_reorient=not backtrack_reoriented)
                        rule = "GOAL PATH ONE TILE"
                        if decision is None:
                            decision = shortest_observation_path(tile_map, blocked)
                            rule = "REOBSERVE UNKNOWN EDGE"
                            if decision is None:
                                command = "NAV: WAIT FRONTIER (UNKNOWN EDGES)"
                                view.set_next_action("経路を再探索中")
                                navigation_retryable = True
                                run_logger.log("NAV_WAIT_FRONTIER", scan=fresh, include_all_tiles=True, view=view,
                                               live_open=sorted(live), live_blocked=sorted(live_blocked))
                                print(f"[NAV] 未到達・ゴール・再観測への通路が未確認: "
                                      f"現在=({tile_map.x},{tile_map.y}), 到達={len(tile_map.visited)}")
                                return False
                    else:
                        decision = plan.path
                        rule = ("MAPPED FRONT UNVISITED" if forward_plan is not None else
                                "BOOTSTRAP 1-WALL" if plan.bootstrap else "FRONTIER >=2 WALLS")
                last_route = decision
                current_target = decision[1]
                desired = heading_toward(decision[0], decision[1])
                # BFSの経路全体ではなく、直近の1辺が壁を越えないことを旋回前にも確認。
                with tile_map.lock:
                    edge_allowed = current_target in set(_map_edges(
                        tile_map, (tile_map.x, tile_map.y), live, blocked))
                if not edge_allowed and not verify_backtrack_front:
                    blocked.add(_edge_key(decision[0], current_target))
                    continue
                if verify_backtrack_front:
                    backtrack_reoriented = True
                print(f"[NAV] {rule}: target={decision[-1]}, shortest={len(decision)-1}辺, "
                      f"next={current_target}, visited={len(tile_map.visited)}")
                previous_heading = tile_map.heading
                run_logger.log(
                    "NAV_DECISION",
                    scan=fresh,
                    include_center=False,
                    view=view,
                    attempt=attempt + 1,
                    rule=rule,
                    route=[list(pt) for pt in decision],
                    current_target=list(current_target),
                    from_heading=tile_map.DIRECTIONS[previous_heading],
                    desired_heading=tile_map.DIRECTIONS[desired],
                    live_open=[tile_map.DIRECTIONS[d] for d in sorted(live)],
                    live_blocked=[tile_map.DIRECTIONS[d] for d in sorted(live_blocked)],
                    confirmed_walls=dict(confirmed_walls),
                    confirmed_edges=sorted(getattr(confirmed_walls, "confirmed_edges", ())),
                )
                try:
                    turn_result = navigation_turn(motors, lidar, view, stopping, desired, args,
                                                  color_camera=color_camera)
                except (RuntimeError, OSError) as exc:
                    if not stopping.is_set():
                        hold_for_manual_retry(f"旋回または前壁接近を中断: {exc}")
                    return False
                if turn_result is None:
                    # 接近前の経路と一時禁止辺は破棄し、最新地図から次の動作を選ぶ。
                    blocked.clear()
                    current_target = None
                    last_route = None
                    command = "NAV: REPLAN AFTER FRONT APPROACH"
                    view.set_next_action("接近完了・進路再探索")
                    run_logger.log("NAV_REPLAN_AFTER_FRONT_APPROACH", scan=lidar.snapshot(), view=view)
                    continue
                if not turn_result:
                    command = "STOP: TURN ERROR"
                    view.set_next_action("旋回異常のため停止")
                    run_logger.log("TURN_ERROR", scan=lidar.snapshot(), include_all_tiles=True, view=view,
                                   from_heading=tile_map.DIRECTIONS[previous_heading],
                                   desired_heading=tile_map.DIRECTIONS[desired])
                    print("[NAV] 旋回制御が失敗しました。走行を停止します")
                    return False
                if stopping.is_set():
                    return False
                # 旋回後はLiDARで安全確認。既存の壁情報は通常観測では変更しない。
                fresh = lidar.snapshot()
                check_lidar(lidar, fresh)
                post_turn_walls = classify_scan_walls(fresh)
                tile_map.sync_live_lidar_walls(post_turn_walls)
                lines = pipeline_for_scan(fresh).lines
                clear = front_wall_clearance_mm(lines)
                fresh_open, fresh_blocked = navigation_directions(fresh, tile_map, walls=post_turn_walls)
                immediate_obstacle = (
                    (clear is not None and clear <= args.stop_command_cm * 10.0)
                    or raw_corridor_has_obstacle(
                        fresh, 0.0, ROBOT_RADIUS_MM + args.stop_command_cm * 10.0))
                if desired != previous_heading:
                    with view.lock:
                        t_err = view.turn_error_deg
                        t_msg = view.turn_message
                    run_logger.log(
                        "TURN_DONE",
                        scan=fresh,
                        view=view,
                        from_heading=tile_map.DIRECTIONS[previous_heading],
                        to_heading=tile_map.DIRECTIONS[desired],
                        turn_error_deg=t_err,
                        turn_message=t_msg,
                        front_clear_mm=clear,
                        immediate_obstacle=immediate_obstacle,
                        post_turn_walls=dict(post_turn_walls),
                    )
                if (tile_map.heading in fresh_blocked or immediate_obstacle
                        or (verify_backtrack_front and tile_map.heading not in fresh_open)):
                    front_dir = tile_map.DIRECTIONS[tile_map.heading]
                    motors.stop(force=True)
                    # この進路は停止・見直しになった。独立2回同値の辺を新規記録・訂正する。
                    verified = observe_tile_walls(lidar, view, stopping, motors=motors)
                    if stopping.is_set():
                        return False
                    tile_map.refresh_wall_observation(verified)
                    latest_blocked_scan = lidar.snapshot()
                    check_lidar(lidar, latest_blocked_scan)
                    tile_map.reconcile_verified_walls(verified, classify_scan_walls(latest_blocked_scan))
                    edge = _edge_key((tile_map.x, tile_map.y), current_target)
                    blocked.add(edge)
                    run_logger.log(
                        "NAV_STOP_AND_REPLAN",
                        scan=latest_blocked_scan,
                        include_all_tiles=True,
                        view=view,
                        attempt=attempt + 1,
                        front_dir=front_dir,
                        front_clear_mm=clear,
                        immediate_obstacle=immediate_obstacle,
                        verified_walls=dict(verified),
                        verified_confirmed=sorted(getattr(verified, "confirmed_edges", ())),
                    )
                    print(f"[NAV STOP & REPLAN] 前方({front_dir})で停止/迂回 (front={clear}mm)。"
                          f"確認できた不一致のみ訂正 (attempt={attempt+1})")
                    continue
                # 1タイル前進では出発前のLiDAR推定で前進距離を短縮しない。
                # 必ず1タイル分(RUN_DISTANCE_MM=320mm)または前壁停止閾値(10cm)まで前進し、
                # 到着停止後に傾き補正・無制限LiDAR前後中央微調整を行う。
                pre_move_adjusted_y: Optional[float] = None
                pre_move_phase = "旋回後" if desired != previous_heading else "直進前"
                pre_move_y, pre_move_center_info = estimate_post_turn_longitudinal_center(fresh)
                if (desired != previous_heading and pre_move_y is not None
                        and abs(pre_move_y) <= TILE_CENTER_FINE_TOLERANCE_MM):
                    show_wall_symbols_at_center()
                adopt_lidar_center_estimate(tile_map, {"x_mm": None, "y_mm": 0.0}, reset_lateral=True)
                target_mm = distance_to_next_center(tile_map, current_target)
                if target_mm < RUN_DISTANCE_MM:
                    target_mm = RUN_DISTANCE_MM
                print(f"[FORWARD FULL TILE] {pre_move_phase}: 1タイル前進目標={target_mm:.1f}mm "
                      f"(参考LiDAR前後ずれ={pre_move_y}, 到着後に中央補正を実施)")
                if 0.0 < target_mm < MAP_MIN_ADVANCE_MM:
                    # 位置推定で目的タイル中心の直前に来た場合に、<5cm判定で
                    # 無限待機するのを避ける。停止時5cm更新条件は維持。
                    print(f"[NAV] 残距離{target_mm:.1f}mmを最小走行{MAP_MIN_ADVANCE_MM:.0f}mmに補正")
                    target_mm = MAP_MIN_ADVANCE_MM
                if not MAP_MIN_ADVANCE_MM <= target_mm <= RUN_DISTANCE_MM * 1.6:
                    command = "STOP: BAD TARGET DISTANCE"
                    view.set_next_action("距離異常のため安全停止")
                    run_logger.log("BAD_TARGET_DISTANCE", scan=fresh, include_all_tiles=True, view=view,
                                   target_mm=target_mm, current_target=list(current_target))
                    print(f"[NAV] 地図位置と次タイル距離が不一致 ({target_mm:.1f}mm) 。安全停止")
                    return False
                start_lateral_error_mm = 0.0
                segment_no += 1
                center_retry_count = 0
                front_approach = FrontWallApproach()
                last_guidance = 0.0
                pending_forward_angle = None
                forward_align_cooldown_until = 0.0
                cached_guidance = (0.0, 0.0, "ANGLE ONLY: WAIT")
                travelled = 0.0
                tile_map.begin_forward_segment()
                blue_tracker.begin_segment(
                    (tile_map.x, tile_map.y),
                    current_target,
                    tile_map.DIRECTIONS[tile_map.heading],
                )
                red_tracker.begin_segment()
                blue_at_entry = None
                blue_center_mm = target_mm
                blue_entry_mm = max(MAP_MIN_ADVANCE_MM, blue_center_mm - RUN_DISTANCE_MM / 2.0)
                if blue_tracker.origin_is_blue:
                    blue_entry_mm = max(blue_entry_mm, blue_tracker.departure_ignore_mm)
                if last_held_blue_tile not in ((tile_map.x, tile_map.y), current_target):
                    last_held_blue_tile = None
                segment_start_scan = lidar.snapshot()
                previous_left, previous_right = motors.encoder_pair()
                side_filter = SideWallFilter()
                wall_clearance = left_clearance = right_clearance = left_ahead = right_ahead = None
                last_control = time.monotonic()
                forward_progress_at, forward_progress_mm = last_control, 0.0
                last_render = 0.0
                ema_speed_mm_s = 0.0
                prev_lateral_error = 0.0
                has_prev_lateral = False
                command = f"NAV {rule} S{segment_no} to {current_target}"
                black_check_since = time.monotonic()
                last_blue_sample = None
                distance_at_blue = 0.0
                if pre_move_adjusted_y is not None and abs(pre_move_adjusted_y) >= 1.0:
                    adjust_delta = -pre_move_adjusted_y
                    view.set_next_action(
                        f"前進 {target_mm / 10.0:.1f}cm ({target_mm:.0f}mm / 前後補正{adjust_delta:+.0f}mm)"
                    )
                else:
                    view.set_next_action(f"前進 {target_mm / 10.0:.1f}cm ({target_mm:.0f}mm)")
                run_logger.log(
                    "FORWARD_START",
                    scan=fresh,
                    include_center=False,
                    view=view,
                    segment_no=segment_no,
                    rule=rule,
                    phase=pre_move_phase,
                    current_target=list(current_target),
                    pre_move_y_mm=pre_move_y,
                    pre_move_adjusted_y_mm=pre_move_adjusted_y,
                    pre_move_center_info=pre_move_center_info,
                    target_mm=round(float(target_mm), 1),
                )
                motors.drive(BASE_POWER, BASE_POWER)
                return True
            navigation_retryable = True
            command = "NAV: WAIT CLEAR ROUTE"
            view.set_next_action("障害物回避・再探索待機")
            print("[NAV] 全候補で障害物を検出。停止状態で次回スキャンから再探索")
            return False

        def wait_for_route() -> bool:
            """経路情報不足で固定待機せず、停止状態で周期的に再探索。"""
            nonlocal command
            next_try = 0.0
            while not stopping.is_set() and not buttons.exit_requested.is_set():
                motors.stop(force=True)
                if navigation_retryable and time.monotonic() >= next_try:
                    next_try = time.monotonic() + 1.0
                    if next_step():
                        return True
                render(lidar, view, 0.0, command)
                stopping.wait(0.15)
            return False

        def hold_for_manual_retry(message: str) -> None:
            """駆動を停止し、Webとリトライ操作を受け付けたまま待機する。"""
            try:
                motors.stop(force=True)
            except (RuntimeError, OSError) as exc:
                message += f" / モーター停止通信エラー: {exc}"
            view.set_turn_message(message)
            view.set_next_action(message)
            record_navigation("MANUAL_RETRY_REQUIRED", error=message)
            print(f"[STOP] {message}", flush=True)
            if view.image_output_enabled and not stopping.is_set():
                try:
                    render(lidar, view, travelled, command)
                except (RuntimeError, OSError) as exc:
                    print(f"[STOP] 停止時のLiDAR表示を更新できません: {exc}", flush=True)
            while not stopping.is_set() and not buttons.exit_requested.is_set():
                stopping.wait(0.1)

        def handle_black_tile() -> Optional[bool]:
            nonlocal command, travelled, previous_left, previous_right, current_target, last_route
            nonlocal last_blue_sample, distance_at_blue
            if color_camera is None or current_target is None:
                return None

            blue_at = color_camera.latest_blue_at()
            if blue_at is not None and blue_at >= black_check_since and blue_at != last_blue_sample:
                last_blue_sample = blue_at
                distance_at_blue = travelled
            moved_past_blue = travelled - distance_at_blue >= BLACK_AFTER_BLUE_MIN_ADVANCE_MM
            if not moved_past_blue and blue_tracker.origin_is_blue:
                return None
            passed_blue_at = last_blue_sample if moved_past_blue else None
            previously_blue = current_target in tile_map.blue_tiles
            if not color_camera.black_seen_since(black_check_since, passed_blue_at=passed_blue_at,
                                                 previously_blue=previously_blue):
                return None
            try:
                motors.stop(force=True)
                if stopping.is_set():
                    return False
                left, right = motors.encoder_pair()
                latest_blue = color_camera.latest_blue_at()
                if latest_blue is not None and latest_blue >= black_check_since and latest_blue != passed_blue_at:
                    return None
                coast_counts = (abs(signed_encoder_delta(left, previous_left))
                                + abs(signed_encoder_delta(right, previous_right))) / 2.0
                travelled += coast_counts * (math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
                command = f"BLACK {current_target}: RETREAT"
                print(f"[BLACK] {current_target} を検出。実測前進量を後退")
                if not recover_from_black_tile(motors, lidar, view, stopping, args, current_target, travelled):
                    command = "STOP: BLACK RETREAT INCOMPLETE"
                    if not stopping.is_set():
                        hold_for_manual_retry("黒タイルからの後退または補正が完了しませんでした")
                    return False
                show_wall_symbols_at_center()
                travelled = 0.0
                current_target = None
                last_route = None
                return next_step() or wait_for_route()
            except (RuntimeError, OSError) as exc:
                command = "STOP: BLACK RETREAT OR REPLAN ERROR"
                if not stopping.is_set():
                    hold_for_manual_retry(f"黒タイルからの後退・進路再探索を中断: {exc}")
                return False

        if not next_step() and not wait_for_route():
            return

        while not stopping.is_set():
            black_recovered = handle_black_tile()
            if black_recovered is not None:
                if not black_recovered:
                    break
                continue
            now = time.monotonic()
            scan = lidar.snapshot()
            check_lidar(lidar, scan)
            if now - last_render >= RENDER_INTERVAL_SECONDS:
                (frame, _, wall_clearance, raw_left, raw_right,
                 raw_left_ahead, raw_right_ahead) = process_and_render(
                     scan, travelled, command, render_images=view.image_output_enabled)
                (left_clearance, right_clearance, left_ahead, right_ahead) = side_filter.update(
                    raw_left, raw_right, raw_left_ahead, raw_right_ahead, now)
                view.update(frame)
                last_render = now
            active_target_mm = blue_center_mm if blue_at_entry is not None else target_mm
            remaining_for_tick = active_target_mm - travelled
            control_interval = (
                CONTROL_INTERVAL_APPROACH_SECONDS
                if (remaining_for_tick <= FORWARD_APPROACH_WINDOW_MM
                    or (wall_clearance is not None and wall_clearance <= SLOWDOWN_CLEARANCE_MM + 40.0))
                else CONTROL_INTERVAL_SECONDS
            )
            if now - last_control < control_interval:
                stopping.wait(0.008)
                continue
            if stopping.is_set():
                break
            dt_ctrl = float(np.clip(now - last_control, 0.008, 0.25))
            current_left, current_right = motors.encoder_pair()
            dl = abs(signed_encoder_delta(current_left, previous_left))
            dr = abs(signed_encoder_delta(current_right, previous_right))
            previous_left, previous_right = current_left, current_right
            step_mm = ((dl + dr) / 2.0) * (math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
            travelled += step_mm
            total_travelled += step_mm
            inst_speed_mm_s = step_mm / dt_ctrl
            ema_speed_mm_s = inst_speed_mm_s if ema_speed_mm_s <= 0.0 else (0.60 * ema_speed_mm_s + 0.40 * inst_speed_mm_s)
            last_control = now
            if color_camera is not None:
                blue_ratio, blue_age, blue_fresh = color_camera.blue_measurement(now)
            else:
                blue_ratio, blue_age, blue_fresh = 0.0, None, False
            blue_tracker.update_forward(
                step_mm=step_mm,
                travelled_mm=travelled,
                blue_ratio=blue_ratio,
                sensor_age=blue_age,
                is_fresh=blue_fresh,
                pose_xy=(tile_map.x, tile_map.y),
                heading=tile_map.DIRECTIONS[tile_map.heading],
                motor_state="FORWARD",
            )
            if color_camera is not None:
                red_ratio, red_age, red_fresh = color_camera.red_measurement(now)
            else:
                red_ratio, red_age, red_fresh = 0.0, None, False
            if red_tracker.update_forward(step_mm=step_mm, red_ratio=red_ratio,
                                          sensor_age=red_age, is_fresh=red_fresh):
                target_mm += red_tracker.extension_mm
                run_logger.log("SPECIAL_RED_EXTEND", view=view, segment_no=segment_no,
                               red_streak_mm=round(red_tracker.red_streak_mm, 1),
                               extension_mm=red_tracker.extension_mm,
                               new_target_mm=round(target_mm, 1))
                print(f"[RED FORWARD] 連続{red_tracker.red_streak_mm:.1f}mmの赤を確認。"
                      f"目標前進を+{red_tracker.extension_mm:.1f}mm → {target_mm:.1f}mm "
                      f"(区間{segment_no}、重複加算なし)")
                command = f"RED +{red_tracker.extension_mm:.0f}mm S{segment_no}"
                view.set_next_action(
                    f"前進 {target_mm / 10.0:.1f}cm ({target_mm:.0f}mm / 赤+{red_tracker.extension_mm:.0f}mm)"
                )
            at_front_wall = wall_clearance is not None and wall_clearance <= args.stop_command_cm * 10.0
            # 下向きカメラは車体より前を見る。青を確認した区間を保持して中央まで進む。
            blue_visible_mm = (blue_entry_mm if blue_tracker.origin_is_blue
                               else max(MAP_MIN_ADVANCE_MM, blue_entry_mm - COLOR_VIEW_FORWARD_MM))
            if (blue_at_entry is None and color_camera is not None
                    and current_target != last_held_blue_tile and travelled >= blue_visible_mm):
                blue_at_entry = color_camera.recent_blue_at(black_check_since)
            at_target = (travelled >= blue_center_mm if blue_at_entry is not None else
                         front_approach.distance_stop(
                             travelled, target_mm, wall_clearance, args.stop_command_cm * 10.0))
            if at_front_wall or at_target:
                tile_processing_started = time.monotonic()
                pre_stop_speed = ema_speed_mm_s
                motors.stop(force=True)
                view.set_next_action("停止・周囲確認中")
                observed_since = time.monotonic()
                if stopping.is_set():
                    break
                stopping.wait(0.06)
                if stopping.is_set():
                    break
                # 停止後の最終エンコーダ差分（空走距離）を計測して移動距離へ加算する。
                final_left, final_right = motors.encoder_pair()
                stop_coast_mm = (abs(signed_encoder_delta(final_left, previous_left)) +
                                 abs(signed_encoder_delta(final_right, previous_right))) / 2.0 * (
                                     math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
                travelled += stop_coast_mm
                total_travelled += stop_coast_mm
                previous_left, previous_right = final_left, final_right
                update_adaptive_stop_lead(pre_stop_speed, stop_coast_mm)
                command = "STOP: FRONT WALL" if at_front_wall else "STOP: TILE CENTER"
                if front_approach.limit_mm is not None and not at_front_wall:
                    command = "STOP: FRONT APPROACH END"
                # 判定中の黒を、停止直後の次フレームまで待つ。確定した時点で即後退する。
                black_recovered = handle_black_tile()
                if color_camera and black_recovered is None and color_camera.black_pending(black_check_since):
                    record_navigation("BLACK_CONFIRM_AT_STOP", last_blue_at=last_blue_sample,
                                      distance_since_blue_mm=round(travelled - distance_at_blue, 1))
                    deadline = observed_since + BLACK_STOP_CONFIRM_WINDOW_SECONDS
                    while black_recovered is None and time.monotonic() < deadline:
                        if stopping.wait(0.02) or not color_camera.black_pending(black_check_since):
                            break
                        black_recovered = handle_black_tile()
                if black_recovered is not None:
                    if not black_recovered:
                        break
                    continue
                observe_tile_walls(lidar, view, stopping, front_stop=False, motors=motors)
                if stopping.is_set():
                    break
                wall_processing_done = time.monotonic()
                # 停止時は非破壊マージ。5cm未満は座標と属性を変更しない。
                # 経路はエンコーダ中心で、LiDAR位置補正は信頼性検査を通した場合だけ。
                stop_scan = lidar.snapshot()
                lidar_motion = estimate_forward_motion(segment_start_scan, stop_scan, travelled)
                lidar_distance = None if lidar_motion is None else lidar_motion[0]
                black_recovered = handle_black_tile()
                if black_recovered is not None:
                    if not black_recovered:
                        break
                    continue
                target_entered = current_target is not None and travelled >= blue_entry_mm
                observed_arrival = (
                    color_camera.arrival_colors(
                        observed_since, reached_target=target_entered, segment_started_at=black_check_since)
                    if color_camera is not None else ()
                )
                silver_confirmed_at_stop = (
                    color_camera is not None
                    and ("silver" in observed_arrival
                         or color_camera.silver_at_stop(observed_since, at_tile_center=target_entered))
                )
                if silver_confirmed_at_stop and "blue" not in observed_arrival:
                    blue_at_entry = None
                    colors = ("silver",)
                else:
                    colors = ("blue",) if blue_at_entry is not None else observed_arrival
                if ("blue" in colors and target_entered and lidar_distance is not None
                        and abs(travelled - blue_center_mm) <= TILE_CENTER_FINE_TOLERANCE_MM
                        and abs(lidar_distance - blue_center_mm) > TILE_CENTER_FINE_TOLERANCE_MM):
                    # 青の中央付近では、区間照合で境界側へ戻す前にエンコーダー位置を採用する。
                    # 停止後の局所LiDAR観測で必要な中心微調整を行う。
                    record_navigation("BLUE_CENTER_ODOMETRY", lidar_distance_mm=lidar_distance,
                                      center_mm=blue_center_mm)
                    lidar_distance = None
                # この停止点の地図座標を先に確定し、壁は更新後の姿勢で再観測する。
                if not tile_map.finish_forward(
                        travelled, {}, lidar_distance, camera_colors=colors,
                        expected_target=current_target, require_target=at_target and not at_front_wall):
                    if not stopping.is_set():
                        command = "STOP: TILE POSITION CONFLICT"
                        record_navigation("TILE_POSITION_CONFLICT", lidar_distance_mm=lidar_distance,
                                          required_arrival=at_target and not at_front_wall)
                        hold_for_manual_retry("到達タイルの位置が一致しないためマップを保留")
                    break
                walls = observe_tile_walls(lidar, view, stopping, motors=motors)
                tile_map.refresh_wall_observation(walls)
                if stopping.is_set():
                    break
                map_processing_done = time.monotonic()
                alignment_done = map_processing_done
                print(f"[NAV] STOP at {tile_map.x},{tile_map.y} after {travelled:.1f}mm")
                run_logger.log(
                    "FORWARD_STOP",
                    scan=stop_scan,
                    include_all_tiles=True,
                    view=view,
                    segment_no=segment_no,
                    stop_reason=command,
                    travelled_mm=round(float(travelled), 1),
                    target_mm=round(float(target_mm), 1),
                    lidar_distance_mm=(round(float(lidar_distance), 1)
                                       if lidar_distance is not None else None),
                    wall_clearance_mm=(round(float(wall_clearance), 1)
                                       if wall_clearance is not None else None),
                    camera_colors=list(colors),
                    observed_walls=dict(walls),
                    observed_confirmed=sorted(getattr(walls, "confirmed_edges", ())),
                )
                if "silver" in colors:
                    remember_retry_scan(lidar.snapshot())
                # マップは停止時だけ更新。角度補正はその後の独立した
                # 全距離LiDAR測定で行い、走行中の制御には一切混ぜない。
                if travelled >= MAP_MIN_ADVANCE_MM:
                    if not align_tile_end_unlimited(motors, lidar, view, stopping, args):
                        break
                    if stopping.is_set():
                        break
                    # 傾き補正旋回の残像点群が残らないよう、静止整定を確認してから前後ずれを測る。
                    stopping.wait(remaining_stop_settle(motors, POINT_LIFETIME_SECONDS + 0.10))
                    if stopping.is_set():
                        break
                    alignment_done = time.monotonic()
                    # 停止後の無制限距離LiDARから目標タイル中央に対する前後ずれを検証。
                    center_scan = lidar.snapshot()
                    check_lidar(lidar, center_scan)
                    long_y, long_info = estimate_post_turn_longitudinal_center(center_scan)
                    if long_y is not None and not adopt_lidar_center_estimate(
                            tile_map, {"x_mm": None, "y_mm": long_y}):
                        long_y = None
                    at_expected_tile = (tile_map.x, tile_map.y) == current_target
                    if (long_y is None and at_target and at_expected_tile
                            and abs(tile_map.partial_mm) <= POST_TURN_CENTER_MAX_ADJUST_MM):
                        long_y = tile_map.partial_mm
                        long_info = {"mode": "stopped_position_estimate"}
                    fine_centered = False
                    if (at_expected_tile and long_y is not None
                            and abs(long_y) > TILE_CENTER_FINE_TOLERANCE_MM
                            and (not red_tracker.extension_applied or "blue" in colors)
                            and (not at_front_wall or long_y > 0.0 or "blue" in colors)):
                        fine_centered = fine_center_tile_longitudinally(
                            motors, lidar, view, stopping, args, long_y, long_info)
                        if stopping.is_set():
                            break
                        if abs(long_y) >= 35.0:
                            # 大きく前後微調整した直後は、微小な左右傾きが再発生していないか確認する。
                            if not align_tile_end_unlimited(motors, lidar, view, stopping, args):
                                break
                        if not fine_centered:
                            record_navigation("TILE_CENTER_UNCONFIRMED", initial_y_mm=long_y,
                                              remaining_y_mm=tile_map.partial_mm)
                    # 姿勢補正・中心微調整が終わった正しい位置と向きで4辺を再確認し、
                    # 傾きや位置ずれ中に記録した誤判定があれば独立2回一致＋最新スキャンで即時訂正する。
                    settled_walls = observe_tile_walls(lidar, view, stopping, front_stop=False, motors=motors)
                    if stopping.is_set():
                        break
                    tile_map.refresh_wall_observation(settled_walls)
                    settled_latest = lidar.snapshot()
                    check_lidar(lidar, settled_latest)
                    settled_latest_walls = classify_scan_walls(settled_latest)
                    remember_black_center(lidar, settled_latest)
                    reconciled = tile_map.reconcile_verified_walls(settled_walls, settled_latest_walls)
                    run_logger.log(
                        "POST_STOP_SETTLED",
                        scan=settled_latest,
                        include_all_tiles=True,
                        view=view,
                        segment_no=segment_no,
                        long_y_mm=round(float(long_y), 1) if long_y is not None else None,
                        long_info=long_info,
                        fine_centered=fine_centered,
                        remaining_y_mm=tile_map.partial_mm,
                        settled_walls=dict(settled_walls),
                        settled_confirmed=sorted(getattr(settled_walls, "confirmed_edges", ())),
                        settled_latest_walls=dict(settled_latest_walls),
                        wall_reconciled=reconciled,
                    )
                if "silver" in colors:
                    remember_retry_scan(lidar.snapshot())
                mapped_tile = (tile_map.x, tile_map.y)
                camera_confirmed = target_entered and "blue" in colors
                centered = (mapped_tile == current_target
                            and abs(tile_map.partial_mm) <= TILE_CENTER_FINE_TOLERANCE_MM)
                if camera_confirmed and not centered:
                    command = "STOP: BLUE CENTER UNCONFIRMED"
                    record_navigation("BLUE_CENTER_UNCONFIRMED", arrived_tile=mapped_tile,
                                      estimated_y_mm=tile_map.partial_mm)
                    hold_for_manual_retry("青タイル中央に到達できなかったため停止")
                    break
                hold_tile = mapped_tile
                if hold_tile == last_held_blue_tile and camera_confirmed and hold_tile == mapped_tile:
                    tile_map.mark_blue_tile(*hold_tile)
                if (hold_tile != last_held_blue_tile and (not colors or "blue" in colors)
                        and blue_tracker.verify_at_tile_stop(
                            arrived_tile=hold_tile,
                            heading=tile_map.DIRECTIONS[tile_map.heading],
                            travelled_mm=travelled,
                            partial_mm=tile_map.partial_mm,
                            center_reached=centered,
                            motor_state="STOPPED",
                            confirmed_by_camera=camera_confirmed,
                        )):
                    if hold_tile == mapped_tile:
                        tile_map.mark_blue_tile(*hold_tile, event_id=blue_tracker.active_event_id)
                    command = f"BLUE TILE {hold_tile}: HOLD 5.0s"
                    view.set_next_action("青タイル5秒停止")
                    record_navigation("BLUE_HOLD_START", blue_at_entry=blue_at_entry,
                                      hold_tile=hold_tile, mapped_tile=mapped_tile)
                    if not execute_blue_tile_hold(
                        tracker=blue_tracker,
                        tile=hold_tile,
                        heading=tile_map.DIRECTIONS[tile_map.heading],
                        motors=motors,
                        view=view,
                        stopping=stopping,
                        reset_requested=buttons.reset_requested,
                        lcd_mode=args.lcd_mode,
                        hold_seconds=BLUE_STOP_DURATION_SECONDS,
                        blink_interval=BLUE_BLINK_INTERVAL_SECONDS,
                    ):
                        record_navigation("BLUE_HOLD_INTERRUPTED")
                        break
                    last_held_blue_tile = hold_tile
                    record_navigation("BLUE_HOLD_COMPLETE")
                elif color_camera is not None:
                    blue_seen_at = color_camera.latest_blue_at()
                    if blue_seen_at is not None and blue_seen_at >= max(black_check_since, observed_since - 0.4):
                        record_navigation("BLUE_HOLD_NOT_STARTED", target_entered=target_entered,
                                          arrived_tile=mapped_tile, colors=colors,
                                          reason=blue_tracker.last_stop_reason)
                if centered:
                    show_wall_symbols_at_center()
                center_processing_done = time.monotonic()
                # タイル境界を越えただけで中心到達とみなさない。バンプ空転で
                # LiDAR実移動が不足したときは、同じ目標中心まで低速で補完する。
                if (ENABLE_EXPERIMENTAL_BUMP_RECOVERY and not at_front_wall
                        and lidar_distance is not None and current_target is not None):
                    remaining = remaining_to_requested_center_mm(tile_map, current_target)
                    if remaining >= CENTER_RETRY_TOLERANCE_MM:
                        if center_retry_count >= CENTER_RETRY_MAX:
                            print("[CENTER RETRY] 補完上限。バンプ等で到達できないため停止します")
                            break
                        fresh = lidar.snapshot()
                        check_lidar(lidar, fresh)
                        fresh_front = front_wall_clearance_mm(capture_hough_scan(fresh).lines)
                        if fresh_front is None or fresh_front > args.stop_command_cm * 10.0:
                            center_retry_count += 1
                            target_mm = min(remaining, RUN_DISTANCE_MM * 1.6)
                            travelled = 0.0
                            front_approach = FrontWallApproach()
                            tile_map.begin_forward_segment()
                            red_tracker.begin_segment()
                            blue_entry_mm = MAP_MIN_ADVANCE_MM
                            segment_start_scan = fresh
                            previous_left, previous_right = motors.encoder_pair()
                            side_filter = SideWallFilter()
                            wall_clearance = left_clearance = right_clearance = left_ahead = right_ahead = None
                            last_guidance = last_render = 0.0
                            pending_forward_angle = None
                            forward_align_cooldown_until = 0.0
                            last_control = time.monotonic()
                            forward_progress_at, forward_progress_mm = last_control, 0.0
                            blue_center_mm = target_mm
                            command = f"CENTER RETRY {center_retry_count}: {remaining:.0f}mm"
                            black_check_since = last_control
                            last_blue_sample = None
                            distance_at_blue = 0.0
                            ema_speed_mm_s = 0.0
                            prev_lateral_error = 0.0
                            has_prev_lateral = False
                            view.set_next_action(f"中心補完 前進 {target_mm / 10.0:.1f}cm ({target_mm:.0f}mm)")
                            print(f"[CENTER RETRY] 同じ目標{current_target}まで残り{remaining:.1f}mmを補完")
                            motors.drive(NEAR_WALL_POWER, NEAR_WALL_POWER, scaled=False)
                            continue
                travelled = 0.0
                if stopping.is_set():
                    break
                # 進行できなかった場合、同じ壁へ繰り返し突っ込まない。
                # 前壁停止でも目標タイル到達でも、次の一辺を再探索する。
                # 未確認のときは停止したままLiDARを定期的に再評価する。
                if not next_step() and not wait_for_route():
                    break
                print(f"[TILE TIME] total={time.monotonic() - tile_processing_started:.3f}s "
                      f"walls={wall_processing_done - tile_processing_started:.3f}s "
                      f"map={map_processing_done - wall_processing_done:.3f}s "
                      f"align={alignment_done - map_processing_done:.3f}s "
                      f"center={center_processing_done - alignment_done:.3f}s "
                      f"route={time.monotonic() - center_processing_done:.3f}s "
                      f"version={PROGRAM_VERSION}")
                continue
            if travelled - forward_progress_mm >= FORWARD_STALL_MIN_PROGRESS_MM:
                forward_progress_at, forward_progress_mm = now, travelled
            elif now - forward_progress_at >= FORWARD_STALL_SECONDS:
                last_drive = command
                command = "STOP: NO ENCODER PROGRESS"
                stalled_seconds = round(now - forward_progress_at, 2)
                motors.stop(force=True)
                run_logger.log("FORWARD_STALL", scan=scan, include_center=False, view=view,
                               segment_no=segment_no, travelled_mm=travelled, current_target=current_target,
                               target_mm=blue_center_mm if blue_at_entry is not None else target_mm,
                               front_clear_mm=wall_clearance, requested_drive=last_drive,
                               encoder_pair=[current_left, current_right], stalled_seconds=stalled_seconds)
                record_navigation("FORWARD_STALL", prior_command=last_drive, front_clear_mm=wall_clearance,
                                  encoder_pair=[current_left, current_right], stalled_seconds=stalled_seconds)
                hold_for_manual_retry(f"前進指令中にエンコーダーが {stalled_seconds:.1f} 秒進まなかったため停止")
                break
            if now - last_guidance >= DISTANT_GUIDANCE_INTERVAL_SECONDS:
                wall_fit = measure_sidewall_parallel_unlimited(scan)
                wall_angle, _ = forward_wall_angle(scan, wall_fit)
                previous_angle = pending_forward_angle
                pending_forward_angle = (
                    wall_angle if wall_angle is not None and math.isfinite(wall_angle)
                    and abs(wall_angle) >= FORWARD_ALIGN_TRIGGER_DEG
                    and now >= forward_align_cooldown_until else None)
                if (pending_forward_angle is not None and previous_angle is not None
                        and abs(pending_forward_angle - previous_angle) <= FORWARD_ALIGN_MEASUREMENT_SPREAD_DEG):
                    pending_forward_angle = None
                    motors.stop(force=True)
                    stopped_left, stopped_right = motors.encoder_pair()
                    coast_counts = (abs(signed_encoder_delta(stopped_left, previous_left))
                                    + abs(signed_encoder_delta(stopped_right, previous_right))) / 2.0
                    coast_mm = coast_counts * (math.pi * WHEEL_DIAMETER_MM / ENCODER_COUNTS)
                    travelled += coast_mm
                    total_travelled += coast_mm
                    command = f"FORWARD ALIGN: {wall_angle:+.1f} deg"
                    view.set_next_action("姿勢補正（側壁平行）")
                    print(f"[FORWARD ALIGN] 前進を中断: 側壁差={wall_angle:+.1f}deg")
                    run_logger.log("FORWARD_ALIGN_TRIGGER", scan=scan, include_center=False, view=view,
                                   segment_no=segment_no, wall_angle_deg=round(float(wall_angle), 2),
                                   travelled_mm=round(float(travelled), 1))
                    render(lidar, view, travelled, command)
                    if not align_sidewalls_unlimited(motors, lidar, view, stopping, args, phase="FORWARD"):
                        command = "STOP: FORWARD ALIGN UNCONFIRMED"
                        view.set_next_action("姿勢補正を確認できないため停止")
                        run_logger.log("FORWARD_ALIGN_ERROR", scan=lidar.snapshot(), include_all_tiles=True, view=view)
                        record_navigation("FORWARD_ALIGN_ERROR", trigger_angle_deg=wall_angle)
                        navigation_retryable = False
                        wait_for_route()
                        break
                    # 旋回で増えたエンコーダー値を前進量に含めない。
                    previous_left, previous_right = motors.encoder_pair()
                    side_filter = SideWallFilter()
                    wall_clearance = left_clearance = right_clearance = left_ahead = right_ahead = None
                    last_guidance = last_render = 0.0
                    forward_align_cooldown_until = time.monotonic() + 1.2
                    last_control = time.monotonic()
                    forward_progress_at, forward_progress_mm = last_control, travelled
                    command = f"FORWARD ALIGN: RESUME S{segment_no}"
                    remaining_mm = max(0.0, target_mm - travelled)
                    view.set_next_action(
                        f"前進 残{remaining_mm / 10.0:.1f}cm ({remaining_mm:.0f}mm / 目標{target_mm:.0f}mm)"
                    )
                    continue
                cached_guidance = running_wall_guidance(
                    scan, left_clearance, right_clearance, left_ahead, right_ahead, wall_fit=wall_fit)
                last_guidance = now
            if any(d is not None and d <= RUN_DISTANCE_MM for d in (left_clearance, right_clearance)):
                distance_error, angle_error, guidance = wall_following_errors(
                    left_clearance, right_clearance, left_ahead, right_ahead)
            else:
                distance_error, angle_error, guidance = cached_guidance
            if has_prev_lateral and guidance != "OPEN" and not guidance.startswith("ANGLE ONLY"):
                d_lateral = float(np.clip((distance_error - prev_lateral_error) / dt_ctrl, -180.0, 180.0))
            else:
                d_lateral = 0.0
            prev_lateral_error = distance_error
            has_prev_lateral = guidance != "OPEN" and not guidance.startswith("ANGLE ONLY")
            aligning = (abs(distance_error) >= ALIGN_DISTANCE_THRESHOLD_MM
                        or abs(angle_error) >= ALIGN_ANGLE_THRESHOLD_DEG)
            remaining_mm = max(0.0, active_target_mm - travelled)
            base, use_scaled = forward_base_power(
                remaining_mm,
                wall_clearance,
                args.stop_command_cm * 10.0,
                cruise_power=BASE_POWER,
                center_retry=bool(center_retry_count),
                aligning=aligning,
            )
            eff_power = base * FORWARD_POWER_SCALE if use_scaled else base
            steer_limit = adaptive_steering_limit(eff_power)
            correction = int(np.clip(args.steering_sign *
                                     (KP_WALL_DISTANCE * distance_error +
                                      KD_WALL_DISTANCE * d_lateral +
                                      KP_WALL_ANGLE * angle_error),
                                     -steer_limit, steer_limit))
            mix_min = FORWARD_CRAWL_POWER if not use_scaled else MIN_POWER
            mix_max = max(MAX_POWER, int(round(eff_power + steer_limit))) if not use_scaled else MAX_POWER
            left, right = mix_motor_power(base, correction, min_power=mix_min, max_power=mix_max)
            motors.drive(left, right, scaled=use_scaled)
            disp_scale = FORWARD_POWER_SCALE if use_scaled else 1
            command = (f"{guidance} NAV S{segment_no} "
                       f"L={int(round(left * disp_scale))} R={int(round(right * disp_scale))}")
            stopping.wait(0.015)
    except Exception as exc:
        run_logger.log("UNHANDLED_EXCEPTION", include_all_tiles=True, view=view,
                       error=repr(exc), traceback=traceback.format_exc())
        raise
    finally:
        stopping.set()
        standby_battery_stop.set()
        try:
            run_logger.log(
                "RUN_END",
                include_all_tiles=True,
                view=view,
                last_command=command,
                total_travelled_mm=round(float(total_travelled), 1),
                segments=segment_no,
            )
        except Exception:
            pass
        try:
            if motors is not None:
                motors.close()
        finally:
            buttons.detach_motors()
            try:
                lidar.stop()
            finally:
                if server is not None:
                    server.should_exit = True
                    thread = getattr(server, "robot_thread", None)
                    if thread is not None:
                        thread.join(timeout=3.0)
                if lcd_thread is not None:
                    lcd_thread.join(timeout=2.0)
                if standby_battery_thread is not None:
                    standby_battery_thread.join(timeout=2.0)
                if battery_thread is not None:
                    battery_thread.join(timeout=2.0)
                if _ACTIVE_RUN_LOGGER is run_logger:
                    _ACTIVE_RUN_LOGGER = None
                signal.signal(signal.SIGINT, previous_sigint)
                signal.signal(signal.SIGTERM, previous_sigterm)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="正面壁で進路を決め、低速旋回しながら連続走行する"
    )
    parser.add_argument("--map-file", default="tile_map.json",
                        help="タイル情報JSONの保存先（新規起動時は旧ファイルをbackup-日時名で退避）")
    parser.add_argument("--lidar-port", default="/dev/ttyAMA0")
    parser.add_argument("--lidar-baud", type=int, default=230400)
    parser.add_argument("--motor-port", default="/dev/ttyUSB0")
    parser.add_argument("--angle-offset", type=float, default=0.0)
    parser.add_argument("--web-port", type=int, default=8000,
                        help="Web開始ポート。使用中なら次の空きポートへ自動切替（既定8000）")
    camera_group = parser.add_mutually_exclusive_group()
    camera_group.add_argument("--color-camera", metavar="DEVICE", default=DEFAULT_COLOR_CAMERA,
                              help=f"赤・青・黒・銀を検出するUSBカメラ（既定 {DEFAULT_COLOR_CAMERA}）")
    camera_group.add_argument("--no-color-camera", dest="color_camera", action="store_const", const=None,
                              help="カメラの映像取得と色検出を無効にする")
    parser.add_argument("--left-letter-camera", default=DEFAULT_LEFT_LETTER_CAMERA, metavar="DEVICE",
                        help="壁文字を読む左側USBカメラ")
    parser.add_argument("--right-letter-camera", default=DEFAULT_RIGHT_LETTER_CAMERA, metavar="DEVICE",
                        help="壁文字を読む右側USBカメラ")
    parser.add_argument("--no-letter-cameras", action="store_true", help="側面カメラの壁文字認識を無効にする")
    parser.add_argument("--color-roi", type=float, nargs=4, default=(0, 0, 1, 1),
                        metavar=("X1", "Y1", "X2", "Y2"), help="色検出範囲を画像内の0〜1で指定")
    parser.add_argument("--blue-coverage-threshold", type=float, default=BLUE_COVERAGE_THRESHOLD,
                        help="青タイル候補とする画角内の青被覆率（既定0.82）")
    parser.add_argument("--blue-candidate-mm", type=float, default=BLUE_CANDIDATE_DISTANCE_MM,
                        help="青タイル候補に必要な連続前進距離mm（既定50.0）")
    parser.add_argument("--red-coverage-threshold", type=float, default=RED_COVERAGE_THRESHOLD,
                        help="赤を検出したと判定するカメラの赤被覆率（既定0.25）。連続20mmで前進を20mm延長")
    browser_group = parser.add_mutually_exclusive_group()
    browser_group.add_argument("--browser-display", dest="browser_display", action="store_true",
                               default=ENABLE_BROWSER_DISPLAY,
                               help="FastAPI Webビューア（/map.json, /color/state, /blue/state）を有効化")
    browser_group.add_argument("--no-browser-display", dest="browser_display", action="store_false",
                               help="Webビューアを無効化してCPU負荷を抑える")
    # Normal startup initializes motors. --view-only is retained as an explicit safe override.
    drive_group = parser.add_mutually_exclusive_group()
    drive_group.add_argument("--drive", action="store_true",
                             help="互換用オプション（通常起動でもモーター有効）")
    drive_group.add_argument("--view-only", action="store_true",
                             help="明示的にモーターを無効化し、LiDAR/Web/ST7789表示のみ実行")
    parser.add_argument("--lcd-mode", choices=("web", "lidar", "map", "turn", "cycle", "off"),
                        default="map", help="ST7789は標準でマップのみ表示")
    parser.add_argument("--lcd-fps", type=float, default=2.0)
    parser.add_argument("--lcd-cycle-seconds", type=float, default=4.0)
    parser.add_argument("--steering-sign", type=int, choices=(-1, 1), default=-1)
    parser.add_argument(
        "--stop-command-cm",
        type=float,
        default=STOP_COMMAND_CLEARANCE_MM / 10.0,
        help="正面壁の停止・旋回判断距離（既定10 cm）",
    )
    parser.add_argument(
        "--turn-power",
        type=int,
        default=TURN_POWER,
        help=f"旋回出力。前進の既定{BASE_POWER * FORWARD_POWER_SCALE}より小さい値にする（既定700）",
    )
    parser.add_argument(
        "--turn-90-counts",
        type=int,
        default=TURN_90_ENCODER_COUNTS,
        help="90度旋回に必要な平均エンコーダーカウント（既定2048）",
    )
    parser.add_argument(
        "--turn-90-scale",
        type=float,
        default=TURN_90_SCALE,
        help="左右90度旋回のエンコーダー換算倍率（既定1.30）",
    )
    parser.add_argument(
        "--turn-180-scale",
        type=float,
        default=TURN_180_SCALE,
        help="180度旋回だけのエンコーダー換算倍率（既定1.30）",
    )
    parser.add_argument(
        "--turn-decision-seconds",
        type=float,
        default=TURN_DECISION_SECONDS,
        help="正面停止後に左右壁を観測する時間（既定0.60秒）",
    )
    parser.add_argument(
        "--turn-settle-seconds",
        type=float,
        default=TURN_SETTLE_SECONDS,
        help="旋回後に古い点群が消えるまで待つ時間（既定0.45秒）",
    )
    parser.add_argument(
        "--turn-timeout-seconds",
        type=float,
        default=TURN_TIMEOUT_SECONDS,
        help="旋回異常時の停止タイムアウト（既定6秒）",
    )
    parser.add_argument(
        "--battery-ah",
        type=float,
        default=DEFAULT_MOTOR_BATTERY_AH,
        help=f"モーター用バッテリーの定格容量Ah（既定{DEFAULT_MOTOR_BATTERY_AH:.1f}Ah＝{int(DEFAULT_MOTOR_BATTERY_AH * 1000)}mAh）",
    )
    parser.add_argument(
        "--log-dir", default=None, help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--no-log",
        action="store_true",
        help="Web用走行ログの記録を無効にする",
    )
    args = parser.parse_args()
    if (args.color_camera is not None and not args.color_camera.startswith("/dev/")
            and not args.color_camera.isdecimal()):
        parser.error("--color-camera は /dev/ で始まるデバイス名またはカメラ番号にしてください")
    for device in (args.left_letter_camera, args.right_letter_camera):
        if not device.startswith("/dev/") and not device.isdecimal():
            parser.error("壁文字カメラには /dev/ のデバイス名またはカメラ番号を指定してください")
    x1, y1, x2, y2 = args.color_roi
    if not (0 <= x1 < x2 <= 1 and 0 <= y1 < y2 <= 1):
        parser.error("--color-roi は 0 ≤ X1 < X2 ≤ 1、0 ≤ Y1 < Y2 ≤ 1 にしてください")
    if not 1 <= args.web_port <= 65535:
        parser.error("--web-port は1〜65535にしてください")
    if not math.isfinite(args.red_coverage_threshold) or not 0 < args.red_coverage_threshold <= 1:
        parser.error("--red-coverage-threshold は0より大きく1以下にしてください")
    if not 0 < args.turn_power < BASE_POWER:
        parser.error(f"--turn-power は1以上{BASE_POWER - 1}以下にしてください")
    if args.turn_90_counts <= 0:
        parser.error("--turn-90-counts は正の値にしてください")
    if not math.isfinite(args.turn_90_scale) or args.turn_90_scale <= 0:
        parser.error("--turn-90-scale は有限の正の値にしてください")
    if not math.isfinite(args.turn_180_scale) or args.turn_180_scale <= 0:
        parser.error("--turn-180-scale は有限の正の値にしてください")
    if args.turn_decision_seconds <= 0 or args.turn_settle_seconds < 0:
        parser.error("観測時間は正、整定時間は0以上にしてください")
    if not math.isfinite(args.lcd_fps) or not 0.2 <= args.lcd_fps <= 5.0:
        parser.error("--lcd-fps は0.2〜5.0にしてください")
    if not math.isfinite(args.lcd_cycle_seconds) or args.lcd_cycle_seconds <= 0:
        parser.error("--lcd-cycle-seconds は有限の正の値にしてください")
    if not math.isfinite(args.battery_ah) or args.battery_ah <= 0:
        parser.error("--battery-ah は有限の正の値にしてください")
    args.drive = not args.view_only  # Motor control is enabled by default.
    return args

if __name__ == "__main__":
    try:
        run(parse_args())
    except KeyboardInterrupt:
        pass
