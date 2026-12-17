"""A standalone, on-demand preview of the three robot USB cameras."""

import argparse
import json
import logging
import signal
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional
from urllib.parse import urlsplit

import cv2
import numpy as np


USB_PATH = "/dev/v4l/by-path/platform-xhci-hcd."
CAMERAS = (
    ("left", USB_PATH + "1-usb-0:1:1.0-video-index0"),
    ("floor", USB_PATH + "0-usb-0:2:1.0-video-index0"),
    ("right", USB_PATH + "1-usb-0:2:1.0-video-index0"),
)
FRAME_INTERVAL_SECONDS = 0.1
FRAME_FRESH_SECONDS = 2.0
SYMBOL_INTERVAL_SECONDS = 0.2

PAGE = """<!doctype html>
<html lang="ja">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ロボットカメラ</title>
<style>
:root{color-scheme:dark;font-family:system-ui,sans-serif;background:#10141b;color:#edf2f8}
body{margin:0}main{max-width:1440px;margin:auto;padding:32px clamp(16px,4vw,56px)}
header{display:flex;align-items:center;justify-content:space-between;gap:16px;margin:0 0 24px}
h1{font-size:clamp(24px,4vw,40px);margin:0;letter-spacing:.03em}
button{font:inherit;border:1px solid #4d657b;background:#203244;border-radius:8px;padding:10px 16px;cursor:pointer}
button:focus-visible{outline:2px solid #8bd5ea;outline-offset:4px}
.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:16px}
article{min-width:0;overflow:hidden;background:#18212b;border:1px solid #344252;border-radius:12px}
article header{margin:0;padding:14px 16px;align-items:baseline}
h2{font-size:18px;margin:0}.status{font-size:13px;color:#bdc9d6;text-align:right}
.status[data-live="true"]{color:#80ddbb}
.actions{display:flex;align-items:center;gap:12px;flex-wrap:wrap;padding:12px 16px}
.actions button{font-size:14px;padding:7px 12px}
button:disabled{opacity:.45;cursor:default}
.save-status,.symbol{font-size:13px;color:#bdc9d6}
.symbol{margin:0;padding:10px 16px 0}
.symbol strong{font-family:"DejaVu Sans","Noto Sans",sans-serif;font-size:16px;color:#80ddbb}
.preview{display:grid;place-items:center;aspect-ratio:4/3;background:#090c11}
.preview>*{grid-area:1/1}.preview img{display:block;width:100%;height:100%;object-fit:contain}
.preview img[hidden],.preview span[hidden]{display:none}.preview span{color:#a9b7c6}
@media(max-width:820px){.grid{grid-template-columns:repeat(2,minmax(0,1fr))}}
@media(max-width:540px){.grid{grid-template-columns:1fr}main{padding-top:20px}}
</style>
</head>
<body><main>
<header><h1>ロボットカメラ</h1><button id="toggle" type="button">映像を停止</button></header>
<section class="grid" aria-label="USBカメラのライブ映像">
<article data-camera="left"><header><h2>左側</h2><span class="status"></span></header>
<div class="preview"><img alt="左側カメラのライブ映像" hidden><span>接続中</span></div>
<p class="symbol">壁文字 <strong aria-live="polite">—</strong></p>
<p class="symbol">色円 <strong class="circle-result" aria-live="polite">—</strong></p>
<div class="actions"><button class="save" type="button" aria-label="左側カメラの画像を保存" disabled>画像を保存</button><span class="save-status" role="status"></span></div></article>
<article data-camera="floor"><header><h2>下部</h2><span class="status"></span></header>
<div class="preview"><img alt="下部カメラのライブ映像" hidden><span>接続中</span></div>
<div class="actions"><button class="save" type="button" aria-label="下部カメラの画像を保存" disabled>画像を保存</button><span class="save-status" role="status"></span></div></article>
<article data-camera="right"><header><h2>右側</h2><span class="status"></span></header>
<div class="preview"><img alt="右側カメラのライブ映像" hidden><span>接続中</span></div>
<p class="symbol">壁文字 <strong aria-live="polite">—</strong></p>
<p class="symbol">色円 <strong class="circle-result" aria-live="polite">—</strong></p>
<div class="actions"><button class="save" type="button" aria-label="右側カメラの画像を保存" disabled>画像を保存</button><span class="save-status" role="status"></span></div></article>
</section>
</main>
<script>
const toggle = document.getElementById('toggle');
const cards = [...document.querySelectorAll('[data-camera]')];
const letterNames = {'Ω': 'Ω（オメガ）', 'Φ': 'Φ（ファイ）', 'Ψ': 'Ψ（プサイ）'};
const circleColors = {black:'黒',red:'赤',yellow:'黄',green:'緑',blue:'青'};
function showCircle(card, circle) {
  const label = card.querySelector('.circle-result');
  const text = circle ? circle.colors.map(color => circleColors[color]).join(' → ') + '（' + circle.total_score + '点）' : '—';
  if (label && label.textContent !== text) label.textContent = text;
}
let playing = true;
let generation = 0;
function connect(card) {
  const current = generation;
  const img = card.querySelector('img');
  const placeholder = card.querySelector('.preview span');
  img.hidden = false;
  placeholder.hidden = true;
  img.onerror = () => { if (playing && current === generation) {
    img.hidden = true;
    placeholder.hidden = false;
    placeholder.textContent = '再接続中';
    setTimeout(() => { if (playing && current === generation) connect(card); }, 1500);
  }};
  img.src = '/stream/' + card.dataset.camera + '?t=' + Date.now();
}
function setPlaying(value) {
  playing = value;
  generation += 1;
  toggle.textContent = value ? '映像を停止' : '映像を再開';
  for (const card of cards) {
    if (value) connect(card);
    else {
      const img = card.querySelector('img');
      img.removeAttribute('src');
      img.hidden = true;
      const placeholder = card.querySelector('.preview span');
      placeholder.textContent = '停止中';
      placeholder.hidden = false;
      const status = card.querySelector('.status');
      status.textContent = '';
      status.dataset.live = 'false';
      const symbol = card.querySelector('.symbol strong:not(.circle-result)');
      if (symbol) symbol.textContent = '—';
      showCircle(card, null);
    }
    card.querySelector('.save').disabled = true;
  }
}
async function saveFrame(card) {
  const button = card.querySelector('.save');
  const message = card.querySelector('.save-status');
  button.disabled = true;
  button.dataset.saving = 'true';
  message.textContent = '';
  try {
    const response = await fetch('/save/' + card.dataset.camera + '.jpg', {cache:'no-store'});
    if (!response.ok) throw new Error('No live frame');
    const file = await response.blob();
    const filename = response.headers.get('Content-Disposition')?.match(/filename="([^"]+)"/)?.[1]
      || 'robot-camera-' + card.dataset.camera + '.jpg';
    const url = URL.createObjectURL(file);
    const link = document.createElement('a');
    link.href = url;
    link.download = filename;
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 30000);
    message.textContent = 'ダウンロードを開始しました';
  } catch {
    message.textContent = '保存できません。ライブ映像を確認してください';
  } finally {
    delete button.dataset.saving;
    button.disabled = !playing || card.querySelector('.status').dataset.live !== 'true';
  }
}
for (const card of cards) {
  card.querySelector('.save').onclick = () => saveFrame(card);
}
async function refreshStatus() {
  if (playing) {
    const current = generation;
    try {
      const response = await fetch('/status', {cache:'no-store', signal:AbortSignal.timeout(2500)});
      const cameras = await response.json();
      if (playing && generation === current) {
        for (const card of cards) {
          const state = cameras[card.dataset.camera];
          const status = card.querySelector('.status');
          status.textContent = state.live ? 'ライブ' : state.status;
          status.dataset.live = String(state.live);
          const symbol = card.querySelector('.symbol strong:not(.circle-result)');
          if (symbol) {
            const next = state.live && state.symbol ? letterNames[state.symbol] : '—';
            if (symbol.textContent !== next) symbol.textContent = next;
          }
          showCircle(card, state.live ? state.circle : null);
          const save = card.querySelector('.save');
          save.disabled = !state.live || save.dataset.saving === 'true';
        }
      }
    } catch {
      if (playing && generation === current) {
        for (const card of cards) {
          const status = card.querySelector('.status');
          status.textContent = '接続を確認中';
          const symbol = card.querySelector('.symbol strong:not(.circle-result)');
          if (symbol) symbol.textContent = '—';
          showCircle(card, null);
          status.dataset.live = 'false';
          card.querySelector('.save').disabled = true;
        }
      }
    }
  }
  setTimeout(refreshStatus, 1000);
}
toggle.onclick = () => setPlaying(!playing);
setPlaying(true);
refreshStatus();
</script></body></html>
""".encode("utf-8")


# Embedded for standalone deployment. The mapping program uses the same detector.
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


def placeholder_frame(message):
    frame = np.full((240, 320, 3), (19, 15, 10), dtype=np.uint8)
    cv2.putText(frame, message, (26, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (190, 186, 170), 1,
                cv2.LINE_AA)
    ok, jpeg = cv2.imencode(".jpg", frame)
    if not ok:
        raise RuntimeError("Could not encode the camera placeholder")
    return jpeg.tobytes()


class Camera:
    def __init__(self, device, shutdown, recognize_symbols=False):
        self.device = device
        self.recognize_symbols = recognize_symbols
        self.symbol = None
        self.circle = None
        self.shutdown = shutdown
        self.changed = threading.Condition()
        self.viewers = 0
        self.sequence = 0
        self.frame = None
        self.last_frame_at = 0.0
        self.status = "待機中"
        self.worker = threading.Thread(target=self.run, name=f"camera:{device}", daemon=True)

    def subscribe(self):
        with self.changed:
            self.viewers += 1
            self.changed.notify_all()

    def unsubscribe(self):
        with self.changed:
            self.viewers -= 1
            self.changed.notify_all()

    def _has_fresh_frame(self):
        return (self.viewers > 0 and self.frame is not None
                and time.monotonic() - self.last_frame_at < FRAME_FRESH_SECONDS)

    def snapshot(self):
        with self.changed:
            live = self._has_fresh_frame()
            return {"live": live, "status": "映像待ち" if self.status == "ライブ" and not live else self.status,
                    "device": self.device, "sequence": self.sequence,
                    "symbol": self.symbol if live and self.status == "ライブ" else None,
                    "circle": self.circle.snapshot() if live and self.status == "ライブ" and self.circle else None}

    def download_frame(self):
        with self.changed:
            return self.frame if self._has_fresh_frame() else None

    def next_frame(self, seen):
        with self.changed:
            self.changed.wait_for(
                lambda: self.sequence != seen or self.shutdown.is_set(), timeout=1.0)
            if self.sequence != seen:
                return self.sequence, self.frame
            return seen, None

    def set_status(self, status):
        with self.changed:
            self.status = status
            self.symbol = None
            self.circle = None

    def has_viewers(self):
        with self.changed:
            return self.viewers > 0 and not self.shutdown.is_set()

    def run(self):
        while not self.shutdown.is_set():
            with self.changed:
                if not self.viewers:
                    self.frame = None
                    self.symbol = None
                    self.circle = None
                    self.last_frame_at = 0.0
                    self.status = "待機中"
                    self.changed.wait_for(lambda: self.viewers or self.shutdown.is_set())
            if self.shutdown.is_set():
                break
            self.set_status("接続中")
            capture = None
            try:
                capture = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
                if not capture.isOpened():
                    self.set_status("接続を再試行")
                else:
                    self.capture_frames(capture)
            except cv2.error as exc:
                logging.warning("Camera %s: %s", self.device, exc)
                self.set_status("接続を再試行")
            finally:
                if capture is not None:
                    capture.release()
            if self.has_viewers():
                self.shutdown.wait(1.0)

    def capture_frames(self, capture):
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        capture.set(cv2.CAP_PROP_FPS, round(1 / FRAME_INTERVAL_SECONDS))
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        next_frame_at = 0.0
        next_symbol_at = 0.0
        previous_symbol = None
        confirmed_symbol = None
        previous_circle = None
        confirmed_circle = None
        while self.has_viewers():
            ok, frame = capture.read()
            if not ok or frame is None:
                self.set_status("映像を再取得")
                return
            now = time.monotonic()
            if now < next_frame_at:
                continue
            next_frame_at = now + FRAME_INTERVAL_SECONDS
            ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 76])
            if not ok:
                continue
            if self.recognize_symbols and now >= next_symbol_at:
                next_symbol_at = now + SYMBOL_INTERVAL_SECONDS
                try:
                    small_frame = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
                    detection = detect_wall_symbol(small_frame)
                    circle = detect_color_circle(small_frame)
                except cv2.error:
                    detection = circle = None
                circle_colors = circle.colors if circle else None
                confirmed_circle = circle if circle_colors == previous_circle else None
                previous_circle = circle_colors
                symbol = detection.symbol if detection else None
                confirmed_symbol = symbol if symbol == previous_symbol else None
                previous_symbol = symbol
            with self.changed:
                self.frame = jpeg.tobytes()
                self.symbol = confirmed_symbol
                self.circle = confirmed_circle
                self.sequence += 1
                self.status = "ライブ"
                self.last_frame_at = now
                self.changed.notify_all()


class CameraServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, devices, shutdown):
        super().__init__(address, CameraHandler)
        self.shutdown_event = shutdown
        self.cameras = {
            name: Camera(device, shutdown, recognize_symbols=name in ("left", "right"))
            for name, device in devices.items()
        }
        self.placeholder = placeholder_frame("Waiting for camera")
        for camera in self.cameras.values():
            camera.worker.start()

    def close_cameras(self):
        self.shutdown_event.set()
        for camera in self.cameras.values():
            with camera.changed:
                camera.changed.notify_all()
        for camera in self.cameras.values():
            camera.worker.join(timeout=1)


class CameraHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            self.send_body("text/html; charset=utf-8", PAGE)
        elif path == "/status":
            status = {key: camera.snapshot() for key, camera in self.server.cameras.items()}
            self.send_body("application/json; charset=utf-8",
                           json.dumps(status, ensure_ascii=False).encode("utf-8"))
        elif path.startswith("/stream/") and path[8:] in self.server.cameras:
            self.stream(self.server.cameras[path[8:]])
        elif path.startswith("/save/") and path.endswith(".jpg"):
            name = path[6:-4]
            camera = self.server.cameras.get(name)
            if camera is None:
                self.send_error(404)
                return
            frame = camera.download_frame()
            if frame is None:
                self.send_error(503, "No live frame available")
                return
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")[:-3]
            self.send_body("image/jpeg", frame, filename=f"robot-camera-{name}-{stamp}.jpg")
        else:
            self.send_error(404)

    def send_body(self, content_type, body, *, filename=None):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if filename is not None:
            self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
        self.end_headers()
        self.wfile.write(body)

    def stream(self, camera):
        self.connection.settimeout(4.0)
        camera.subscribe()
        try:
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            seen = -1
            while not self.server.shutdown_event.is_set():
                seen, frame = camera.next_frame(seen)
                frame = frame or self.server.placeholder
                self.wfile.write(f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}\r\n\r\n".encode())
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
        except (ConnectionError, TimeoutError):
            pass
        finally:
            camera.unsubscribe()

    def log_message(self, format, *args):
        if not self.path.startswith("/status"):
            super().log_message(format, *args)


def main():
    parser = argparse.ArgumentParser(description="Show the robot's three USB cameras in a browser.")
    parser.add_argument("--bind", default="0.0.0.0", help="Local address to listen on (default: all IPv4 interfaces)")
    parser.add_argument("--port", type=int, default=8020)
    for name, device in CAMERAS:
        parser.add_argument(f"--{name}", default=device, help=f"Device path for the {name} camera")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)
    devices = {name: getattr(args, name) for name, _ in CAMERAS}
    with CameraServer((args.bind, args.port), devices, threading.Event()) as server:
        def stop_server(*_):
            threading.Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, stop_server)
        logging.info("Camera preview: http://%s:%s/", args.bind, args.port)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.close_cameras()


if __name__ == "__main__":
    main()
