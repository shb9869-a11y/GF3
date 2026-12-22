"""
One webcam → YOLO (person detection + tracking) → MediaPipe Pose (3D joints) → WebSocket → browser 3D viewer

Run:     .venv\\Scripts\\python server.py
Viewer:  http://localhost:8000  (opens automatically)
"""
from __future__ import annotations

import argparse
import asyncio
import base64
import functools
import http.server
import json
import socketserver
import threading
import time
import webbrowser
from pathlib import Path

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions
from mediapipe.tasks.python import vision
from ultralytics import YOLO
from websockets.asyncio.server import serve, broadcast

ROOT = Path(__file__).resolve().parent
PERSON_HEIGHT_M = 1.7          # average height used for depth estimation
TRACK_TIMEOUT_S = 2.0          # drop a track not seen for this long

# connections among the 33 MediaPipe joints drawn in the 2D preview
CONNECTIONS = [
    (11, 12), (11, 13), (13, 15), (12, 14), (14, 16),
    (11, 23), (12, 24), (23, 24),
    (23, 25), (25, 27), (27, 29), (29, 31), (27, 31),
    (24, 26), (26, 28), (28, 30), (30, 32), (28, 32),
    (15, 17), (15, 19), (15, 21), (16, 18), (16, 20), (16, 22),
    (0, 7), (0, 8),
]
COLORS = [(80, 200, 255), (255, 140, 80), (120, 255, 120), (255, 100, 220)]


class OneEuro:
    """Filter that reduces jitter but adds little lag to fast movement (per array)."""

    def __init__(self, min_cutoff=1.2, beta=0.8, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = None
        self.dx = None
        self.t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * np.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x: np.ndarray, t: float) -> np.ndarray:
        if self.x is None:
            self.x, self.dx, self.t = x.copy(), np.zeros_like(x), t
            return x
        dt = max(t - self.t, 1e-3)
        self.t = t
        dx = (x - self.x) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx = a_d * dx + (1 - a_d) * self.dx
        cutoff = self.min_cutoff + self.beta * np.abs(self.dx)
        a = self._alpha(cutoff, dt)
        self.x = a * x + (1 - a) * self.x
        return self.x


class Track:
    """One person per YOLO track ID: its own MediaPipe instance + filter."""

    def __init__(self, model_path: str):
        opts = vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=model_path),
            running_mode=vision.RunningMode.VIDEO,
            num_poses=1,
            min_pose_detection_confidence=0.5,
            min_pose_presence_confidence=0.5,
            min_tracking_confidence=0.5,
        )
        self.landmarker = vision.PoseLandmarker.create_from_options(opts)
        self.last_ts = 0
        self.last_seen = time.monotonic()
        self.f_world = OneEuro(min_cutoff=1.5, beta=1.5)
        self.f_root = OneEuro(min_cutoff=0.6, beta=0.3)

    def detect(self, rgb_crop: np.ndarray):
        ts = max(int(time.monotonic() * 1000), self.last_ts + 1)
        self.last_ts = ts
        img = mp.Image(image_format=mp.ImageFormat.SRGB, data=np.ascontiguousarray(rgb_crop))
        return self.landmarker.detect_for_video(img, ts)

    def close(self):
        self.landmarker.close()


def square_crop(frame: np.ndarray, box, pad=1.25):
    """Crop the box widened to a square (outside the frame filled with black)."""
    h, w = frame.shape[:2]
    x1, y1, x2, y2 = box
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    side = int(max(x2 - x1, y2 - y1) * pad)
    x0, y0 = int(cx - side / 2), int(cy - side / 2)
    l, t = max(0, -x0), max(0, -y0)
    r, b = max(0, x0 + side - w), max(0, y0 + side - h)
    crop = frame[max(0, y0):min(h, y0 + side), max(0, x0):min(w, x0 + side)]
    if l or t or r or b:
        crop = cv2.copyMakeBorder(crop, t, b, l, r, cv2.BORDER_CONSTANT, value=0)
    return crop, x0, y0, side


class Tracker(threading.Thread):
    def __init__(self, args, on_message):
        super().__init__(daemon=True)
        self.args = args
        self.on_message = on_message
        self.running = True
        self.tracks: dict[int, Track] = {}

    def run(self):
        a = self.args
        cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        if not cap.isOpened():
            print(f"[error] cannot open camera {a.camera}.")
            self.running = False
            return

        yolo_path = ROOT / a.yolo
        yolo = YOLO(str(yolo_path) if yolo_path.exists() else a.yolo)
        model_path = str(ROOT / a.model)
        fps, t_prev = 0.0, time.monotonic()
        print("[ready] Stand in front of the camera. Quit: Ctrl+C" + (" or q in the window" if a.window else ""))

        while self.running:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            frame = cv2.flip(frame, 1)               # mirror mode
            h, w = frame.shape[:2]
            now = time.monotonic()
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            # 1) YOLO: detect people (class 0) + track IDs
            res = yolo.track(frame, persist=True, classes=[0], imgsz=a.imgsz,
                             conf=0.5, verbose=False, tracker="bytetrack.yaml")[0]
            dets = []
            if res.boxes is not None and res.boxes.id is not None:
                for box, tid in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.id.int().cpu().tolist()):
                    area = (box[2] - box[0]) * (box[3] - box[1])
                    dets.append((area, tid, box))
            dets.sort(reverse=True)
            dets = dets[: a.max_people]

            # 2) crop each person and run MediaPipe 3D pose
            people, preview = [], frame.copy()
            for _, tid, box in dets:
                tr = self.tracks.get(tid)
                if tr is None:
                    tr = self.tracks[tid] = Track(model_path)
                tr.last_seen = now
                crop, x0, y0, side = square_crop(rgb, box)
                out = tr.detect(crop)
                color = COLORS[tid % len(COLORS)]
                x1, y1, x2, y2 = box.astype(int)
                cv2.rectangle(preview, (x1, y1), (x2, y2), color, 2)
                cv2.putText(preview, f"ID {tid}", (x1, max(15, y1 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                if not out.pose_world_landmarks:
                    continue

                world = np.array([[p.x, p.y, p.z] for p in out.pose_world_landmarks[0]], np.float32)
                img_lm = out.pose_landmarks[0]
                vis = np.array([p.visibility or 0.0 for p in img_lm], np.float32)
                pts2d = np.array([[x0 + p.x * side, y0 + p.y * side] for p in img_lm], np.float32)

                # on-screen position → 3D position (pinhole camera approximation)
                focal = w * a.focal_scale
                ys = pts2d[[11, 12, 23, 24, 27, 28], 1]
                body_px = max(float(np.ptp(ys)) * 1.25, 1.0)   # shoulder to ankle ≈ 80% of height
                body_px = max(body_px, float(box[3] - box[1]))
                depth = np.clip(focal * PERSON_HEIGHT_M / body_px, 0.5, 8.0)
                hip = (pts2d[23] + pts2d[24]) / 2
                rx = (hip[0] - w / 2) * depth / focal
                root = tr.f_root(np.array([rx, depth], np.float32), now)
                world = tr.f_world(world, now)

                people.append({
                    "id": tid,
                    "root": [round(float(root[0]), 3), round(float(root[1]), 3)],
                    # MediaPipe (y down, z toward camera −) → three.js (y up, z toward camera +)
                    "lm": [[round(float(x), 4), round(float(-y), 4), round(float(-z), 4), round(float(v), 2)]
                           for (x, y, z), v in zip(world, vis)],
                })
                for i, j in CONNECTIONS:
                    if vis[i] > 0.5 and vis[j] > 0.5:
                        cv2.line(preview, tuple(pts2d[i].astype(int)), tuple(pts2d[j].astype(int)), color, 2)

            # clean up tracks not seen for a while
            for tid in [t for t, tr in self.tracks.items() if now - tr.last_seen > TRACK_TIMEOUT_S]:
                self.tracks.pop(tid).close()

            dt = now - t_prev
            t_prev = now
            fps = 0.9 * fps + 0.1 * (1.0 / max(dt, 1e-3))
            cv2.putText(preview, f"{fps:4.1f} FPS", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            pw = max(160, min(int(a.preview_width), w))
            small = cv2.resize(preview, (pw, int(pw * h / w))) if pw != w else preview
            jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, int(a.preview_quality)])[1]
            self.on_message(json.dumps({
                "t": now, "fps": round(fps, 1), "people": people,
                "frame": base64.b64encode(jpg.tobytes()).decode(),
            }))

            if a.window:
                cv2.imshow("tracker (q: quit)", preview)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    self.running = False

        cap.release()
        for tr in self.tracks.values():
            tr.close()
        cv2.destroyAllWindows()


def start_http(port: int):
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=str(ROOT / "viewer"))
    handler.log_message = lambda *a, **k: None
    httpd = socketserver.ThreadingTCPServer(("127.0.0.1", port), handler)
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, daemon=True).start()


async def main(args):
    clients = set()
    loop = asyncio.get_running_loop()

    async def handler(ws):
        clients.add(ws)
        try:
            await ws.wait_closed()
        finally:
            clients.discard(ws)

    def on_message(msg: str):
        loop.call_soon_threadsafe(broadcast, clients, msg)

    start_http(args.http_port)
    async with serve(handler, "127.0.0.1", args.ws_port, max_size=None):
        tracker = Tracker(args, on_message)
        tracker.start()
        url = f"http://localhost:{args.http_port}/?ws={args.ws_port}"
        print(f"[viewer] {url}")
        if not args.no_browser:
            webbrowser.open(url)
        while tracker.is_alive():
            await asyncio.sleep(0.2)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Your movement in 3D from one webcam")
    p.add_argument("--camera", type=int, default=0, help="webcam number (default 0)")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--yolo", default="models/yolo11n.pt",
                   help="YOLO weights path (downloaded automatically under the same name if missing)")
    p.add_argument("--imgsz", type=int, default=416, help="YOLO input size (smaller = faster)")
    p.add_argument("--model", default="models/pose_landmarker_full.task")
    p.add_argument("--max-people", type=int, default=1, help="maximum number of people tracked at once")
    p.add_argument("--focal-scale", type=float, default=0.9,
                   help="focal length / frame width ratio. Adjust if the depth differs from reality")
    p.add_argument("--http-port", type=int, default=8000)
    p.add_argument("--ws-port", type=int, default=8765)
    p.add_argument("--window", action="store_true", help="also open an OpenCV preview window")
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--preview-width", type=int, default=320,
                   help="preview image width sent over WebSocket (default 320; larger is sharper but slower)")
    p.add_argument("--preview-quality", type=int, default=60, help="preview JPEG quality 1–100 (default 60)")
    try:
        asyncio.run(main(p.parse_args()))
    except KeyboardInterrupt:
        pass
