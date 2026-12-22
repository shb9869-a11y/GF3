# BodyTracker3D — your movement in 3D from one webcam

Finds a person with one webcam (YOLO), computes the body's 3D joints (MediaPipe) and moves an avatar in a 3D browser scene in real time.
Everything runs on this computer; no video leaves it.

```
webcam ─▶ YOLO11n (person detection + ID tracking) ─▶ MediaPipe Pose (33 joints, 3D)
       ─▶ position/depth estimate + jitter filter ─▶ WebSocket (localhost:8765) ─▶ Three.js 3D viewer (localhost:8000)
```

In the GF3 Lab bundle you do not run this by hand: the GF3 control program starts it automatically
when the camera source is **BodyTracker3D**, and the GF3 Lab installer sets up its environment (`.venv`).

## Running it on its own

```
.venv\Scripts\python server.py          (Windows)
.venv/bin/python server.py              (macOS)
```

Stand **2–3 m from the camera** so the whole body is visible. Quit with `Ctrl+C`.

| Option | Default | Description |
|---|---|---|
| `--camera N` | 0 | webcam number |
| `--max-people N` | 1 | maximum people tracked at once |
| `--imgsz N` | 416 | YOLO input size (smaller = faster, less accurate) |
| `--focal-scale F` | 0.9 | depth correction. Lower it if the avatar is too far, raise it if too close |
| `--window` | off | also open an OpenCV preview window (`q` to quit) |
| `--no-browser` | off | do not open the browser |
| `--http-port` / `--ws-port` | 8000 / 8765 | ports |
| `--preview-width` / `--preview-quality` | 320 / 60 | preview image sent over WebSocket |

Viewer: drag to rotate · wheel to zoom · right-drag to pan · `F` follow on/off · `C` hide camera view

## Files

```
server.py                         recognition server (webcam → YOLO → MediaPipe → WebSocket, includes a web server)
viewer/index.html                 Three.js 3D viewer
models/pose_landmarker_full.task  MediaPipe pose model
models/yolo11n.pt                 YOLO11 nano weights
requirements.txt                  library versions confirmed working (pinned)
```

## Requirements
- Python 3.12 (other versions may have no mediapipe wheel)
- The viewer loads Three.js from a CDN (jsdelivr), so **an internet connection is needed the first time the viewer opens**
- About 20–26 FPS on CPU only (original development PC)
