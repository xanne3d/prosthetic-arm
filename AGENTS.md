# InMoov Hand Controller — Agent Instructions

## What this project is

A desktop app that tracks a human hand through a webcam and mirrors it on a
5-finger InMoov robotic hand. Vision runs on the host PC; servo actuation runs
on an Arduino connected over USB serial.

## Hardware

- InMoov right hand + forearm, 3D printed, tendon-driven (braided line)
- Arduino Uno, servos on PWM pins, **separate 5-6V supply**, common ground
- USB webcam, 640x480 @ 30 FPS

### Servo pin map (Arduino Uno)

| Servo | Finger | Uno pin | Wire index |
|---|---|---|---|
| 1 | thumb  | D3  | `t` |
| 2 | index  | D5  | `i` |
| 3 | middle | D6  | `m` |
| 4 | ring   | D9  | `r` |
| 5 | pinky  | D10 | `p` |
| 6 | wrist  | D11 | `w` |

This map is the wiring source of truth. It is mirrored in `SERVO_CONFIG` in
[firmware/hand/main.cpp](firmware/hand/main.cpp), indexed by the `ServoId` enum
in the same `t,i,m,r,p,w` order as the wire protocol. Change both together.

The `Servo` library drives all six pins in software off Timer1, so D9 and D10
lose `analogWrite()` — that is expected and affects nothing here. The host has
no knowledge of pin numbers; it only orders the six values.

## Stack

| Layer | Library | Notes |
|---|---|---|
| GUI | PySide6 (Qt 6) | Widgets only — no QML, no Qt Designer `.ui` files |
| Vision | mediapipe Tasks API | `GestureRecognizer`, `RunningMode.LIVE_STREAM` |
| Capture | opencv-python | Capture and landmark drawing only — never `cv2.imshow` |
| Serial | pyserial | Not `QSerialPort` — keep serial off the Qt event loop |
| Math | numpy | Curl computation and smoothing |

Target Python 3.12. Firmware is Arduino C++ built with PlatformIO (`pio run`,
`pio run -t upload`) using the bundled `Servo` library.

## Environment and dependencies

- Use `pip` only. `uv` is blocked on this network and must not be used.
- Install with `pip install -r requirements.txt`; add new packages by editing
  `requirements.txt` and re-running that command.
- Virtual environments are created with `python -m venv .venv` — not `uv venv`.
- Keep dependency state in `requirements.txt`. Do not introduce `uv.lock`,
  `pyproject.toml`-driven `uv sync`, Poetry, pipenv, or conda.


## Architecture

Three threads. This split is non-negotiable — do not collapse it.

```
Main/GUI thread   →  widgets, mode switch, calibration sliders
Vision thread     →  cap.read() → recognize_async() → curls → smoothing
Serial thread     →  QTimer @ 30 Hz, reads AngleState, writes to port
                          ↕
                    AngleState  (lock-guarded, single source of truth)
```

Module layout:

```
main.py              app entry, wires workers together
ui/main_window.py    QMainWindow, layout, widget signals
ui/video_widget.py   QLabel subclass, receives QImage frames
core/state.py        AngleState dataclass + threading.Lock
core/vision.py       VisionWorker(QObject) — capture + MediaPipe
core/kinematics.py   landmarks → per-finger curl → servo angles
core/serial_io.py    SerialWorker(QObject) — port enumeration + writes
platformio.ini       firmware build config, points src_dir at firmware/hand
firmware/hand/main.cpp
```

## Rules the AI must follow

### Threading

- Workers are `QObject` subclasses moved onto a `QThread` with `moveToThread()`.
  Never subclass `QThread` and override `run()`.
- Cross-thread communication is Qt signals with the default queued connection.
  Never call a widget method from a worker thread.
- The MediaPipe `result_callback` fires on MediaPipe's own internal thread. It
  may only touch `AngleState` under its lock — never a widget, never a signal
  emitted from a `QObject` living elsewhere.
- Serial writes run on a fixed `QTimer` at 30 Hz, decoupled from frame rate.
  Never write to the port once per captured frame.

### Video display

- Convert BGR→RGB, then build the `QImage` and **always** `.copy()` it before
  emitting — the numpy buffer is not owned by Qt and will be reused.
- Draw landmarks with `cv2.line` / `cv2.circle` onto the frame *before*
  conversion. Do not use `QPainter` overlays.
- Feed MediaPipe the same horizontally-flipped frame that is displayed, so
  landmark coordinates need no x-inversion.
- LIVE_STREAM mode rejects non-monotonic timestamps. Use an incrementing frame
  counter, never `int(time.time() * 1000)`.

### Angles and safety

- Curl is normalized 0.0 (fully open) → 1.0 (fully closed), computed from
  fingertip-to-wrist distance scaled by the wrist→middle-MCP distance.
- Smooth with exponential filter (alpha ≈ 0.25) **and** a per-frame rate limit
  (≈ 0.05) before mapping to angles. Raw landmark jitter destroys tendons.
- Every finger has independent `(min_angle, max_angle)` limits and an `invert`
  flag, loaded from `config.json`. Never hardcode a shared range.
- Clamp every outgoing angle to its finger's limits as the final step, after
  all other logic.
- Wire protocol is one ASCII line: `t,i,m,r,p,w\n` — six integers, no spaces.
- The firmware must relax to neutral if no line arrives for 500 ms.

### General style

- Type hints on all function signatures. Dataclasses for structured state.
- No bare `except:` — catch `serial.SerialException` and `cv2.error` explicitly.
- Serial and camera handles close in `finally` blocks or context managers.
- Prefer stdlib `logging` over `print()`.

## Do not

- Do not use `cv2.imshow`, `cv2.waitKey`, or any OpenCV window — PySide6 owns
  all UI.
- Do not use MediaPipe's gesture *category labels* to drive servos. They give
  only ~8 discrete poses. Use the 21 continuous `hand_landmarks`.
- Do not add asyncio. The concurrency model is Qt threads.
- Do not block the GUI thread with `time.sleep()`, `cap.read()`, or serial I/O.
- Do not run `uv`, `uvx`, `uv pip`, `uv run`, or `uv sync` — the tool is
  network-blocked. Use `pip` and `python -m venv` instead.