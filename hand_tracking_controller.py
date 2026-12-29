"""PySide6 front end for the MediaPipe hand landmarker demo."""

from __future__ import annotations

import logging
import math
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import mediapipe as mp
import serial
import serial.tools.list_ports
from PySide6.QtCore import QPointF, QRectF, Qt, QObject, QThread, QTimer, Signal, Slot
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PySide6.QtMultimedia import QMediaDevices
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDockWidget,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QRadioButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

MODEL_PATH = str(Path(__file__).parent / "hand_landmarker.task")
CAMERA_INDEX = 1

BAUD_RATE = 115200
SERVO_MIN_ANGLE = 45
SERVO_MAX_ANGLE = 125
WRIST_ANGLE = SERVO_MIN_ANGLE  # wrist is not tracked yet; hold it at safe neutral
SERIAL_INTERVAL_MS = 33  # ~30 Hz, decoupled from the frame rate
SERIAL_HEARTBEAT_MS = 250  # refresh firmware before its 500 ms safety timeout
CURL_ALPHA = 0.25  # eases toward the target, moving a quarter of the way each frame
CURL_MAX_STEP = 0.9  # caps that step, so a full open->closed sweep takes ~40 frames
HAND_LOST_GRACE_FRAMES = 15  # ~0.5 s at 30 FPS of holding the pose before relaxing

BaseOptions = mp.tasks.BaseOptions
HandLandmarker = mp.tasks.vision.HandLandmarker
HandLandmarkerOptions = mp.tasks.vision.HandLandmarkerOptions
RunningMode = mp.tasks.vision.RunningMode

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]

WRIST = 0
MIDDLE_MCP = 9
FINGERTIPS = {"thumb": 4, "index": 8, "middle": 12, "ring": 16, "pinky": 20}


def clamp_servo_angle(angle: int) -> int:
    return max(SERVO_MIN_ANGLE, min(SERVO_MAX_ANGLE, int(angle)))



class LandmarkState:
    """Lock-guarded hand-off between MediaPipe's callback thread and the vision loop."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._points: list[tuple[float, float]] | None = None
        self._curls: dict[str, float] | None = None

    def set(
        self,
        points: list[tuple[float, float]] | None,
        curls: dict[str, float] | None,
    ) -> None:
        with self._lock:
            self._points = points
            self._curls = curls

    def get(
        self,
    ) -> tuple[list[tuple[float, float]] | None, dict[str, float] | None]:
        with self._lock:
            return self._points, self._curls


class AngleState:
    """Lock-guarded servo angles shared between the GUI thread and the serial thread."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._angles = {name: SERVO_MIN_ANGLE for name in FINGERTIPS}

    def set_angles(self, angles: dict[str, int]) -> None:
        safe_angles = {
            name: clamp_servo_angle(angles.get(name, SERVO_MIN_ANGLE))
            for name in FINGERTIPS
        }
        with self._lock:
            self._angles = safe_angles

    def get_angles(self) -> dict[str, int]:
        with self._lock:
            return dict(self._angles)


def curls_to_angles(curls: dict[str, float]) -> dict[str, int]:
    """Map 0.0 open -> 1.0 closed onto the servo range, clamped as the final step."""
    span = SERVO_MAX_ANGLE - SERVO_MIN_ANGLE
    return {
        name: max(
            SERVO_MIN_ANGLE,
            min(
                SERVO_MAX_ANGLE,
                int(round(SERVO_MIN_ANGLE + curls.get(name, 0.0) * span)),
            ),
        )
        for name in FINGERTIPS
    }


def compute_curls(landmarks) -> dict[str, float]:
    """Fingertip-to-wrist distance scaled by palm size, mapped to 0.0 open -> 1.0 closed."""
    wrist = landmarks[WRIST]
    mcp = landmarks[MIDDLE_MCP]
    palm = ((mcp.x - wrist.x) ** 2 + (mcp.y - wrist.y) ** 2) ** 0.5
    if palm < 1e-6:
        return {name: 0.0 for name in FINGERTIPS}

    out: dict[str, float] = {}
    for name, idx in FINGERTIPS.items():
        tip = landmarks[idx]
        dist = ((tip.x - wrist.x) ** 2 + (tip.y - wrist.y) ** 2) ** 0.5 / palm
        out[name] = max(0.0, min(1.0, (1.8 - dist) / 1.2))
    return out


class CurlSmoother:
    """Exponential filter plus a rate limit: raw landmark jitter destroys tendons."""

    def __init__(
        self, alpha: float = CURL_ALPHA, max_step: float = CURL_MAX_STEP
    ) -> None:
        self._alpha = alpha
        self._max_step = max_step
        self._values: dict[str, float] = {}

    def hold(self) -> dict[str, float]:
        return dict(self._values)

    def relax(self) -> dict[str, float]:
        return self.update({name: 0.0 for name in self._values})

    def update(self, curls: dict[str, float]) -> dict[str, float]:
        smoothed: dict[str, float] = {}
        for name, target in curls.items():
            previous = self._values.get(name, 0.0)
            step = self._alpha * (target - previous)
            step = max(-self._max_step, min(self._max_step, step))
            smoothed[name] = max(0.0, min(1.0, previous + step))

        self._values = smoothed
        return dict(smoothed)


class VisionWorker(QObject):
    """Captures frames, runs the landmarker, and publishes drawn frames plus curls."""

    frame_ready = Signal(QImage)
    curls_ready = Signal(dict)
    tracking_changed = Signal(bool)
    camera_status = Signal(str)
    error = Signal(str)
    finished = Signal()

    def __init__(self, state: LandmarkState, camera_index: int = CAMERA_INDEX) -> None:
        super().__init__()
        self._state = state
        self._lock = threading.Lock()
        self._requested_index = camera_index
        self._smoother = CurlSmoother()
        self._running = False

    def set_camera(self, camera_index: int) -> None:
        # Called directly from the GUI thread: the capture loop blocks this
        # worker's event loop, so a queued slot would never run.
        with self._lock:
            self._requested_index = camera_index

    @staticmethod
    def _open_camera(camera_index: int) -> cv2.VideoCapture:
        cap = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    @Slot()
    def start(self) -> None:
        self._running = True

        options = HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=MODEL_PATH),
            running_mode=RunningMode.LIVE_STREAM,
            num_hands=1,
            min_hand_detection_confidence=0.5,
            min_hand_presence_confidence=0.5,
            min_tracking_confidence=0.5,
            result_callback=self._on_result,
        )

        cap: cv2.VideoCapture | None = None
        active_index: int | None = None
        frame_index = 0  # LIVE_STREAM rejects non-monotonic timestamps
        missing_frames = 0
        was_tracking: bool | None = None

        try:
            with HandLandmarker.create_from_options(options) as landmarker:
                while self._running:
                    with self._lock:
                        wanted_index = self._requested_index

                    if wanted_index != active_index:
                        if cap is not None:
                            cap.release()
                        active_index = wanted_index
                        self._state.set(None, None)
                        self.camera_status.emit(f"Camera {wanted_index}: opening…")
                        cap = self._open_camera(wanted_index)
                        if cap.isOpened():
                            self.camera_status.emit(f"Camera {wanted_index}: streaming")
                        else:
                            cap.release()
                            cap = None
                            logging.error("Could not open camera %s", wanted_index)
                            self.camera_status.emit(
                                f"Camera {wanted_index}: could not open — in use by "
                                "another app, or pick a different device"
                            )

                    if cap is None:
                        QThread.msleep(100)
                        continue

                    ok, frame = cap.read()
                    if not ok:
                        cap.release()
                        cap = None
                        logging.error("Camera %s read failed", active_index)
                        self.camera_status.emit(
                            f"Camera {active_index}: read failed — press Refresh to "
                            "reconnect"
                        )
                        continue

                    frame = cv2.flip(frame, 1)
                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    landmarker.detect_async(
                        mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb),
                        frame_index,
                    )
                    frame_index += 1

                    points, curls = self._state.get()
                    if points:
                        self._draw(frame, points)

                    if curls:
                        missing_frames = 0
                        smoothed = self._smoother.update(curls)
                    else:
                        missing_frames += 1
                        smoothed = (
                            self._smoother.hold()
                            if missing_frames <= HAND_LOST_GRACE_FRAMES
                            else self._smoother.relax()
                        )
                    if smoothed:
                        self.curls_ready.emit(smoothed)

                    # Brief dropouts still count as tracking, so the pose is held
                    # instead of snapping open.
                    tracking = missing_frames <= HAND_LOST_GRACE_FRAMES
                    if tracking != was_tracking:
                        was_tracking = tracking
                        self.tracking_changed.emit(tracking)

                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    height, width, _ = rgb.shape
                    image = QImage(
                        rgb.data, width, height, 3 * width, QImage.Format.Format_RGB888
                    )
                    self.frame_ready.emit(image.copy())
        except cv2.error:
            logging.exception("OpenCV failure")
            self.error.emit("OpenCV failure — see log")
        finally:
            if cap is not None:
                cap.release()
            self.finished.emit()

    @Slot()
    def stop(self) -> None:
        self._running = False

    def _on_result(self, result, output_image, timestamp_ms: int) -> None:
        # Runs on MediaPipe's own thread: shared state only, never widgets or signals.
        if not result.hand_landmarks:
            self._state.set(None, None)
            return

        hand = result.hand_landmarks[0]
        self._state.set([(lm.x, lm.y) for lm in hand], compute_curls(hand))

    @staticmethod
    def _draw(frame, points: list[tuple[float, float]]) -> None:
        height, width = frame.shape[:2]
        pts = [(int(x * width), int(y * height)) for x, y in points]
        for a, b in HAND_CONNECTIONS:
            cv2.line(frame, pts[a], pts[b], (0, 0, 0), 10, cv2.LINE_AA)
            cv2.line(frame, pts[a], pts[b], (0, 255, 0), 6, cv2.LINE_AA)
        for pt in pts:
            cv2.circle(frame, pt, 10, (0, 0, 0), -1)
            cv2.circle(frame, pt, 6, (0, 0, 255), -1)


class SerialWorker(QObject):
    """Streams `t,i,m,r,p,w\\n` to the Arduino on a fixed timer, off the Qt event loop."""

    connected = Signal(str)
    connection_lost = Signal(str)
    log_message = Signal(str)
    finished = Signal()

    def __init__(self, state: AngleState) -> None:
        super().__init__()
        self._state = state
        self._port: serial.Serial | None = None
        self._timer: QTimer | None = None
        self._last_sent: dict[str, int] | None = None
        self._last_sent_at = 0.0

    @Slot()
    def start(self) -> None:
        # Created here so the timer lives on the serial thread.
        self._timer = QTimer()
        self._timer.setInterval(SERIAL_INTERVAL_MS)
        self._timer.timeout.connect(self._tick)

    @Slot(str)
    def open_port(self, port_name: str) -> None:
        self.close_port()
        try:
            self._port = serial.Serial(
                port_name, BAUD_RATE, timeout=0.1, write_timeout=0.1
            )
        except serial.SerialException as exc:
            self._port = None
            logging.error("Could not open %s: %s", port_name, exc)
            self.log_message.emit(f"could not open {port_name}: {exc}")
            self.connection_lost.emit(f"Could not open {port_name}")
            return

        self._last_sent = None
        self._last_sent_at = 0.0
        if self._timer is not None:
            self._timer.start()
        self.log_message.emit(f"opened {port_name} at {BAUD_RATE} baud")
        self.connected.emit(port_name)

    @Slot()
    def close_port(self) -> None:
        if self._timer is not None:
            self._timer.stop()
        if self._port is not None:
            self._port.close()
            self._port = None
            self.log_message.emit("port closed")

    @Slot()
    def stop(self) -> None:
        self.close_port()
        self.finished.emit()

    def _drain_input(self, port: serial.Serial) -> None:
        waiting = port.in_waiting
        if not waiting:
            return
        text = port.read(waiting).decode("ascii", errors="replace")
        for line in text.splitlines():
            if line.strip():
                self.log_message.emit(f"RX  {line.strip()}")

    @Slot()
    def _tick(self) -> None:
        if self._port is None:
            return

        state_angles = self._state.get_angles()
        angles = {
            name: clamp_servo_angle(state_angles.get(name, SERVO_MIN_ANGLE))
            for name in FINGERTIPS
        }
        unchanged = self._last_sent is not None and all(
            abs(angles[name] - self._last_sent[name]) <= 1 for name in angles
        )
        now = time.monotonic()
        heartbeat_due = (now - self._last_sent_at) * 1000 >= SERIAL_HEARTBEAT_MS

        try:
            self._drain_input(self._port)
            if unchanged and not heartbeat_due:
                return
            line = ",".join(str(angles[name]) for name in FINGERTIPS) + f",{WRIST_ANGLE}\n"
            self._port.write(line.encode("ascii"))
        except serial.SerialException as exc:
            logging.error("Serial I/O failed: %s", exc)
            self.close_port()
            self.log_message.emit(f"connection lost: {exc}")
            self.connection_lost.emit("Serial connection lost")
            return

        self.log_message.emit(f"TX  {line.strip()}")
        self._last_sent = angles
        self._last_sent_at = now


class VideoWidget(QLabel):
    """Displays frames emitted by the vision worker."""

    def __init__(self) -> None:
        super().__init__()
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setMinimumSize(640, 480)
        self.setStyleSheet("background-color: #101010; color: #bbbbbb;")
        self.setText("Waiting for camera…")

    @Slot(QImage)
    def set_frame(self, image: QImage) -> None:
        self.setPixmap(QPixmap.fromImage(image))


class ServoAngleGauge(QWidget):
    """Circular indicator for a servo's current angle."""

    def __init__(self) -> None:
        super().__init__()
        self._angle = SERVO_MIN_ANGLE
        self.setFixedSize(104, 104)

    def set_angle(self, angle: int) -> None:
        self._angle = max(SERVO_MIN_ANGLE, min(SERVO_MAX_ANGLE, angle))
        self.update()

    def paintEvent(self, event) -> None:
        del event
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        dial = QRectF(8, 8, 88, 88)
        painter.setPen(QPen(QColor("#d6d6d6"), 8, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawArc(dial, 225 * 16, -270 * 16)

        span = SERVO_MAX_ANGLE - SERVO_MIN_ANGLE
        progress = (self._angle - SERVO_MIN_ANGLE) / span if span else 0.0
        painter.setPen(QPen(QColor("#22a06b"), 8, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawArc(dial, 225 * 16, int(-270 * progress * 16))

        needle_degrees = 225 - 270 * progress
        radians = needle_degrees * 3.141592653589793 / 180
        center = QPointF(52, 52)
        tip = QPointF(
            center.x() + 30 * math.cos(radians),
            center.y() - 30 * math.sin(radians),
        )
        painter.setPen(QPen(QColor("#202020"), 3, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(center, tip)
        painter.setBrush(QColor("#202020"))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.drawEllipse(center, 4, 4)

        painter.setPen(QColor("#202020"))
        font = painter.font()
        font.setBold(True)
        font.setPointSize(10)
        painter.setFont(font)
        painter.drawText(QRectF(20, 62, 64, 24), Qt.AlignmentFlag.AlignCenter, f"{self._angle}°")


class MainWindow(QMainWindow):
    open_port_requested = Signal(str)
    close_port_requested = Signal()
    stop_serial_requested = Signal()

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Vision Hand Tracking Controller - By Roxanne Moeen")

        self._video = VideoWidget()
        self._value_labels: dict[str, QLabel] = {}
        self._bars: dict[str, QProgressBar] = {}

        readings = QGridLayout()
        readings.setColumnStretch(1, 1)
        for row, name in enumerate(FINGERTIPS):
            bar = QProgressBar()
            bar.setRange(0, 100)
            bar.setTextVisible(False)
            value = QLabel("--")
            value.setMinimumWidth(48)
            value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

            readings.addWidget(QLabel(name.capitalize()), row, 0)
            readings.addWidget(bar, row, 1)
            readings.addWidget(value, row, 2)

            self._bars[name] = bar
            self._value_labels[name] = value

        self._auto_radio = QRadioButton("Auto (vision)")
        self._manual_radio = QRadioButton("Manual (sliders)")
        self._auto_radio.setChecked(True)
        self._auto_radio.toggled.connect(self._on_mode_changed)

        mode_row = QHBoxLayout()
        mode_row.addWidget(self._auto_radio)
        mode_row.addWidget(self._manual_radio)
        mode_row.addStretch(1)

        self._sliders: dict[str, QSlider] = {}
        manual = QGridLayout()
        manual.setColumnStretch(1, 1)
        for row, name in enumerate(FINGERTIPS):
            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(SERVO_MIN_ANGLE, SERVO_MAX_ANGLE)
            slider.setEnabled(False)
            slider.valueChanged.connect(self._on_slider_moved)

            manual.addWidget(QLabel(name.capitalize()), row, 0)
            manual.addWidget(slider, row, 1)
            self._sliders[name] = slider

        self._camera_combo = QComboBox()
        self._camera_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self._camera_combo.setMinimumContentsLength(24)
        self._refresh_cameras()
        # Held as an attribute so the hotplug notifier outlives __init__.
        self._media_devices = QMediaDevices(self)
        self._media_devices.videoInputsChanged.connect(self._refresh_cameras)
        camera_refresh_button = QPushButton("Refresh")
        camera_refresh_button.clicked.connect(self._on_camera_refresh_clicked)

        camera_row = QHBoxLayout()
        camera_row.addWidget(self._camera_combo, 1)
        camera_row.addWidget(camera_refresh_button)

        self._port_combo = QComboBox()
        self._port_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self._port_combo.setMinimumContentsLength(24)
        self._connect_button = QPushButton("Connect")
        self._connect_button.clicked.connect(self._on_connect_clicked)
        refresh_button = QPushButton("Refresh")
        refresh_button.clicked.connect(self._refresh_ports)

        port_row = QHBoxLayout()
        port_row.addWidget(self._port_combo, 1)
        port_row.addWidget(refresh_button)
        port_row.addWidget(self._connect_button)

        self._status = QLabel("Starting…")
        self._camera_status = QLabel("Camera: waiting…")
        self._camera_status.setWordWrap(True)
        self._serial_status = QLabel("Serial: disconnected")

        side = QVBoxLayout()
        side.addWidget(QLabel("Camera"))
        side.addLayout(camera_row)
        side.addWidget(self._camera_status)
        side.addSpacing(12)
        side.addWidget(QLabel("Arduino port"))
        side.addLayout(port_row)
        side.addWidget(self._serial_status)
        side.addSpacing(12)
        side.addWidget(QLabel("Control mode"))
        side.addLayout(mode_row)
        side.addLayout(manual)
        side.addSpacing(12)
        side.addWidget(QLabel("Finger curl (0.00 open → 1.00 closed)"))
        side.addLayout(readings)
        side.addWidget(self._status)
        side.addStretch(1)

        top = QHBoxLayout()
        top.addWidget(self._video, 1)
        top.addLayout(side)

        self._output_labels: dict[str, QLabel] = {}
        self._angle_gauges: dict[str, ServoAngleGauge] = {}
        output_row = QHBoxLayout()
        for name in FINGERTIPS:
            gauge = ServoAngleGauge()
            label = QLabel(f"{name.capitalize()}: --°")
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            label.setStyleSheet("font-weight: bold;")

            servo_output = QVBoxLayout()
            servo_output.setAlignment(Qt.AlignmentFlag.AlignCenter)
            servo_output.addWidget(gauge, 0, Qt.AlignmentFlag.AlignCenter)
            servo_output.addWidget(label)
            output_row.addLayout(servo_output, 1)

            self._angle_gauges[name] = gauge
            self._output_labels[name] = label

        layout = QVBoxLayout()
        layout.addLayout(top, 1)
        layout.addWidget(
            QLabel(
                f"Output sent to Arduino servos ({SERVO_MIN_ANGLE}–{SERVO_MAX_ANGLE}°)"
            )
        )
        layout.addLayout(output_row)

        central = QWidget()
        central.setLayout(layout)
        self.setCentralWidget(central)

        self._log_view = QPlainTextEdit()
        self._log_view.setReadOnly(True)
        self._log_view.setMaximumBlockCount(20000)  # ~11 min of TX at 30 Hz
        self._log_view.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        log_font = QFont("Consolas")
        log_font.setStyleHint(QFont.StyleHint.Monospace)
        self._log_view.setFont(log_font)

        self._log_enabled = QCheckBox("Log serial traffic")
        self._log_enabled.setChecked(True)
        copy_log_button = QPushButton("Copy all")
        copy_log_button.clicked.connect(self._copy_log)
        clear_log_button = QPushButton("Clear")
        clear_log_button.clicked.connect(self._log_view.clear)

        log_controls = QHBoxLayout()
        log_controls.addWidget(self._log_enabled)
        log_controls.addStretch(1)
        log_controls.addWidget(copy_log_button)
        log_controls.addWidget(clear_log_button)

        log_panel = QVBoxLayout()
        log_panel.addLayout(log_controls)
        log_panel.addWidget(self._log_view)
        log_container = QWidget()
        log_container.setLayout(log_panel)

        self._log_dock = QDockWidget("Serial log", self)
        self._log_dock.setWidget(log_container)
        self._log_dock.setAllowedAreas(
            Qt.DockWidgetArea.BottomDockWidgetArea | Qt.DockWidgetArea.RightDockWidgetArea
        )
        self.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, self._log_dock)
        self.menuBar().addMenu("View").addAction(self._log_dock.toggleViewAction())

        self._angles = AngleState()

        self._state = LandmarkState()
        self._thread = QThread(self)
        self._worker = VisionWorker(self._state, self._camera_combo.currentData())
        self._worker.moveToThread(self._thread)
        self._camera_combo.currentIndexChanged.connect(self._on_camera_changed)

        self._thread.started.connect(self._worker.start)
        self._worker.frame_ready.connect(self._video.set_frame)
        self._worker.curls_ready.connect(self._on_curls)
        self._worker.tracking_changed.connect(self._on_tracking_changed)
        self._worker.camera_status.connect(self._camera_status.setText)
        self._worker.error.connect(self._on_error)
        self._thread.start()

        self._serial_thread = QThread(self)
        self._serial_worker = SerialWorker(self._angles)
        self._serial_worker.moveToThread(self._serial_thread)

        self._serial_thread.started.connect(self._serial_worker.start)
        self.open_port_requested.connect(self._serial_worker.open_port)
        self.close_port_requested.connect(self._serial_worker.close_port)
        self.stop_serial_requested.connect(self._serial_worker.stop)
        self._serial_worker.connected.connect(self._on_serial_connected)
        self._serial_worker.connection_lost.connect(self._on_serial_lost)
        self._serial_worker.log_message.connect(self._append_log)
        self._serial_thread.start()

        self._refresh_ports()

    @Slot()
    def _copy_log(self) -> None:
        QApplication.clipboard().setText(self._log_view.toPlainText())

    @Slot(str)
    def _append_log(self, message: str) -> None:
        if not self._log_enabled.isChecked():
            return
        scrollbar = self._log_view.verticalScrollBar()
        follow_tail = scrollbar.value() == scrollbar.maximum()
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        text = message.replace("\x00", "")  # NUL truncates the Windows clipboard on paste
        self._log_view.appendPlainText(f"{stamp}  {text}")
        if not follow_tail:
            return
        scrollbar.setValue(scrollbar.maximum())

    @Slot()
    def _refresh_cameras(self) -> None:
        # Signals stay blocked so rebuilding the list never restarts the capture.
        previous = self._camera_combo.currentData()
        self._camera_combo.blockSignals(True)
        self._camera_combo.clear()
        for index, device in enumerate(QMediaDevices.videoInputs()):
            self._camera_combo.addItem(f"{index} — {device.description()}", index)
        if self._camera_combo.count() == 0:
            self._camera_combo.addItem("No camera found", -1)
        wanted = CAMERA_INDEX if previous is None else previous
        restored = self._camera_combo.findData(wanted)
        if restored >= 0:
            self._camera_combo.setCurrentIndex(restored)
        self._camera_combo.blockSignals(False)

    @Slot()
    def _on_camera_refresh_clicked(self) -> None:
        self._refresh_cameras()
        self._on_camera_changed()

    @Slot()
    def _on_camera_changed(self) -> None:
        self._camera_status.setText("Camera: switching…")
        self._worker.set_camera(self._camera_combo.currentData())

    @Slot()
    def _refresh_ports(self) -> None:
        previous = self._port_combo.currentData()
        self._port_combo.clear()
        for port in serial.tools.list_ports.comports():
            # On Windows the description already ends in "(COMx)".
            description = port.description or ""
            if not description or description == "n/a":
                label = port.device
            elif port.device in description:
                label = description
            else:
                label = f"{port.device} — {description}"
            self._port_combo.addItem(label, port.device)
            self._port_combo.setItemData(
                self._port_combo.count() - 1, label, Qt.ItemDataRole.ToolTipRole
            )
        if previous is not None:
            index = self._port_combo.findData(previous)
            if index >= 0:
                self._port_combo.setCurrentIndex(index)

    @Slot()
    def _on_connect_clicked(self) -> None:
        if self._connect_button.text() == "Disconnect":
            self.close_port_requested.emit()
            self._serial_status.setText("Serial: disconnected")
            self._connect_button.setText("Connect")
            return

        port_name = self._port_combo.currentData()
        if not port_name:
            self._serial_status.setText("Serial: no port selected")
            return
        self.open_port_requested.emit(port_name)

    @Slot(str)
    def _on_serial_connected(self, port_name: str) -> None:
        self._serial_status.setText(f"Serial: connected to {port_name}")
        self._connect_button.setText("Disconnect")

    @Slot(str)
    def _on_serial_lost(self, message: str) -> None:
        self._serial_status.setText(f"Serial: {message}")
        self._connect_button.setText("Connect")

    @Slot(bool)
    def _on_mode_changed(self, auto: bool) -> None:
        for slider in self._sliders.values():
            slider.setEnabled(not auto)
        if not auto:
            self._on_slider_moved()

    @Slot()
    def _on_slider_moved(self) -> None:
        if self._auto_radio.isChecked():
            return
        self._apply_angles({name: s.value() for name, s in self._sliders.items()})

    def _apply_angles(self, angles: dict[str, int]) -> None:
        self._angles.set_angles(angles)
        for name, angle in self._angles.get_angles().items():
            self._angle_gauges[name].set_angle(angle)
            self._output_labels[name].setText(f"{name.capitalize()}: {angle}°")

    @Slot(dict)
    def _on_curls(self, curls: dict) -> None:
        for name, value in curls.items():
            self._value_labels[name].setText(f"{value:.2f}")
            self._bars[name].setValue(int(value * 100))
        if self._auto_radio.isChecked():
            self._apply_angles(curls_to_angles(curls))

    @Slot(bool)
    def _on_tracking_changed(self, tracking: bool) -> None:
        self._status.setText(
            "Hand detected" if tracking else "No hand — relaxing to neutral"
        )

    @Slot(str)
    def _on_error(self, message: str) -> None:
        self._status.setText(message)
        logging.error(message)

    def closeEvent(self, event) -> None:
        self._worker.stop()
        self._thread.quit()
        self._thread.wait()
        self.stop_serial_requested.emit()
        self._serial_thread.quit()
        self._serial_thread.wait()
        super().closeEvent(event)


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    app = QApplication([])
    window = MainWindow()
    window.show()
    app.exec()


if __name__ == "__main__":
    main()
