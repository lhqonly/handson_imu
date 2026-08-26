"""Vendor-style ReboCap dashboard with an embedded MuJoCo renderer.

The public ReboCap SDK exposes solved ``pose24`` frames, not tracker-level
configuration or telemetry.  This UI keeps those concepts separate: the
left-hand catalog never guesses physical tracker state from solved bone motion,
while the status cards report what can actually be proved at the SDK boundary
(transport, pose frames and motion).
"""

from __future__ import annotations

import math
import queue
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import ClassVar, Protocol, Self

import mujoco
import numpy as np
from PySide6.QtCore import QPointF, QRectF, QSize, Qt, QTimer
from PySide6.QtGui import QCloseEvent, QColor, QFont, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from .rebocap_mock import TwoHandMockSource
from .rebocap_skeleton import apply_rebocap_frame, load_rebocap_model
from .rebocap_source import (
    DEFAULT_REBOCAP_PORT,
    DEFAULT_REBOCAP_SDK_PATH,
    REBOCAP_JOINT_NAMES,
    RebocapError,
    RebocapFrame,
    RebocapSource,
    RebocapTimeout,
)
from .rebocap_tracker import (
    TRACKER_SLOTS,
    tracker_slot_evidence,
)

_BACKGROUND = "#17191b"
_PANEL = "#242628"
_PANEL_ALT = "#2c2e30"
_TEXT = "#e7e9eb"
_MUTED = "#92979c"
_CYAN = "#41d5ea"
_AMBER = "#ffbd5a"
_RED = "#ff6b6b"
_GREEN = "#55d69e"


class _FrameSource(Protocol):
    @property
    def is_open(self) -> bool: ...

    def open(self) -> Self: ...

    def close(self) -> None: ...

    def wait_for_frame(self, *, timeout_s: float = 2.0) -> RebocapFrame: ...


@dataclass(frozen=True, slots=True)
class _WorkerSnapshot:
    connected: bool
    received_count: int
    latest_frame: RebocapFrame | None
    latest_received_at: float | None
    receive_fps: float | None


class _SourceWorker:
    """Own a source on one Python thread and publish only its latest frame."""

    def __init__(self, source: _FrameSource) -> None:
        self._source = source
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._events: queue.SimpleQueue[tuple[str, str]] = queue.SimpleQueue()
        self._thread: threading.Thread | None = None
        self._connected = False
        self._received_count = 0
        self._latest_frame: RebocapFrame | None = None
        self._latest_received_at: float | None = None
        self._receive_times: deque[float] = deque(maxlen=240)

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("source worker has already been started")
        self._thread = threading.Thread(
            target=self._run,
            name="rebocap-source",
            daemon=True,
        )
        self._thread.start()

    def stop(self, *, timeout_s: float = 2.0) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=timeout_s)

    def snapshot(self) -> _WorkerSnapshot:
        with self._lock:
            fps: float | None = None
            if len(self._receive_times) >= 2:
                interval = self._receive_times[-1] - self._receive_times[0]
                if interval > 0.0:
                    fps = (len(self._receive_times) - 1) / interval
            return _WorkerSnapshot(
                connected=self._connected,
                received_count=self._received_count,
                latest_frame=self._latest_frame,
                latest_received_at=self._latest_received_at,
                receive_fps=fps,
            )

    def drain_events(self) -> tuple[tuple[str, str], ...]:
        events: list[tuple[str, str]] = []
        while True:
            try:
                events.append(self._events.get_nowait())
            except queue.Empty:
                return tuple(events)

    def _run(self) -> None:
        try:
            self._source.open()
            with self._lock:
                self._connected = True
            self._events.put(("connected", ""))
            while not self._stop.is_set():
                try:
                    frame = self._source.wait_for_frame(timeout_s=0.2)
                except RebocapTimeout:
                    continue
                except RebocapError as error:
                    self._events.put(("error", str(error)))
                    break
                except Exception as error:  # noqa: BLE001 - isolate the vendor thread.
                    self._events.put(("error", f"数据源异常：{error}"))
                    break

                received_at = time.monotonic()
                with self._lock:
                    self._received_count += 1
                    self._latest_frame = frame
                    self._latest_received_at = received_at
                    self._receive_times.append(received_at)
        except RebocapError as error:
            self._events.put(("error", str(error)))
        except Exception as error:  # noqa: BLE001 - report native-extension failures.
            self._events.put(("error", f"连接数据源失败：{error}"))
        finally:
            try:
                self._source.close()
            except Exception as error:  # noqa: BLE001 - keep shutdown observable.
                self._events.put(("error", f"关闭数据源失败：{error}"))
            with self._lock:
                was_connected = self._connected
                self._connected = False
            if was_connected:
                self._events.put(("disconnected", ""))


class TrackerBodyMap(QWidget):
    """Small original body schematic whose status dots map to the 15 slots."""

    _DOTS: ClassVar[dict[int, tuple[float, float]]] = {
        0: (0.50, 0.44),
        1: (0.43, 0.56),
        2: (0.57, 0.56),
        3: (0.41, 0.70),
        4: (0.59, 0.70),
        5: (0.39, 0.87),
        6: (0.61, 0.87),
        7: (0.50, 0.31),
        8: (0.50, 0.13),
        9: (0.35, 0.32),
        10: (0.65, 0.32),
        11: (0.25, 0.43),
        12: (0.75, 0.43),
        13: (0.17, 0.56),
        14: (0.83, 0.56),
    }

    def __init__(self) -> None:
        super().__init__()
        self._active: set[int] = set()
        self.setMinimumSize(QSize(300, 300))
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_active_slots(self, tracker_ids: set[int]) -> None:
        self._active = set(tracker_ids)
        self.update()

    def paintEvent(self, event: object) -> None:
        del event
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor(_PANEL))

        width = float(self.width())
        height = float(self.height())
        outline = QPen(QColor("#d7d9db"), 2.0)
        outline.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(outline)
        painter.setBrush(Qt.BrushStyle.NoBrush)

        def point(x: float, y: float) -> QPointF:
            return QPointF(x * width, y * height)

        painter.drawEllipse(QRectF(0.44 * width, 0.055 * height, 0.12 * width, 0.14 * height))
        painter.drawRoundedRect(
            QRectF(0.39 * width, 0.23 * height, 0.22 * width, 0.25 * height),
            34.0,
            34.0,
        )
        painter.drawEllipse(QRectF(0.40 * width, 0.43 * height, 0.20 * width, 0.17 * height))
        for start, end in (
            ((0.39, 0.27), (0.28, 0.41)),
            ((0.28, 0.41), (0.18, 0.57)),
            ((0.61, 0.27), (0.72, 0.41)),
            ((0.72, 0.41), (0.82, 0.57)),
            ((0.45, 0.57), (0.41, 0.72)),
            ((0.41, 0.72), (0.39, 0.90)),
            ((0.55, 0.57), (0.59, 0.72)),
            ((0.59, 0.72), (0.61, 0.90)),
        ):
            painter.drawLine(point(*start), point(*end))

        painter.setPen(QPen(QColor("#151719"), 1.0))
        for tracker_id, (x, y) in self._DOTS.items():
            color = QColor(_CYAN if tracker_id in self._active else "#4b4e51")
            painter.setBrush(color)
            radius = 7.0 if tracker_id in self._active else 6.0
            center = point(x, y)
            painter.drawEllipse(center, radius, radius)


class _StatusValue(QLabel):
    def __init__(self, text: str = "—", *, color: str = _TEXT) -> None:
        super().__init__(text)
        self.setStyleSheet(f"color: {color}; font-size: 14px; font-weight: 600;")
        self.setWordWrap(True)

    def set_value(self, text: str, color: str = _TEXT) -> None:
        self.setText(text)
        self.setStyleSheet(f"color: {color}; font-size: 14px; font-weight: 600;")


class RebocapDashboard(QMainWindow):
    """One-window dashboard for mock or live ReboCap pose24 streams."""

    def __init__(
        self,
        *,
        source_mode: str = "mock",
        port: int = DEFAULT_REBOCAP_PORT,
        sdk_path: str | Path = DEFAULT_REBOCAP_SDK_PATH,
        auto_connect: bool = True,
    ) -> None:
        super().__init__()
        if source_mode not in {"mock", "sdk"}:
            raise ValueError("source_mode must be 'mock' or 'sdk'")
        if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
            raise ValueError("port must be an integer in 1..65535")

        self._sdk_path = Path(sdk_path)
        self._source_mode = source_mode
        self._worker: _SourceWorker | None = None
        self._connected_started_at: float | None = None
        self._last_seen_count = 0
        self._last_frame: RebocapFrame | None = None
        self._paused = False
        self._needs_render = True
        self._active_tracker_ids = frozenset(
            evidence.slot.tracker_id
            for evidence in tracker_slot_evidence(source_mode)
            if evidence.highlighted
        )

        self._model, self._data = load_rebocap_model()
        self._renderer = mujoco.Renderer(self._model, height=540, width=960)
        self._camera = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(self._camera)
        self._reset_camera()
        apply_rebocap_frame(
            self._model,
            self._data,
            _neutral_frame(),
            active_tracker_ids=self._active_tracker_ids,
        )

        self._build_ui(port)
        self._apply_style()
        self.setWindowTitle("ReboCap → MuJoCo 数据通路")
        self.resize(1560, 940)

        self._timer = QTimer(self)
        self._timer.setInterval(33)
        self._timer.timeout.connect(self._refresh)
        self._timer.start()
        if auto_connect:
            QTimer.singleShot(0, self.connect_source)

    def _build_ui(self, port: int) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        outer = QHBoxLayout(root)
        outer.setContentsMargins(14, 14, 14, 14)
        outer.setSpacing(14)

        left = QFrame()
        left.setObjectName("panel")
        left.setFixedWidth(390)
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(12, 12, 12, 12)
        left_layout.setSpacing(10)

        title = QLabel("跟踪器槽位")
        title.setObjectName("sectionTitle")
        self._tracker_subtitle = QLabel()
        self._tracker_subtitle.setObjectName("muted")
        self._tracker_subtitle.setWordWrap(True)
        self._body_map = TrackerBodyMap()
        left_layout.addWidget(title)
        left_layout.addWidget(self._tracker_subtitle)
        left_layout.addWidget(self._body_map, 4)

        self._tracker_table = QTableWidget(len(TRACKER_SLOTS), 6)
        self._tracker_table.setHorizontalHeaderLabels(
            ["名称", "ID", "节点状态", "电池", "信号", "Magnet"]
        )
        self._tracker_table.verticalHeader().setVisible(False)
        self._tracker_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self._tracker_table.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self._tracker_table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self._tracker_table.setShowGrid(False)
        self._tracker_table.horizontalHeader().setStretchLastSection(True)
        widths = (88, 32, 78, 42, 42)
        for index, width in enumerate(widths):
            self._tracker_table.setColumnWidth(index, width)
        for row, slot in enumerate(TRACKER_SLOTS):
            values = (
                slot.name_zh,
                str(slot.tracker_id),
                "—",
                "—",
                "—",
                "—",
            )
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                if column > 0:
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                if column >= 2:
                    item.setForeground(QColor(_MUTED))
                self._tracker_table.setItem(row, column, item)
            self._tracker_table.setRowHeight(row, 25)
        left_layout.addWidget(self._tracker_table, 6)
        telemetry_note = QLabel("物理节点配置 / 在线 / 电池 / 信号 / Magnet：公开 DLL SDK 均未提供")
        telemetry_note.setObjectName("warning")
        telemetry_note.setWordWrap(True)
        left_layout.addWidget(telemetry_note)
        outer.addWidget(left)

        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(14)

        scene_panel = QFrame()
        scene_panel.setObjectName("panel")
        scene_layout = QVBoxLayout(scene_panel)
        scene_layout.setContentsMargins(12, 10, 12, 12)
        scene_header = QHBoxLayout()
        scene_title = QLabel("MuJoCo 24 骨骼预览")
        scene_title.setObjectName("sectionTitle")
        self._scene_badge = QLabel("REFERENCE")
        self._scene_badge.setObjectName("badge")
        scene_header.addWidget(scene_title)
        scene_header.addStretch(1)
        scene_header.addWidget(self._scene_badge)
        scene_layout.addLayout(scene_header)
        self._scene = QLabel()
        self._scene.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._scene.setMinimumHeight(500)
        self._scene.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._scene.setStyleSheet("background: #1d1f21; border-radius: 12px;")
        scene_layout.addWidget(self._scene, 1)
        right_layout.addWidget(scene_panel, 7)

        cards = QHBoxLayout()
        cards.setSpacing(12)

        status_card, status_grid = _card("链路状态")
        self._transport_value = _StatusValue("未连接", color=_MUTED)
        self._pose_value = _StatusValue("0 帧", color=_MUTED)
        self._fps_value = _StatusValue("—")
        self._age_value = _StatusValue("—")
        _add_status_row(status_grid, 0, "WebSocket", self._transport_value)
        _add_status_row(status_grid, 1, "pose24", self._pose_value)
        _add_status_row(status_grid, 2, "接收帧率", self._fps_value)
        _add_status_row(status_grid, 3, "最后帧龄", self._age_value)
        cards.addWidget(status_card, 1)

        truth_card, truth_grid = _card("数据判定")
        self._truth_value = _StatusValue("尚未验证", color=_MUTED)
        self._motion_value = _StatusValue("—")
        self._timestamp_value = _StatusValue("—")
        _add_status_row(truth_grid, 0, "结论", self._truth_value)
        _add_status_row(truth_grid, 1, "骨骼变化", self._motion_value)
        _add_status_row(truth_grid, 2, "SDK 时间戳", self._timestamp_value)
        note = QLabel("pose24 是镜像/IK 后的解算骨架，不能反推物理节点配置或在线状态")
        note.setObjectName("warning")
        note.setWordWrap(True)
        truth_grid.addWidget(note, 4, 0, 1, 2)
        cards.addWidget(truth_card, 1)

        control_card, control_grid = _card("连接与视图")
        self._source_combo = QComboBox()
        self._source_combo.addItem("双手模拟（13 / 14）", "mock")
        self._source_combo.addItem("ReboCap SDK（真实 pose24）", "sdk")
        self._source_combo.setCurrentIndex(0 if self._source_mode == "mock" else 1)
        self._source_combo.currentIndexChanged.connect(self._source_selection_changed)
        self._port_spin = QSpinBox()
        self._port_spin.setRange(1, 65535)
        self._port_spin.setValue(port)
        self._connect_button = QPushButton("连接")
        self._connect_button.setObjectName("primaryButton")
        self._connect_button.clicked.connect(self._toggle_connection)
        self._pause_button = QPushButton("暂停画面")
        self._pause_button.clicked.connect(self._toggle_pause)
        reset_button = QPushButton("重置视角")
        reset_button.clicked.connect(self._reset_camera_and_render)
        control_grid.addWidget(QLabel("数据源"), 1, 0)
        control_grid.addWidget(self._source_combo, 1, 1)
        control_grid.addWidget(QLabel("端口"), 2, 0)
        control_grid.addWidget(self._port_spin, 2, 1)
        buttons = QHBoxLayout()
        buttons.addWidget(self._connect_button)
        buttons.addWidget(self._pause_button)
        buttons.addWidget(reset_button)
        control_grid.addLayout(buttons, 3, 0, 1, 2)
        self._mode_note = QLabel()
        self._mode_note.setObjectName("muted")
        self._mode_note.setWordWrap(True)
        control_grid.addWidget(self._mode_note, 4, 0, 1, 2)
        cards.addWidget(control_card, 1)
        right_layout.addLayout(cards, 3)
        outer.addWidget(right, 1)
        self._update_tracker_evidence(self._source_mode, reset_pose=True)

    def _apply_style(self) -> None:
        self.setStyleSheet(
            f"""
            QMainWindow, QWidget {{ background: {_BACKGROUND}; color: {_TEXT}; }}
            QFrame#panel {{ background: {_PANEL}; border-radius: 16px; }}
            QFrame#card {{ background: {_PANEL}; border-radius: 14px; }}
            QLabel#sectionTitle {{ font-size: 18px; font-weight: 700; }}
            QLabel#muted {{ color: {_MUTED}; font-size: 12px; }}
            QLabel#warning {{ color: {_AMBER}; font-size: 12px; }}
            QLabel#badge {{ color: {_CYAN}; background: #17434a; padding: 4px 10px;
                           border-radius: 8px; font-size: 11px; font-weight: 700; }}
            QTableWidget {{ background: {_PANEL}; alternate-background-color: {_PANEL_ALT};
                            border: none; color: {_TEXT}; }}
            QHeaderView::section {{ background: #202224; color: #bfc3c7; border: none;
                                    padding: 5px; font-weight: 600; }}
            QComboBox, QSpinBox {{ background: {_PANEL_ALT}; border: 1px solid #4a4d50;
                                  border-radius: 7px; padding: 7px; min-height: 20px; }}
            QComboBox QAbstractItemView {{ background: {_PANEL_ALT}; color: {_TEXT}; }}
            QPushButton {{ background: #3a3d40; border: none; border-radius: 8px;
                           padding: 8px 12px; font-weight: 600; }}
            QPushButton:hover {{ background: #494d50; }}
            QPushButton#primaryButton {{ background: {_CYAN}; color: #102126; }}
            QPushButton#primaryButton:hover {{ background: #75e5f3; }}
            """
        )
        font = QFont()
        font.setFamilies(["Microsoft YaHei UI", "Segoe UI"])
        font.setPointSize(10)
        QApplication.instance().setFont(font)  # type: ignore[union-attr]

    def _source_selection_changed(self) -> None:
        if self._worker is not None:
            return
        mode = str(self._source_combo.currentData())
        self._source_mode = mode
        self._last_frame = None
        self._update_tracker_evidence(mode, reset_pose=True)

    def _update_tracker_evidence(self, source_mode: str, *, reset_pose: bool) -> None:
        evidence_rows = tracker_slot_evidence(source_mode)
        self._active_tracker_ids = frozenset(
            evidence.slot.tracker_id for evidence in evidence_rows if evidence.highlighted
        )
        self._body_map.set_active_slots(set(self._active_tracker_ids))

        if source_mode == "mock":
            self._tracker_subtitle.setText("模拟注入槽位：左手 13 / 右手 14（非硬件状态）")
            self._mode_note.setText("13/14 只表示本程序模拟注入，不代表真实跟踪器已配置。")
        else:
            self._tracker_subtitle.setText("真实物理节点：公开 SDK 未提供，无法从 pose24 判定")
            self._mode_note.setText(
                "SDK 只返回解算后的 pose24；左右镜像、IK 与父骨骼继承会改变骨骼表现。"
            )

        for row, evidence in enumerate(evidence_rows):
            item = self._tracker_table.item(row, 2)
            if item is None:
                raise RuntimeError(f"tracker status item is missing for row {row}")
            item.setText(evidence.status_zh)
            item.setForeground(QColor(_CYAN if evidence.highlighted else _MUTED))

        if reset_pose:
            apply_rebocap_frame(
                self._model,
                self._data,
                _neutral_frame(),
                active_tracker_ids=self._active_tracker_ids,
            )
            self._needs_render = True

    def connect_source(self) -> None:
        if self._worker is not None:
            self.disconnect_source()
        mode = str(self._source_combo.currentData())
        port = self._port_spin.value()
        self._source_mode = mode
        self._last_seen_count = 0
        self._last_frame = None
        self._update_tracker_evidence(mode, reset_pose=True)
        if mode == "mock":
            source: _FrameSource = TwoHandMockSource()
            self._truth_value.set_value("合成数据（非硬件）", _AMBER)
            self._scene_badge.setText("MOCK · HANDS 13/14")
            transport_text = "不适用·模拟源"
            transport_color = _MUTED
        else:
            source = RebocapSource(
                port=port,
                coordinate="blender",
                sdk_path=self._sdk_path,
            )
            self._truth_value.set_value("等待 DLL 姿态帧", _AMBER)
            self._scene_badge.setText(f"SDK · :{port}")
            transport_text = "连接中…"
            transport_color = _AMBER

        self._connected_started_at = time.monotonic()
        self._transport_value.set_value(transport_text, transport_color)
        self._pose_value.set_value("0 帧", _MUTED)
        self._fps_value.set_value("—")
        self._age_value.set_value("—")
        self._motion_value.set_value("等待姿态", _MUTED)
        self._timestamp_value.set_value("—")
        self._source_combo.setEnabled(False)
        self._port_spin.setEnabled(False)
        self._connect_button.setText("断开")
        self._worker = _SourceWorker(source)
        self._worker.start()

    def disconnect_source(self) -> None:
        worker = self._worker
        self._worker = None
        if worker is not None:
            worker.stop()
        self._source_combo.setEnabled(True)
        self._port_spin.setEnabled(True)
        self._connect_button.setText("连接")
        self._transport_value.set_value("未连接", _MUTED)
        self._pose_value.set_value(f"{self._last_seen_count} 帧", _MUTED)
        self._connected_started_at = None

    def _toggle_connection(self) -> None:
        if self._worker is None:
            self.connect_source()
        else:
            self.disconnect_source()

    def _toggle_pause(self) -> None:
        self._paused = not self._paused
        self._pause_button.setText("继续画面" if self._paused else "暂停画面")
        if not self._paused:
            self._needs_render = True

    def _reset_camera(self) -> None:
        self._camera.lookat[:] = [0.0, 0.0, 1.05]
        self._camera.distance = 2.75
        self._camera.azimuth = 135.0
        self._camera.elevation = -8.0

    def _reset_camera_and_render(self) -> None:
        self._reset_camera()
        self._needs_render = True

    def _refresh(self) -> None:
        worker = self._worker
        if worker is not None:
            for kind, message in worker.drain_events():
                if kind == "connected":
                    if self._source_mode == "mock":
                        self._transport_value.set_value("不适用·模拟源", _MUTED)
                    else:
                        self._transport_value.set_value("已连接", _GREEN)
                elif kind == "error":
                    self._transport_value.set_value("错误", _RED)
                    self._truth_value.set_value(message, _RED)
                elif kind == "disconnected" and self._worker is worker:
                    self._transport_value.set_value("已断开", _MUTED)

            snapshot = worker.snapshot()
            if (
                snapshot.received_count != self._last_seen_count
                and snapshot.latest_frame is not None
            ):
                previous = self._last_frame
                self._last_frame = snapshot.latest_frame
                self._last_seen_count = snapshot.received_count
                apply_rebocap_frame(
                    self._model,
                    self._data,
                    snapshot.latest_frame,
                    active_tracker_ids=self._active_tracker_ids,
                )
                self._needs_render = True
                self._pose_value.set_value(f"{snapshot.received_count} 帧", _GREEN)
                self._timestamp_value.set_value(f"{snapshot.latest_frame.timestamp_s:.3f} s")
                motion_deg = _frame_motion_degrees(previous, snapshot.latest_frame)
                if motion_deg is None:
                    self._motion_value.set_value("已收到首帧", _GREEN)
                elif motion_deg >= 0.25:
                    self._motion_value.set_value(f"变化 {motion_deg:.2f}°", _GREEN)
                else:
                    self._motion_value.set_value(f"静止 {motion_deg:.3f}°", _TEXT)
                if self._source_mode == "sdk":
                    self._truth_value.set_value("DLL pose24 已证实", _GREEN)

            if snapshot.receive_fps is not None:
                self._fps_value.set_value(f"{snapshot.receive_fps:.1f} Hz")
            if snapshot.latest_received_at is not None:
                age_ms = max(0.0, time.monotonic() - snapshot.latest_received_at) * 1000.0
                color = _GREEN if age_ms < 250.0 else _AMBER
                self._age_value.set_value(f"{age_ms:.0f} ms", color)
            elif snapshot.connected and self._connected_started_at is not None:
                waited = time.monotonic() - self._connected_started_at
                if waited >= 1.0:
                    self._pose_value.set_value("无帧·等待校准/硬件", _AMBER)
                    if self._source_mode == "sdk":
                        self._truth_value.set_value("仅握手成功，姿态未证实", _AMBER)

        if self._needs_render and not self._paused:
            self._render_scene()
            self._needs_render = False

    def _render_scene(self) -> None:
        self._renderer.update_scene(self._data, camera=self._camera)
        pixels = np.ascontiguousarray(self._renderer.render())
        height, width, channels = pixels.shape
        if channels != 3:
            raise RuntimeError("MuJoCo renderer must return RGB pixels")
        image = QImage(
            pixels.data,
            width,
            height,
            width * channels,
            QImage.Format.Format_RGB888,
        ).copy()
        pixmap = QPixmap.fromImage(image)
        target = self._scene.size()
        if target.width() > 1 and target.height() > 1:
            pixmap = pixmap.scaled(
                target,
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
        self._scene.setPixmap(pixmap)

    def resizeEvent(self, event: object) -> None:
        super().resizeEvent(event)  # type: ignore[arg-type]
        self._needs_render = True

    def closeEvent(self, event: QCloseEvent) -> None:
        self._timer.stop()
        self.disconnect_source()
        self._renderer.close()
        event.accept()


def _card(title: str) -> tuple[QFrame, QGridLayout]:
    card = QFrame()
    card.setObjectName("card")
    layout = QGridLayout(card)
    layout.setContentsMargins(15, 12, 15, 12)
    layout.setHorizontalSpacing(12)
    layout.setVerticalSpacing(8)
    label = QLabel(title)
    label.setObjectName("sectionTitle")
    layout.addWidget(label, 0, 0, 1, 2)
    return card, layout


def _add_status_row(layout: QGridLayout, row: int, name: str, value: QLabel) -> None:
    label = QLabel(name)
    label.setObjectName("muted")
    layout.addWidget(label, row + 1, 0)
    layout.addWidget(value, row + 1, 1)


def _neutral_frame() -> RebocapFrame:
    identity = (1.0, 0.0, 0.0, 0.0)
    return RebocapFrame(
        root_position_m=(0.0, 0.0, 0.95),
        pose24_wxyz=tuple(identity for _ in REBOCAP_JOINT_NAMES),
        static_index=-1,
        timestamp_s=0.0,
    )


def _frame_motion_degrees(previous: RebocapFrame | None, current: RebocapFrame) -> float | None:
    if previous is None:
        return None
    maximum = 0.0
    for before, after in zip(previous.pose24_wxyz, current.pose24_wxyz, strict=True):
        dot = abs(float(np.dot(before, after)))
        angle = 2.0 * math.acos(max(-1.0, min(1.0, dot)))
        maximum = max(maximum, math.degrees(angle))
    return maximum


def run_rebocap_dashboard(
    *,
    source_mode: str = "mock",
    port: int = DEFAULT_REBOCAP_PORT,
    sdk_path: str | Path = DEFAULT_REBOCAP_SDK_PATH,
    auto_connect: bool = True,
    duration_s: float | None = None,
) -> int:
    """Run the Qt dashboard and return its application exit status."""

    if duration_s is not None and (not math.isfinite(duration_s) or duration_s < 0.0):
        raise ValueError("duration_s must be finite and non-negative, or None")
    application = QApplication.instance()
    owns_application = application is None
    if application is None:
        application = QApplication(sys.argv[:1])
    window = RebocapDashboard(
        source_mode=source_mode,
        port=port,
        sdk_path=sdk_path,
        auto_connect=auto_connect,
    )
    window.show()
    if duration_s is not None:
        QTimer.singleShot(round(duration_s * 1000.0), window.close)
    if owns_application:
        return int(application.exec())
    return 0


__all__ = ["RebocapDashboard", "TrackerBodyMap", "run_rebocap_dashboard"]
