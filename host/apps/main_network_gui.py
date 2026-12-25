"""4WS MainのUDPデバッグとDualSenseの入力確認を行うデスクトップ画面。"""

import argparse
import math
import struct
import sys
import threading
import time
from collections import deque
from queue import Empty

from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import QColor, QKeySequence, QPainter, QPen, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from cm4.bridge.packet_codec import PAD_POLAR_BIT, build_packet, encode_two_byte
from host.apps.main_motion_plot import ODOMETRY, TRACKER, MotionPlot
from host.lib.atlas_motion import CORNERS, PROFILES, encode_motion
from host.lib.feedback.receiver import subscribe_endpoint
from host.lib.main_dualsense import DualSense, Intent, PadControl
from host.lib.main_network import Link, neutral_command
from host.lib.main_network_log import SessionLog, diagnostic_fields
from host.lib.tracker import DEFAULT_GROUP, DEFAULT_PORT, TrackerReceiver, compare, metrics


def row(*widgets):
    layout = QHBoxLayout()
    for widget in widgets:
        if widget is None:
            layout.addStretch()
        elif isinstance(widget, str):
            layout.addWidget(QLabel(widget))
        else:
            layout.addWidget(widget)
    return layout


def spin(low, high, value, decimals=0, unit=""):
    box = QDoubleSpinBox() if decimals else QSpinBox()
    if decimals:
        box.setDecimals(decimals)
        box.setSingleStep(10 ** -decimals)
    box.setRange(low, high)
    box.setValue(value)
    box.setSuffix(unit)
    box.setKeyboardTracking(False)
    return box


def display(value, digits=1):
    return "—" if value is None else f"{value:.{digits}f}"


class Pad(QWidget):
    """前方を上、左方向を左に描く。入力パッドとスティック表示で共用する。"""

    def __init__(self, size, action=None):
        super().__init__()
        self.setFixedSize(size, size)
        self.action = action
        self.x = self.y = 0
        self.radius = size / 2 - (18 if action else 5)

    def set_axes(self, x, y):
        self.x, self.y = x, y
        self.update()

    def mousePressEvent(self, event):
        if self.action and event.buttons() & Qt.LeftButton:
            point = event.position() - QPointF(self.width()/2, self.height()/2)
            self.action(min(5, math.hypot(point.x(), point.y()) * 5 / self.radius),
                        math.degrees(math.atan2(-point.x(), -point.y())))

    mouseMoveEvent = mousePressEvent

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.translate(self.width()/2, self.height()/2)
        r = self.radius
        painter.setPen(QPen(QColor("#cbd9e7")))
        for i in range(1, 6) if self.action else (5,):
            painter.drawEllipse(QPointF(), r*i/5, r*i/5)
        painter.drawLine(QPointF(-r, 0), QPointF(r, 0))
        painter.drawLine(QPointF(0, -r), QPointF(0, r))
        if self.action:
            painter.setPen(QColor("#52677c"))
            painter.drawText(QPointF(-9, -r-4), "+X")
            painter.drawText(QPointF(-r-17, 4), "+Y")
        tip = QPointF(self.x*r, self.y*r)
        painter.setPen(QPen(QColor("#235dc9"), 2))
        painter.drawLine(QPointF(), tip)
        painter.setBrush(QColor("#235dc9"))
        painter.drawEllipse(tip, 4, 4)
        painter.end()


class Console(QWidget):
    def __init__(self, machine=0, interface="auto", port=12345, log_dir=None, tracker=None):
        """trackerはTracker受信の設定(dict)。Noneなら受信せず、Tracker比較タブは未受信表示になる。"""
        super().__init__()
        self.setWindowTitle("4WS Main ・ ネットワークデバッグ")
        self.link = self.worker = self.tracker = None
        self.waiting_since = None
        self.machine, self.interface, self.port = machine, interface, port
        self.fresh = self.world = self.calibrating = False
        self.last_poll = self.last_log = self.retry_at = 0
        self.last_tx = 0
        self.last_packet = None
        self.controller = PadControl()
        self.intent = Intent()
        self.sample = None
        self.lines = deque(maxlen=150)
        self.inputs = {}
        self.counter = 0
        self.setStyleSheet("""
            QWidget {color:#182d45; font-size:13px}
            QWidget#surface {background:#eff3f7}
            QGroupBox {background:white; border:1px solid #d5dfea; border-radius:8px;
                       padding:25px 10px 8px; font-weight:bold}
            QGroupBox::title {subcontrol-origin:margin; left:14px; top:7px}
            QPushButton,QComboBox,QAbstractSpinBox,QLineEdit {background:white; border:1px solid #c7d4e2;
                      border-radius:5px; padding:5px}
            QPushButton {padding:6px 14px}
            QPushButton:hover {border-color:#2866bd}
            QPushButton#start {background:#215bc8; color:white}
            QPushButton#stop {background:#ffefef; color:#ac1c27}
            QPushButton:disabled,QPushButton#start:disabled {background:#e3e9f0; color:#8091a5}
            QTabBar::tab {padding:7px 12px; background:#edf2f8}
            QTabBar::tab:selected {background:#dbe9ff; color:#164ba7}
            QTabWidget::pane {border:0}
            QPlainTextEdit,QTableWidget {background:white; border:0; gridline-color:#e2e8f0}
            QHeaderView::section {background:#eff4f9; border:0; padding:4px}
            QLabel#title {background:#13273d; color:white; padding:10px 16px; font-size:17px; font-weight:bold}
            QLabel#status {color:#007466; font-weight:bold}
        """)
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        title = QLabel("4WS Main    │    ネットワークデバッグ")
        title.setObjectName("title")
        root.addWidget(title)
        self.relay_password = None
        self.ssh_box = QWidget()
        ssh = QHBoxLayout(self.ssh_box)
        ssh.addWidget(QLabel(f"UDP受信ポート予約中　radxa@192.168.20.{100 + machine} のSSHパスワード"))
        self.password = QLineEdit()
        self.password.setEchoMode(QLineEdit.Password)
        ssh.addWidget(self.password)
        login = QPushButton("帰還中継に接続")
        login.clicked.connect(self.login)
        self.password.returnPressed.connect(self.login)
        ssh.addWidget(login)
        root.addWidget(self.ssh_box)
        self.ssh_box.hide()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        surface = QWidget()
        surface.setObjectName("surface")
        scroll.setWidget(surface)
        root.addWidget(scroll)
        layout = QGridLayout(surface)
        layout.setColumnStretch(0, 5)
        layout.setColumnStretch(1, 7)
        self.state = QLabel("接続待ち")
        self.state.setObjectName("status")
        self.operation = QLabel("停止中")
        self.operation.setObjectName("status")
        layout.addLayout(row(f"機体 {machine}　192.168.20.{100+machine}:{port}", self.state,
                             None, "常時送信  50 Hz", self.operation), 0, 0, 1, 2)
        layout.addWidget(self.command_panel(), 1, 0, 2, 1)
        layout.addWidget(self.feedback_panel(), 1, 1)
        layout.addWidget(self.pad_panel(), 2, 1)
        self.hex_view = QLabel()
        self.hex_view.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.hex_view.setWordWrap(True)
        self.hex_view.setMinimumWidth(840)
        self.hex_view.setStyleSheet("background:white;padding:8px;border-radius:6px")
        layout.addWidget(self.hex_view, 3, 0, 1, 2)
        self.summary = QLabel()
        self.pause = QCheckBox("表示を一時停止")
        self.pause.toggled.connect(self.show_log)
        clear = QPushButton("クリア")
        clear.clicked.connect(self.clear_log)
        self.csv_status = QLabel("CSV 準備中")
        self.csv_status.setTextFormat(Qt.PlainText)
        self.csv_status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addLayout(row("送受信ログ", self.summary, None, self.csv_status, self.pause, clear), 4, 0, 1, 2)
        self.log = QPlainTextEdit()
        self.log.document().setMaximumBlockCount(150)
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(64)
        self.log.setMaximumHeight(116)
        layout.addWidget(self.log, 5, 0, 1, 2)
        sub_host, sub_port = subscribe_endpoint(machine)
        self.group.setTitle(f"フィードバック      購読 {sub_host}:{sub_port}")
        self.show_status({})
        self.tabs.currentChanged.connect(self.mode_changed)
        self.mode_changed()
        self.escape = QShortcut(QKeySequence("Esc"), self)
        self.escape.activated.connect(self.stop)
        self.device = None
        try:
            self.device = DualSense()
        except (ImportError, RuntimeError, OSError) as exc:
            self.write(f"DualSense 初期化失敗  {exc}")
        self.recorder = SessionLog(machine, log_dir)
        if tracker is not None:
            self.tracker = TrackerReceiver(recorder=self.recorder, **tracker)
            self.tracker.start()
            self.tracker_team.setCurrentText(tracker["team"])
            self.tracker_id.setValue(tracker["robot_id"])
        self.csv_state = None
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.poll)
        self.timer.start(20)
        self.resize(1280, 955)

    def field(self, key, low, high, value, decimals=0, unit=""):
        box = spin(low, high, value, decimals, unit)
        self.inputs[key] = box
        return box

    def slider(self, key, name, low, high, decimals, unit):
        scale = 10 ** decimals
        box = self.field(key, low, high, 0, decimals, unit)
        slider = QSlider(Qt.Horizontal)
        slider.setRange(low * scale, high * scale)
        slider.valueChanged.connect(lambda value: box.setValue(value / scale))
        box.valueChanged.connect(lambda value: slider.setValue(round(value * scale)))
        layout = QVBoxLayout()
        layout.addLayout(row(name, None, box))
        layout.addWidget(slider)
        return layout

    def command_panel(self):
        group = QGroupBox("上位指令")
        layout = QVBoxLayout(group)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)
        polar, wheels, manual = QWidget(), QWidget(), QWidget()
        self.tabs.addTab(polar, "3  極座標速度")
        self.tabs.addTab(wheels, "5  4輪速度・操舵角")
        self.tabs.addTab(manual, "6  入力確認")
        grid = QGridLayout(polar)
        self.pad = Pad(170)
        grid.addWidget(self.pad, 0, 0, 3, 1)
        self.polar_values = []
        for i, label in enumerate(("並進速度", "進行方向", "目標方位")):
            value = QLabel("—")
            value.setStyleSheet("font: bold 18px Consolas; color:#174572")
            self.polar_values.append(value)
            grid.addLayout(row(label, None, value), i, 1)
        grid.addWidget(QLabel("SW7 = 0～2　左で並進 ／ 右を半分以上倒して方位指定（上が0°、中立で保持）"), 3, 0, 1, 2)
        caution = QLabel("低速試験で回転数の振動を確認。接地走行は未検証です。")
        caution.setStyleSheet("color:#92400e;background:#fff4d6;padding:6px")
        grid.addWidget(caution, 4, 0, 1, 2)
        grid = QGridLayout(wheels)
        for i in range(4):
            grid.addLayout(self.slider(f"v{i}", f"G{i} 周速度", -5, 5, 3, " m/s"), i, 0)
            grid.addLayout(self.slider(f"a{i}", f"G{i} 操舵角", -1800, 1800, 1, "°"), i, 1)
        controls = QVBoxLayout(manual)
        self.vector = QLabel()
        controls.addWidget(QLabel("Mode 6 は PC 内の入力確認のみ。機体には停止指令を送信。"))
        controls.addWidget(self.vector)
        controls.addLayout(row("速度上限", self.field("max", .01, 5, 3, 2, " m/s"),
                               "外周速度", self.field("outer", .01, 5, 3, 2, " m/s")))
        controls.addWidget(QLabel("△  座標表示の切替　／　十字キー  単方向入力"))
        help_text = QLabel("L1  モード切替　／　Options  中立で押している間、操舵を校正\n"
                           "中立で R1 を押して操作。R1 解放・Esc で停止。")
        help_text.setWordWrap(True)
        layout.addWidget(help_text)
        self.common = QWidget()
        layout.addWidget(self.common)
        common = QVBoxLayout(self.common)
        reset = QPushButton("ゼロに戻す")
        reset.clicked.connect(self.zero)
        self.vision = QCheckBox("検出あり")
        # 固定の0°でMainの表示方位を補正しない。模擬観測は明示操作で有効にする。
        self.vision.setChecked(False)
        common.addLayout(row("Vision   X・Y・θ は 0 固定", self.vision, None, reset))
        common.addLayout(row("遅延", self.field("latency", 0, 65535, 18, 0, " ms"),
                             "経過", self.field("age", 0, 65535, 5, 0, " ms")))
        limits = QGridLayout()
        for i, (key, name, high, default) in enumerate([
                ("accel", "加速度 m/s²", 20, 5), ("limit", "速度 m/s", 5, 3),
                ("omega", "角速度上限 rad/s", 10, 2)]):
            limits.addWidget(QLabel(name), 0, i)
            limits.addWidget(self.field(key, .01 if key == "limit" else .1, high, default, 2), 1, i)
        common.addLayout(limits)
        self.agile = QCheckBox("極座標にMode5を使用")
        self.profile = QComboBox()
        self.profile.addItem("直接指定（A1）", None)
        for key, (_, label) in PROFILES.items():
            self.profile.addItem(label, key)
        self.agile.setChecked(True)
        common.addLayout(row(self.agile, "機動性", self.field("agility", 0, 1, 1.0, 2),
                             "方位優先度", self.field("yaw_priority", 0, 1, .6, 2)))
        common.addLayout(row("移動設定", self.profile, "切り返し距離",
                             self.field("corner_distance", .1, 65.53, 2.7, 2, " m")))
        self.profile.currentIndexChanged.connect(self.update_profile)
        self.agile.toggled.connect(self.update_profile)
        self.update_profile()
        self.kicker = QCheckBox("□  充電許可（R1 で 100 V、最長 15 秒）")
        self.kicker.setChecked(False)
        self.kicker.toggled.connect(self.kicker_changed)
        self.ball_controls = QLabel("○ 長押し  ドリブラー　／　× ストレート　／　△ チップ")
        layout.addWidget(self.kicker)
        layout.addWidget(self.ball_controls)
        self.stop_button = QPushButton("■  停止   Esc")
        self.stop_button.setObjectName("stop")
        self.stop_button.clicked.connect(self.stop)
        layout.addWidget(self.stop_button)
        return group

    def kicker_changed(self, checked):
        if self.intent.enabled and (not checked or self.intent.kick):
            self.stop()
        else:
            self.write("充電許可 ON ／ R1 操作中のみ" if checked else "充電許可 OFF")

    def update_profile(self):
        active = self.agile.isChecked()
        profile = self.profile.currentData()
        unlocked = not self.intent.enabled
        self.agile.setEnabled(unlocked)
        self.profile.setEnabled(active and unlocked)
        self.inputs["corner_distance"].setEnabled(active and unlocked and profile in CORNERS)
        self.inputs["agility"].setEnabled(active and not profile)
        tag = ("5 A2" if profile else "5 A1") if active else "3"
        self.tabs.setTabText(0, tag + "  極座標速度")

    def feedback_panel(self):
        self.group = QGroupBox()
        layout = QVBoxLayout(self.group)
        self.metrics = []
        for _ in range(4):
            label = QLabel("—")
            label.setStyleSheet("font: bold 20px 'Consolas'; color:#174572")
            self.metrics.append(label)
        grid = QGridLayout()
        for i, title in enumerate(("受信レート [Hz]", "往復時間 [ms]", "バッテリー [V]", "CRC エラー")):
            grid.addWidget(QLabel(title), 0, i)
            grid.addWidget(self.metrics[i], 1, i)
        layout.addLayout(grid)
        self.power = QLabel()
        self.steer_temps = QLabel()
        layout.addWidget(self.power)
        layout.addWidget(self.steer_temps)
        self.views = QTabWidget()
        layout.addWidget(self.views)
        self.plot = MotionPlot()
        self.views.addTab(self.plot, "走行グラフ  5秒")
        self.odom_plot = MotionPlot(ODOMETRY)
        self.odom_plot.setToolTip(
            "Radxaの帰還値。機体Xは前、Yは左。推定位置はVision基準、マウスは起動からの累積変位。"
            "矛盾度は各輪から求めた機体中心速度と4輪平均との差のRMS。"
        )
        self.views.addTab(self.odom_plot, "オドメトリ  5秒")
        self.views.addTab(self.tracker_panel(), "Tracker比較  5秒")
        panel = QWidget()
        self.views.addTab(panel, "車輪・センサー")
        sensors = QVBoxLayout(panel)
        self.table = QTableWidget(4, 6)
        self.table.setHorizontalHeaderLabels(["車輪", "回転 [rps]", "電流 [A]", "操舵角 [°]", "駆動 [°C]", "操舵 [°C]"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(26)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setFixedHeight(139)
        for i in range(4):
            for j in range(6):
                item = QTableWidgetItem(f"G{i}" if not j else "—")
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(i, j, item)
        sensors.addWidget(self.table)
        self.sensors = QLabel()
        self.sensors.setWordWrap(True)
        sensors.addWidget(self.sensors)
        panel = QWidget()
        self.views.addTab(panel, "制御診断")
        control = QVBoxLayout(panel)
        self.diagnostic = QTableWidget(4, 6)
        self.diagnostic.setHorizontalHeaderLabels(["軸", "目標 rpm", "目標 °", "FF mA", "PID mA", "可動範囲 °"])
        self.diagnostic.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.diagnostic.horizontalHeader().setSectionResizeMode(5, QHeaderView.ResizeToContents)
        self.diagnostic.verticalHeader().hide()
        self.diagnostic.setEditTriggers(QTableWidget.NoEditTriggers)
        for i in range(4):
            for j in range(6):
                item = QTableWidgetItem(f"G{i}" if not j else "—")
                item.setTextAlignment(Qt.AlignCenter)
                self.diagnostic.setItem(i, j, item)
        control.addWidget(self.diagnostic)
        self.ages = QLabel()
        control.addWidget(self.ages)
        self.detail = QLabel()
        layout.addWidget(self.detail)
        return self.group

    def tracker_panel(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        self.tracker_team = QComboBox()
        self.tracker_team.addItems(["blue", "yellow"])
        self.tracker_id = spin(0, 15, 0)
        self.tracker_delay = spin(-500, 500, 0, 0, " ms")
        for widget in (self.tracker_team, self.tracker_id, self.tracker_delay):
            widget.setToolTip("Trackerの受信時刻をずらして帰還と合わせる。正の値でTrackerを遅れとして扱う。")
        layout.addLayout(row("チーム", self.tracker_team, "ID", self.tracker_id,
                             "Tracker遅延補正", self.tracker_delay, None))
        self.tracker_plot = MotionPlot(TRACKER)
        self.tracker_plot.setToolTip(
            "Trackerの世界座標の速度を機体向きで機体座標へ回して比較。加速度は約50 ms間隔の速度差。"
            "上限は画面の加速度設定。Trackerが無い場合は線を描かない。")
        layout.addWidget(self.tracker_plot)
        self.tracker_state = QLabel("Tracker 未受信")
        self.tracker_metrics = QLabel("—")
        layout.addWidget(self.tracker_state)
        layout.addWidget(self.tracker_metrics)
        for widget in (self.tracker_team, self.tracker_id):
            signal = getattr(widget, "currentTextChanged", None) or widget.valueChanged
            signal.connect(self.tracker_selected)
        self.tracker_last = 0
        return panel

    def tracker_selected(self, *_):
        if self.tracker:
            self.tracker.select(self.tracker_team.currentText(), self.tracker_id.value())

    def update_tracker(self, data):
        """Trackerの有無に関わらず例外を出さず、比較グラフと指標を更新する。"""
        now = time.monotonic()
        if not self.tracker:
            self.tracker_state.setText("Tracker 無効")
            self.tracker_plot.set_samples(())
            return
        self.tracker_state.setText(self.tracker.status(now))
        rows = compare(data.get("samples", ()), data.get("clock", ()), self.tracker.history.snapshot(),
                       self.tracker_delay.value() / 1000, self.read("accel") if "accel" in self.inputs else math.nan)
        self.tracker_plot.set_samples(rows or ())
        if now - self.tracker_last < .25:
            return
        self.tracker_last = now
        m = metrics(rows)

        def show(key, digits, unit, scale=1):
            return "—" if m[key] is None else f"{m[key]*scale:.{digits}f} {unit}"
        ratio = "—" if m["accel_ratio"] is None else f"{m['accel_ratio']*100:.0f} %"
        self.tracker_metrics.setText(
            f"追従誤差 RMS  {show('tracking_rms', 2, 'm/s')}　　遅れ  {show('lag_ms', 0, 'ms')}　　"
            f"最大加速度  {show('peak_accel', 2, 'm/s²')}（上限比 {ratio}）　　"
            f"Tracker−Main速度 RMS  {show('odom_rms', 2, 'm/s')}")

    def pad_panel(self):
        panel = QGroupBox("コントローラー入力")
        layout = QVBoxLayout(panel)
        self.device_label = QLabel()
        layout.addWidget(self.device_label)
        self.sticks = [Pad(52), Pad(52)]
        self.axes = [QLabel(), QLabel()]
        triggers = QVBoxLayout()
        self.triggers = [QProgressBar(), QProgressBar()]
        for i, trigger in enumerate(self.triggers):
            triggers.addLayout(row(("L2", "R2")[i], trigger))
        line = row(self.sticks[0], self.axes[0], self.sticks[1], self.axes[1])
        line.addLayout(triggers)
        layout.addLayout(line)
        self.keys = [QLabel(name) for name in ["×", "○", "□", "△", "Create", "PS", "Options", "L3", "R3", "L1", "R1", "↑", "↓", "←", "→"]]
        for key in self.keys:
            key.setAlignment(Qt.AlignCenter)
        layout.addLayout(row(*self.keys))
        return panel

    def read(self, key):
        return self.inputs[key].value()

    @property
    def mode(self):
        return (3, 5, 6)[self.tabs.currentIndex()]

    def zero(self):
        self.stop()
        for i in range(4):
            self.inputs[f"v{i}"].setValue(0)
            self.inputs[f"a{i}"].setValue(0)

    def vector_values(self):
        speed = min(self.read("max"), self.read("outer"))
        return self.intent.vx * speed, self.intent.vy * speed, math.degrees(self.intent.heading)

    def command(self):
        if self.calibrating:
            return neutral_command(calibrate=True)
        if self.mode == 6 or not self.fresh or not self.isActiveWindow():
            return neutral_command()
        data = neutral_command()
        data[23] = self.mode
        data[22] = int(self.vision.isChecked()) | (0 if self.intent.enabled else 8)
        for i, name in enumerate(("accel", "limit", "omega")):
            data[12+2*i:14+2*i] = encode_two_byte(self.read(name), 32.767)
        struct.pack_into(">HH", data, 18, self.read("latency"), self.read("age"))
        if self.mode == 3:
            data[22] |= 1 << PAD_POLAR_BIT
            if self.intent.enabled:
                data[11] = 20 if self.intent.dribble else 0
                if self.kicker.isChecked():
                    data[50:54] = b"KCK1"
                    if self.intent.kick:
                        data[10] = 20
                        if self.intent.kick == 2:
                            data[22] |= 2
            speed, direction = self.polar()
            data[8:10] = encode_two_byte(self.intent.heading, math.pi)
            struct.pack_into(">H", data, 24, 32767+round(speed*1000))
            data[26:28] = encode_two_byte(direction, 32.767)
            if self.agile.isChecked():
                data[23] = 5
                data[28:32] = b"A1" + bytes(round(255*self.read(k)) for k in ("agility", "yaw_priority"))
                struct.pack_into(">4HBH", data, 32, *([32767]*4), 1, 150)
                data[43] = 20
                profile = self.profile.currentData()
                if profile:
                    manual = profile in CORNERS
                    encode_motion(data, profile, self.read("corner_distance") if manual else None,
                                  manual=manual)
        else:
            for i in range(4):
                velocity = self.read(f"v{i}") if self.intent.enabled else 0
                angle = self.read(f"a{i}") if self.intent.enabled else 0
                struct.pack_into(">H", data, 24+4*i, 32767+round(velocity*1000))
                data[26+4*i:28+4*i] = encode_two_byte(angle, 1800)
        return data

    def polar(self):
        x, y = self.intent.vx, self.intent.vy
        return min(1, math.hypot(x, y))*self.read("limit"), math.atan2(y, x) if x or y else 0

    def show_hex(self, packet, sent=False):
        if self.last_packet == (packet, sent):
            return
        self.last_packet = (packet, sent)
        common = [(0,"番号 / ヘッダ / 番号"), (3,"Vision X・Y・θ"), (9,"目標方位"),
                  (11,"補機"), (13,"制限"), (19,"遅延 / 経過"), (23,"フラグ / モード")]
        args = {3: [(25,"速度 / 方向"), (29,"予約"), (33,"目標 / 終端速度"), (39,"予約")],
                5: [(25+4*i, f"G{i} 速度 / 操舵") for i in range(4)] + [(41,"予約")],
                6: [(25,"vx / vy / ω"), (31,"座標 / 予約"), (33,"目標"), (39,"上限 / 加速 / FF"), (44,"予約")]}
        if packet[24] == 5 and packet[23] & (1 << PAD_POLAR_BIT):
            args[5] = [(25,"要求速度 / 方向"), (29,"形式 / 機動性 / 方位優先度"),
                       (33,"候補角"), (41,"方式 / 反転 / 先読み / 巻き戻し"),
                       (46,"移動設定 / 距離 / 手動"), (50,"予約")]
        caption = "送信済み" if sent else "プレビュー"
        if packet[23] & (1 << PAD_POLAR_BIT):
            args[packet[24]] += [(51, "充電許可"), (55, "予約")]
        if packet[24] == 6:
            caption = "手動入力・PC 内のみ"
        html = f"<b>送信パケット　HEX　65 B　{caption}　#{packet[0]}</b>"
        for groups, end in ((common, 25), (args[packet[24]], 65)):
            cells = []
            for (start, name), (finish, _) in zip(groups, groups[1:] + [(end, "")]):
                text = packet[start:finish].hex(" ").upper()
                color = "#8092a4" if name=="予約" else "#17283c"
                cells.append(f'<td><small style="color:#63778c">{name}　{start}–{finish-1}</small>'
                             f'<br><code style="color:{color}">{text}</code></td>')
            html += '<table width="100%" cellspacing="3"><tr>' + "".join(cells) + "</tr></table>"
        self.hex_view.setText(html)

    def write(self, message):
        self.lines.append(f"{time.strftime('%H:%M:%S')}    {message}")
        if not self.pause.isChecked():
            self.log.appendPlainText(self.lines[-1])

    def show_log(self):
        if not self.pause.isChecked():
            self.log.setPlainText("\n".join(self.lines))
            self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())

    def clear_log(self):
        self.lines.clear()
        self.log.clear()

    def login(self):
        self.relay_password = self.password.text()
        self.password.clear()
        self.ssh_box.hide()
        self.retry_at = 0

    def connect_link(self):
        self.retry_at = time.monotonic() + 2
        try:
            self.link = Link(self.machine, self.port, self.interface, self.recorder)
        except (ValueError, OSError) as exc:
            self.write(f"自動接続待ち  {exc}")
            return
        self.link.relay_password = self.relay_password
        sub_host, sub_port = subscribe_endpoint(self.machine)
        route = (f"Radxa中継 → UDP {self.link.rx.getsockname()[1]}" if self.link.use_relay
                 else f"購読 {sub_host}:{sub_port} → UDP {self.link.rx.getsockname()[1]}")
        self.group.setTitle(f"フィードバック      {route}")
        self.worker = threading.Thread(target=self.link.run, daemon=True)
        self.worker.start()
        self.link.request("start", neutral_command(), 50)
        self.state.setText("feedback 待ち")
        self.write(f"PC {self.link.ip} → {self.link.target[0]}:{self.port}　50 Hz")

    def disconnect_link(self):
        self.stop()
        if self.link:
            self.link.closed.set()
            self.worker.join()
            self.link = self.worker = None
        self.last_tx = self.counter = 0
        self.show_status({})
        self.plot.set_samples(())
        self.odom_plot.set_samples(())

    def mode_changed(self):
        self.stop()
        self.kicker.setVisible(self.mode == 3)
        self.ball_controls.setVisible(self.mode == 3)
        self.common.setVisible(self.mode != 6)
        self.write(f"MODE  {self.tabs.tabText(self.tabs.currentIndex())}")

    def stop(self):
        if self.link:
            self.link.request("update", neutral_command(), 50)
        self.controller.reset()
        self.calibrating = False
        self.intent = Intent()
        self.kicker.setChecked(False)
        self.operation.setText("停止中")

    def show_diagnostics(self, data):
        diag, bounds = data.get("diag"), data.get("bounds")
        fields = diagnostic_fields(diag) if diag else [None]*22
        for i in range(4):
            limits = "—"
            if bounds and bounds[6] & (1 << i):
                lo, hi = struct.unpack_from("<hh", bounds, 8+4*i)
                if -32768 < lo < hi:
                    limits = f"{math.degrees(lo/1000):.1f} ～ {math.degrees(hi/1000):.1f}"
            for j, value in enumerate((display(fields[18+i], 0), display(fields[2+i]),
                                       display(fields[6+i], 0), display(fields[10+i], 0), limits), 1):
                self.diagnostic.item(i, j).setText(value)
        ages = ["—" if v in (None, 65535) else str(v) for v in fields[14:18]]
        self.ages.setText(f"診断周期  {diag[4] if diag else '—'}　　FF倍率  {display(fields[0], 2)}　加速度採用率  {display(fields[1], 2)}\n"
                          f"受信経過 [ms]　　 ID 0 ／ ID 1\n"
                          f"校正通知　　　　 {ages[0]} ／ {ages[1]}\n"
                          f"高速操舵帰還　　 {ages[2]} ／ {ages[3]}")

    def show_status(self, data):
        fb = data.get("feedback")
        ready = bool(fb) and fb["machine_type"] == "4ws"
        if ready != self.fresh:
            self.write("RX    4WS 受信開始" if ready else "RX    4WS 受信終了")
            if not ready:
                self.stop()
        self.fresh = ready
        if fb or not self.link or self.link.use_relay:
            self.waiting_since = None
        elif self.waiting_since is None:
            self.waiting_since = time.monotonic()
        self.state.setToolTip("")
        if fb:
            drive = data.get("drive") or "状態不明"
            self.state.setText(f"4WS 受信中 ／ Main {drive}" if fb["machine_type"] == "4ws" else "Orion 受信中・操作不可")
        else:
            late = self.waiting_since is not None and time.monotonic() - self.waiting_since >= 3
            if late:
                self.state.setText("購読帰還待ち ／ 接続を確認")
                self.state.setToolTip(
                    f"PC {self.link.ip} で有効な帰還がありません。機体の給電と接続先を確認してください。"
                    "機体用Wi-Fiと、Radxaの帰還サービスがUDP 12360で購読を受け付けているか確認してください。"
                )
            else:
                self.state.setText("feedback 待ち" if self.link else "自動接続待ち")
        for label, text in zip(self.metrics, (data.get("hz","—"), display(data.get("rtt")),
                                             display(fb["battery"] if fb else None, 2), data.get("errors","—"))):
            label.setText(str(text))
        self.plot.set_samples(data.get("samples", ()))
        self.odom_plot.set_samples(data.get("odometry", ()))
        self.update_tracker(data)
        self.show_diagnostics(data)
        self.table.horizontalHeaderItem(2).setText("|指令| [A]" if ready else "電流 [A]")
        for i in range(4):
            for j, digits in enumerate((2,1,1,0,0)):
                value = fb["wheels"][i][j] if fb else None
                if ready and j == 1:
                    value = fb["amps"][i]
                self.table.item(i,j+1).setText(display(value, digits))
        if fb:
            fet, c0, c1 = (display(v, 0) for v in fb["temperatures"])
            self.power.setText(f"昇圧コンデンサー  {display(fb['capacitor'])} V　　FET  {fet} °C　　コイル 0 / 1  {c0} / {c1} °C")
            self.steer_temps.setText("ステア [°C]　" + "　　".join(
                f"G{i}  {display(w[4], 0)}" for i, w in enumerate(fb["wheels"])))
            tx, ty = fb["target"]
            self.sensors.setText(
                f"IMU方位  {display(fb['yaw'])} °　　相対方位  {display(fb['relative'])} °\n"
                f"制限後目標 [m/s]　X  {display(tx, 2)}　Y  {display(ty, 2)}\n"
                f"ボール検出  {fb['ball']}　マウス品質  {display(fb['quality'], 0)}　車輪矛盾度  {display(fb.get('residual'), 3)} m/s\n"
                f"電源異常コード  {fb['fault']}　　異常値  {display(fb['fault_value'])}\n"
                + ("駆動電流は指令の絶対値です。駆動モーター温度は未取得です。" if ready else ""))
        else:
            for label in (self.power, self.steer_temps, self.sensors):
                label.setText("—")
        axes = sum(wheel[2] is not None for wheel in fb["wheels"]) if fb else 0
        self.detail.setText(f"操舵角有効 {axes}/4　Fault {fb['fault']}　TX cycle {fb['cycle']}　PC {data['ip']}" if fb else "—")
        self.summary.setText(f"TX {data.get('tx',0)}　Echo #{fb['echo'] if fb else '—'}　RX {data.get('rx',0)}")
        if data.get("packet") and data["tx"] != self.last_tx:
            packet = data["packet"]
            self.counter = packet[0]
            self.last_tx = data["tx"]
            self.show_hex(packet, True)
            now = time.monotonic()
            if now - self.last_log >= .5 or not data["streaming"]:
                self.last_log = now
                self.write(f"TX #{self.counter}  mode {packet[24]}  {'STOP' if packet[23]&8 else ''}"
                           f"    RX #{fb['echo'] if fb else '—'}    往復 {display(data['rtt'])} ms")

    def poll_pad(self, now):
        sample = self.device.poll() if self.device else None
        dt = now - self.last_poll
        if bool(sample) != bool(self.sample) or dt >= .15:
            self.stop()
        self.last_poll = now
        if sample != self.sample or self.sample is None and not self.device_label.text():
            self.device_label.setText(self.device.name if sample else "未接続")
            for i, stick in enumerate(self.sticks):
                x, y = (0, 0)
                if sample:
                    x, y = ((sample.left_x, sample.left_y), (sample.right_x, sample.right_y))[i]
                stick.set_axes(x/32768, y/32768)
                self.axes[i].setText(f"{'左' if i==0 else '右'}  前 {-y/32768:+.2f}\n     左 {-x/32768:+.2f}")
                self.triggers[i].setValue(round(sample.triggers[i]*100/32767) if sample else 0)
            for i, label in enumerate(self.keys):
                pressed = sample and i < len(sample.buttons) and sample.buttons[i]
                label.setStyleSheet("background:#205cd6;color:white;padding:3px" if pressed else
                                    "background:#edf2f7;color:#536a85;padding:3px")
        focused = self.isActiveWindow()
        if focused and sample and self.sample and sample.l1 and not self.sample.l1:
            self.tabs.setCurrentIndex((self.tabs.currentIndex()+1) % self.tabs.count())
        square_edge = sample and self.sample and sample.square and not self.sample.square
        self.sample = sample
        ready = focused and self.fresh and self.link is not None
        self.intent = self.controller.update(sample, can_drive=ready or (focused and self.mode == 6),
                                             can_calibrate=ready, now=now)
        self.update_profile()
        if not ready or not sample:
            self.kicker.setChecked(False)
        elif self.mode == 3 and square_edge and not sample.options and not sample.l1:
            if self.kicker.isChecked() or not (sample.cross or sample.triangle):
                self.kicker.toggle()
        if self.calibrating != self.intent.calibrate:
            self.calibrating = self.intent.calibrate
            self.write("PAD    操舵校正要求を送信中" if self.calibrating else "PAD    操舵校正要求を解除")
        if self.mode == 6 and focused and self.intent.toggle_frame:
            self.world = not self.world
        speed, direction = self.polar()
        for label, value in zip(self.polar_values, (f"{speed:.3f} m/s", f"{math.degrees(direction):+.1f}°",
                                                    f"{math.degrees(self.intent.heading):+.1f}°")):
            label.setText(value)
        self.pad.set_axes(-self.intent.vy, -self.intent.vx)
        x, y, heading = self.vector_values()
        self.vector.setText(f"{'world' if self.world else 'body'}　vx {x:+.3f}　vy {y:+.3f} m/s　目標方位 {heading:+.1f}°")
        actions = []
        if self.mode == 3 and self.intent.enabled:
            if self.intent.dribble:
                actions.append("○ 回転要求")
            if self.kicker.isChecked():
                actions.append(("充電許可", "× ストレート要求", "△ チップ要求")[self.intent.kick])
        self.operation.setText("操舵校正要求中 ／ Options 解放で解除" if self.calibrating else
                               "停止 ／ DualSense 未接続" if not sample else
                               "停止 ／ 入力確認" if self.mode == 6 else
                               "停止 ／ feedback 待ち" if not self.fresh else
                               " ／ ".join(actions) if actions else
                               "指令送信中 ／ R1 解放で停止" if self.intent.enabled else "停止 ／ 中立から R1")

    def poll(self):
        now = time.monotonic()
        log = self.recorder
        state = (log.ready, log.error, log.dropped)
        if self.csv_state != state:
            self.csv_state = state
            self.csv_status.setToolTip(log.error or str(log.path))
            if log.error or log.dropped:
                self.csv_status.setStyleSheet("color:#b42318")
            if log.error:
                self.csv_status.setText("CSV 保存失敗")
                self.write(f"CSV 保存失敗  {log.error}")
            elif log.ready:
                warning = f"  欠落 {log.dropped}件" if log.dropped else ""
                self.csv_status.setText(f"CSV 保存中  {log.path.name}{warning}")
                if not log.dropped:
                    self.write(f"CSV  {log.path}")
        if self.link and not self.fresh and now >= self.retry_at and self.interface == "auto":
            # Wi-Fi接続後の経路から共通帰還を購読し、診断グループに参加する。
            from host.lib.feedback.receiver import resolve_feedback_interface_ip
            self.retry_at = now + 2
            if resolve_feedback_interface_ip(self.machine) != self.link.ip:
                self.disconnect_link()
                self.retry_at = now
        if not self.link and now >= self.retry_at:
            self.connect_link()
        while self.link:
            try:
                kind, value = self.link.events.get_nowait()
            except Empty:
                break
            if kind == "status":
                self.show_status(value)
            else:
                self.write(value)
                if kind in ("error", "auth"):
                    self.disconnect_link()
                    if kind == "auth":
                        self.retry_at = float("inf")
                        self.relay_password = None
                        self.ssh_box.show()
                        self.password.setFocus()
                else:
                    self.stop()
                    self.link.request("start", neutral_command(), 50)
        self.poll_pad(now)
        if self.link:
            self.link.request("update", self.command(), 50,
                              context=(self.mode, self.isActiveWindow(), self.sample))
        else:
            self.show_hex(build_packet(neutral_command()))

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == event.Type.ActivationChange and not self.isActiveWindow():
            self.stop()

    def closeEvent(self, event):
        self.timer.stop()
        self.disconnect_link()
        if self.tracker:
            self.tracker.close()
        self.recorder.close()
        if self.device:
            self.device.close()
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--machine-no", type=int, choices=range(11), default=0)
    parser.add_argument("--interface-ip", default="auto")
    parser.add_argument("--udp-port", type=int, default=12345)
    parser.add_argument("--no-tracker", action="store_true", help="SSL Trackerを受信しない")
    parser.add_argument("--tracker-group", default=DEFAULT_GROUP)
    parser.add_argument("--tracker-port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--tracker-interface-ip", default="0.0.0.0")
    parser.add_argument("--tracker-team", choices=("blue", "yellow"), default="blue")
    parser.add_argument("--tracker-id", type=int, help="対象ロボットID（既定は機体ID）")
    parser.add_argument("--log-dir", help="CSV保存先の親フォルダー（既定 runtime/main_network_gui）")
    args = parser.parse_args()
    if not 1 <= args.udp_port <= 65535:
        parser.error("UDP ポートは1～65535で指定してください")
    app = QApplication(sys.argv[:1])
    tracker = None if args.no_tracker else dict(
        group=args.tracker_group, port=args.tracker_port, interface_ip=args.tracker_interface_ip,
        team=args.tracker_team,
        robot_id=args.machine_no if args.tracker_id is None else args.tracker_id)
    window = Console(args.machine_no, args.interface_ip, args.udp_port, args.log_dir, tracker)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
