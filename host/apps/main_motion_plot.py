"""Mainの帰還を共通の時間軸に描き、欠測した系列だけ線を切る。"""

import math

from PySide6.QtCore import QRect, Qt
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QWidget

from host.lib.main_motion import PERIOD

COLORS = ("#0968bd", "#d16a09", "#00856c", "#9050be")
WHEELS = ("G0", "G1", "G2", "G3")
PANELS = (
    ("速度 [m/s]", ("推定", "目標", "X", "Y"), 0.25),
    ("加速度 [m/s²]", ("推定", "X", "Y"), 1),
    ("実舵角 [°]", WHEELS, 10),
    ("回転数 [rps]", WHEELS, 1),
)


ODOMETRY = (
    ("速度 [m/s]", ("機体X", "機体Y", "世界X", "世界Y"), 0.25),
    ("角速度 [rad/s]", ("反時計回り＋",), 0.5),
    ("推定位置 [m]", ("世界X", "世界Y"), 0.1),
    ("マウス [m]", ("累積X", "累積Y"), 0.1),
    ("矛盾度 [m/s]", ("4輪 RMS",), 0.1),
)

TRACKER = (
    ("速度 [m/s]", ("Tracker", "Main推定", "指令"), 0.25),
    ("加速度 [m/s²]", ("Tracker", "Main推定", "指令上限"), 1),
    ("機体速度 [m/s]", ("Tracker X", "Main X", "Tracker Y", "Main Y"), 0.25),
)


class MotionPlot(QWidget):
    def __init__(self, panels=PANELS):
        super().__init__()
        self.panels = panels
        self.setMinimumSize(520, max(340, 66 * len(panels) + 20))
        self.samples = ()
        self.setToolTip(
            "Xは前、Yは左が正。速度・加速度は4輪から推定。実舵角は時計回りが正。"
        )

    def set_samples(self, samples):
        self.samples = samples
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#ffffff"))
        font = painter.font()
        font.setPixelSize(12)
        painter.setFont(font)
        height = (self.height() - 20) // len(self.panels)
        width = self.width() - 64
        latest = self.samples[-1][0] if self.samples else 0
        for index, (title, labels, floor) in enumerate(self.panels, 1):
            y = (index - 1) * height
            rect = QRect(48, y + 21, width, height - 26)
            painter.setPen(QColor("#223b52"))
            painter.drawText(0, y + 14, title)
            painter.fillRect(rect, QColor("#f4f8fc"))
            painter.setPen(QColor("#d8e3ed"))
            for sec in range(6):
                x = rect.right() - round((width - 1) * sec / 5)
                painter.drawLine(x, rect.top(), x, rect.bottom())
            painter.drawLine(
                rect.left(), rect.center().y(), rect.right(), rect.center().y()
            )
            peak = max(
                (
                    abs(v)
                    for row in self.samples
                    for v in row[index]
                    if math.isfinite(v)
                ),
                default=None,
            )
            limit = max(floor, (peak or 0) * 1.08)
            painter.setPen(QColor("#60758b"))
            painter.drawText(0, rect.top() + 10, f"{limit:.1f}")
            painter.drawText(0, rect.bottom(), f"−{limit:.1f}")
            if peak is None:
                painter.drawText(rect, Qt.AlignCenter, "有効な帰還を待っています")
            for i, label in enumerate(labels):
                color = QColor(COLORS[i + 1 if self.panels is PANELS and index == 2 and i else i])
                value = self.samples[-1][index][i] if self.samples else math.nan
                caption = f"{value:.2f}" if math.isfinite(value) else "—"
                painter.setPen(color)
                painter.drawText(
                    112 + i * ((self.width() - 112) // len(labels)),
                    y + 14,
                    f"{label}  {caption}",
                )
                path = QPainterPath()
                last = None
                for row in self.samples:
                    tick, v = row[0], row[index][i]
                    if not math.isfinite(v):
                        continue
                    x = rect.right() - (latest - tick) * PERIOD * (width - 1) / 5
                    if x < rect.left():
                        continue
                    py = rect.center().y() - v * (rect.height() - 1) / 2 / limit
                    if last == tick - 1:
                        path.lineTo(x, py)
                    else:
                        path.moveTo(x, py)
                    last = tick
                painter.setPen(QPen(color, 1.6))
                painter.drawPath(path)
        painter.setPen(QColor("#60758b"))
        for sec in range(6):
            x = 48 + round((width - 1) * (5 - sec) / 5)
            painter.drawText(x - 13, self.height() - 4, f"−{sec} s" if sec else "現在")
        painter.end()
