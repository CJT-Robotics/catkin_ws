from python_qt_binding.QtCore import QRect
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import QWidget


class EffortBar(QWidget):
    """A centered bar where zero is the middle and effort fills left/right."""

    def __init__(self, max_effort=1.0, parent=None):
        super(EffortBar, self).__init__(parent)
        self._effort = 0.0
        self._max_effort = max(1e-6, abs(float(max_effort)))
        self.setMinimumHeight(22)
        self.setMinimumWidth(220)

    def set_max_effort(self, value):
        self._max_effort = max(1e-6, abs(float(value)))
        self.update()

    def set_effort(self, value):
        self._effort = float(value)
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, False)

        rect = self.rect().adjusted(0, 2, -1, -3)
        center_x = rect.x() + rect.width() // 2
        effort_ratio = max(-1.0, min(1.0, self._effort / self._max_effort))

        # Background and border.
        painter.fillRect(rect, QColor(38, 40, 44))
        painter.setPen(QPen(QColor(85, 90, 96), 1))
        painter.drawRect(rect)

        # Zero line in the middle.
        painter.setPen(QPen(QColor(190, 190, 190), 1))
        painter.drawLine(center_x, rect.top(), center_x, rect.bottom())

        if effort_ratio != 0.0:
            half_width = rect.width() / 2.0
            fill_width = int(abs(effort_ratio) * half_width)
            if effort_ratio > 0.0:
                fill_rect = QRect(center_x, rect.top() + 1, fill_width, max(1, rect.height() - 1))
                color = QColor(66, 176, 96)
            else:
                left = center_x - fill_width
                fill_rect = QRect(left, rect.top() + 1, fill_width, max(1, rect.height() - 1))
                color = QColor(214, 92, 92)
            painter.fillRect(fill_rect, color)

        # End tick marks for readability of max negative / max positive.
        painter.setPen(QPen(QColor(130, 130, 130), 1))
        painter.drawLine(rect.left(), rect.bottom() + 1, rect.left(), rect.bottom() - 4)
        painter.drawLine(rect.right(), rect.bottom() + 1, rect.right(), rect.bottom() - 4)

        painter.end()