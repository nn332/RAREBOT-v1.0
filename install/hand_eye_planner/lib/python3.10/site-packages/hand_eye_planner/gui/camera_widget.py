"""相机画面控件：4 点角点、A/B 点拾取、可达区域蒙版叠加。"""
from dataclasses import dataclass, field

import cv2
import numpy as np
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QLabel, QSizePolicy


@dataclass
class ReachOverlay:
    """可达区域可视化数据。"""
    mask_bgr: np.ndarray | None = None
    boundary_px: list | None = field(default_factory=list)


class CameraWidget(QLabel):
    points_changed = pyqtSignal(list)
    point_a_changed = pyqtSignal(object)
    point_b_changed = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(640, 360)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setStyleSheet('background:#000;')

        self.points = []           # 4 角点像素坐标
        self.point_a = None
        self.point_b = None
        self.mode = 'corners'      # corners | point_a | point_b
        self.frame = None

        self._scale = 1.0
        self._offset = (0, 0)
        self._overlay = ReachOverlay()
        self._b_color = (255, 0, 128)  # B 点默认颜色，可被可达性评估改

    # -------------------------------------------------- 外部叠加接口
    def set_reach_overlay(self, mask_bgr=None, boundary_px=None):
        self._overlay = ReachOverlay(mask_bgr=mask_bgr,
                                     boundary_px=boundary_px)
        self._render()

    def clear_reach_overlay(self):
        self._overlay = ReachOverlay()
        self._render()

    def set_b_color(self, bgr):
        """可达性评估后改 B 点颜色（绿/黄/红）。"""
        self._b_color = tuple(bgr)
        self._render()

    # -------------------------------------------------- 帧更新
    def update_frame(self, frame_bgr):
        self.frame = frame_bgr
        self._render()

    # -------------------------------------------------- 渲染
    def _render(self):
        if self.frame is None:
            return
        h, w = self.frame.shape[:2]
        disp = self.frame.copy()

        # 半透明叠加可达蒙版
        mask = self._overlay.mask_bgr
        if mask is not None and mask.shape[:2] == disp.shape[:2]:
            disp = cv2.addWeighted(disp, 0.6, mask, 0.4, 0)

        for i, (x, y) in enumerate(self.points):
            cv2.circle(disp, (int(x), int(y)), 6, (0, 0, 255), -1)
            cv2.putText(disp, str(i + 1), (int(x) + 10, int(y) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        if len(self.points) == 4:
            cv2.polylines(disp, [np.array(self.points, np.int32)],
                          True, (0, 255, 0), 2)

        if self.point_a is not None:
            x, y = self.point_a
            cv2.circle(disp, (int(x), int(y)), 10, (0, 128, 255), -1)
            cv2.putText(disp, 'A', (int(x) + 14, int(y) - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 128, 255), 2)

        if self.point_b is not None:
            x, y = self.point_b
            cv2.circle(disp, (int(x), int(y)), 10, self._b_color, -1)
            cv2.putText(disp, 'B', (int(x) + 14, int(y) - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, self._b_color, 2)

        if self.mode == 'corners':
            text, color = 'CLICK 4 CORNERS', (0, 255, 0)
        elif self.mode == 'point_a':
            text, color = 'CLICK POINT A', (0, 128, 255)
        elif self.mode == 'point_b':
            text, color = 'CLICK POINT B', (255, 0, 128)
        else:
            text, color = '', (0, 255, 0)
        if text:
            cv2.putText(disp, text, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        lw, lh = self.width(), self.height()
        sc = min(lw / w, lh / h)
        nw, nh = int(w * sc), int(h * sc)
        resized = cv2.resize(disp, (nw, nh))
        rgb = np.ascontiguousarray(cv2.cvtColor(resized, cv2.COLOR_BGR2RGB))
        qi = QImage(rgb.data, nw, nh, 3 * nw, QImage.Format_RGB888).copy()
        self.setPixmap(QPixmap.fromImage(qi))
        self._scale = sc
        self._offset = ((lw - nw) // 2, (lh - nh) // 2)

    # -------------------------------------------------- 鼠标
    def mousePressEvent(self, e):
        if self.frame is None or e.button() != Qt.LeftButton:
            return
        ox = (e.pos().x() - self._offset[0]) / self._scale
        oy = (e.pos().y() - self._offset[1]) / self._scale
        h, w = self.frame.shape[:2]
        if not (0 <= ox < w and 0 <= oy < h):
            return

        if self.mode == 'corners':
            if len(self.points) < 4:
                self.points.append((ox, oy))
            else:
                self.points = [(ox, oy)]
            self._render()
            self.points_changed.emit(self.points)
        elif self.mode == 'point_a':
            self.point_a = (ox, oy)
            self._render()
            self.point_a_changed.emit(self.point_a)
            self.mode = 'corners'
        elif self.mode == 'point_b':
            self.point_b = (ox, oy)
            self._render()
            self.point_b_changed.emit(self.point_b)
            self.mode = 'corners'

    def clear_all(self):
        self.points = []
        self.point_a = None
        self.point_b = None
        self.mode = 'corners'
        self._overlay = ReachOverlay()
        self._b_color = (255, 0, 128)
        self._render()
        self.points_changed.emit(self.points)
        self.point_a_changed.emit(None)
        self.point_b_changed.emit(None)
