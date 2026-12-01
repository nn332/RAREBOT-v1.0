"""GUI 面板：只负责控件布局 + 信号发射，不碰 bridge / ROS / 算法。"""
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QLineEdit, QPushButton, QTextEdit, QVBoxLayout, QWidget,
)


class PointSelectPanel(QWidget):
    pick_4_clicked = pyqtSignal()
    pick_a_clicked = pyqtSignal()
    pick_b_clicked = pyqtSignal()
    clear_clicked = pyqtSignal()
    reach_clicked = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)

        self.btn_pick4 = QPushButton('🎯 点 4 角点')
        self.btn_a = QPushButton('🟠 点 A')
        self.btn_a.setStyleSheet('background:#fff0e0; font-weight:bold;')
        self.btn_b = QPushButton('🟣 点 B')
        self.btn_b.setStyleSheet('background:#ffe0f0; font-weight:bold;')
        self.btn_clear = QPushButton('清空')
        self.btn_reach = QPushButton('🔲 生成可达区域')
        self.btn_reach.setStyleSheet('background:#cfc; font-weight:bold;')

        btn_row = QHBoxLayout()
        btn_row.addWidget(self.btn_pick4)
        btn_row.addWidget(self.btn_a)
        btn_row.addWidget(self.btn_b)
        btn_row.addWidget(self.btn_clear)
        btn_row.addWidget(self.btn_reach)
        btn_row.addStretch()

        self.pts_display = QTextEdit()
        self.pts_display.setReadOnly(True)
        self.pts_display.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#111; color:#ddd;')
        self.pts_display.setMaximumHeight(180)
        self.pts_display.setPlainText('点 4 角点 → A → B')

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(btn_row)
        layout.addWidget(self.pts_display)

        self.btn_pick4.clicked.connect(self.pick_4_clicked)
        self.btn_a.clicked.connect(self.pick_a_clicked)
        self.btn_b.clicked.connect(self.pick_b_clicked)
        self.btn_clear.clicked.connect(self.clear_clicked)
        self.btn_reach.clicked.connect(self.reach_clicked)

    def set_display(self, text: str):
        self.pts_display.setPlainText(text)


class HandEyePanel(QGroupBox):
    def __init__(self, params, parent=None):
        super().__init__('手眼参数（JSON）', parent)
        grid = QGridLayout()
        keys = ['x', 'y', 'z', 'pitch', 'yaw', 'roll']
        for i, k in enumerate(keys):
            row = i // 2
            col = (i % 2) * 2
            grid.addWidget(QLabel(k), row, col)
            lb = QLabel(f'{params[k]:.2f}')
            lb.setStyleSheet('font-family:monospace;')
            grid.addWidget(lb, row, col + 1)
        self.setLayout(grid)


class ImuPanel(QGroupBox):
    sample_clicked = pyqtSignal()
    confirm_clicked = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__('IMU 零位（可选，仅诊断）', parent)

        self.imu_status = QLabel('未标定（可选，只影响 j2_phys 诊断记录）')
        self.imu_status.setStyleSheet('font-size:9pt; color:#c00;')

        self.imu_readout = QLabel('imu=---  std=---')
        self.imu_readout.setStyleSheet(
            'font-family:monospace; font-size:9pt;')

        self.phys_j2_edit = QLineEdit('0.000')
        self.phys_j2_edit.setMaximumWidth(80)
        self.phys_j2_edit.setStyleSheet('font-family:monospace;')

        self.btn_sample = QPushButton('📡 采样')
        self.btn_confirm = QPushButton('✅ 确认')
        self.btn_confirm.setEnabled(False)

        row = QHBoxLayout()
        row.addWidget(QLabel('物理 j2:'))
        row.addWidget(self.phys_j2_edit)
        row.addWidget(QLabel('°'))
        row.addWidget(self.btn_sample)
        row.addWidget(self.btn_confirm)
        row.addStretch()

        layout = QVBoxLayout()
        layout.addWidget(self.imu_status)
        layout.addWidget(self.imu_readout)
        layout.addLayout(row)
        self.setLayout(layout)

        self.btn_sample.clicked.connect(self.sample_clicked)
        self.btn_confirm.clicked.connect(self.confirm_clicked)

    def set_sampled(self, imu_avg, imu_std, j2):
        self.imu_readout.setText(
            f'imu={imu_avg:+.3f}  std={imu_std:.4f}  j2_enc={j2:+.2f}')
        self.phys_j2_edit.setText(f'{j2:.3f}')
        self.btn_confirm.setEnabled(True)

    def set_confirmed(self, imu_zero, zero_phys):
        self.imu_status.setText(
            f'🟢 已标定  imu_zero={imu_zero:+.3f}°  '
            f'zero_phys={zero_phys:+.3f}°')
        self.imu_status.setStyleSheet(
            'font-size:9pt; color:#080; font-weight:bold;')

    def get_phys_j2_text(self):
        return self.phys_j2_edit.text().strip()


class SequencePanel(QGroupBox):
    start_clicked = pyqtSignal()
    resume_clicked = pyqtSignal()
    save_clicked = pyqtSignal()
    preview_clicked = pyqtSignal()
    demo_clicked = pyqtSignal()
    estop_clicked = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__('动作序列', parent)

        self.seq_list = QTextEdit()
        self.seq_list.setReadOnly(True)
        self.seq_list.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#1a1a1a; color:#eee;')
        self.seq_list.setMinimumHeight(260)

        self.chk_single = QCheckBox('单步（每步暂停）')
        self.chk_single.setChecked(True)
        self._saved_single_for_preview = True    # 记住预览前的单步勾选状态

        self.chk_preview = QCheckBox('🔍 预览（不执行，仅 RViz 显示）')
        self.chk_preview.setStyleSheet('color:#06c; font-weight:bold;')
        # 勾预览 → 禁单步；取消预览 → 恢复单步（修 bug：原来没联动）
        self.chk_preview.stateChanged.connect(self._on_preview_changed)

        self.btn_start = QPushButton('▶ 开始序列')
        self.btn_start.setStyleSheet(
            'background:#9cf; font-weight:bold; font-size:11pt;')

        self.btn_resume = QPushButton('⏭ 下一步')
        self.btn_resume.setEnabled(False)

        self.btn_save = QPushButton('💾 保存序列')
        self.btn_save.setStyleSheet('background:#cfc; font-weight:bold;')
        self.btn_save.setEnabled(False)

        self.btn_preview = QPushButton('👁 预览已保存')
        self.btn_preview.setStyleSheet('background:#dfd; font-weight:bold;')

        self.btn_demo = QPushButton('🎬 演示已保存')
        self.btn_demo.setStyleSheet('background:#fcf; font-weight:bold;')

        self.btn_estop = QPushButton('🛑 急停')
        self.btn_estop.setStyleSheet(
            'background:#e33; color:white; font-weight:bold;'
            'font-size:12pt; padding:6px;')
        self.btn_estop.setMinimumHeight(40)

        mode_row = QHBoxLayout()
        mode_row.addWidget(self.chk_single)
        mode_row.addWidget(self.chk_preview)
        mode_row.addStretch()

        act_row = QHBoxLayout()
        act_row.addWidget(self.btn_start)
        act_row.addWidget(self.btn_resume)
        act_row.addWidget(self.btn_save)
        act_row.addWidget(self.btn_preview)
        act_row.addWidget(self.btn_demo)
        act_row.addWidget(self.btn_estop)

        layout = QVBoxLayout()
        layout.addWidget(self.seq_list)
        layout.addLayout(mode_row)
        layout.addLayout(act_row)
        self.setLayout(layout)

        self.btn_start.clicked.connect(self.start_clicked)
        self.btn_resume.clicked.connect(self.resume_clicked)
        self.btn_save.clicked.connect(self.save_clicked)
        self.btn_preview.clicked.connect(self.preview_clicked)
        self.btn_demo.clicked.connect(self.demo_clicked)
        self.btn_estop.clicked.connect(self.estop_clicked)

    def _on_preview_changed(self, state):
        """预览勾选时保存并禁用单步；取消时恢复并启用。"""
        if state == Qt.Checked:
            self._saved_single_for_preview = self.chk_single.isChecked()
            self.chk_single.setEnabled(False)
        else:
            self.chk_single.setEnabled(True)
            self.chk_single.setChecked(self._saved_single_for_preview)

    def is_single(self) -> bool:
        return self.chk_single.isChecked()

    def is_preview(self) -> bool:
        return self.chk_preview.isChecked()

    def set_sequence(self, seq, current_idx):
        if not seq:
            self.seq_list.setPlainText('（未构建）')
            return
        lines = []
        for i, step in enumerate(seq):
            mark = '▶' if i == current_idx else ' '
            lines.append(f'{mark} {step["desc"]}')
        self.seq_list.setPlainText('\n'.join(lines))

    def set_start_enabled(self, enabled: bool):
        self.btn_start.setEnabled(enabled)

    def set_resume_enabled(self, enabled: bool):
        self.btn_resume.setEnabled(enabled)

    def set_save_enabled(self, enabled: bool):
        self.btn_save.setEnabled(enabled)

    def set_demo_enabled(self, enabled: bool):
        self.btn_demo.setEnabled(enabled)


class LogPanel(QGroupBox):
    def __init__(self, parent=None):
        super().__init__('日志', parent)
        self.view = QTextEdit()
        self.view.setReadOnly(True)
        self.view.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#111; color:#ddd;')
        self.view.setMinimumHeight(180)
        layout = QVBoxLayout()
        layout.addWidget(self.view)
        self.setLayout(layout)

    def append(self, msg: str):
        self.view.append(msg)
