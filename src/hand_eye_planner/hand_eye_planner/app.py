#!/usr/bin/env python3
import os
import sys


def main():
    os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')

    import rclpy
    if not rclpy.ok():
        rclpy.init()

    from ament_index_python.packages import get_package_share_directory
    from hand_eye_planner import config as cfg
    cfg.load(os.path.join(get_package_share_directory('hand_eye_planner'), 'config'))

    from PyQt5.QtWidgets import QApplication, QMessageBox
    app = QApplication.instance() or QApplication(sys.argv)

    from hand_eye_planner.offline.model import OfflineModel
    om = OfflineModel(cfg.offline_model_file)
    if not om.load():
        print('⚠️ 无离线表，位姿移动会退化为无补偿 FK')

    from hand_eye_planner.ros.bridge import ROSBridge
    try:
        bridge = ROSBridge(cfg=cfg, offline=om)
    except Exception as e:
        QMessageBox.critical(None, 'ROS 初始化失败', str(e))
        return 1

    # S5 之前先用空窗口验证 S0/S1
    try:
        from hand_eye_planner.gui.main_window import MainWindow
        win = MainWindow(bridge)
    except ImportError:
        from PyQt5.QtWidgets import QLabel
        win = QLabel('S0/S1 OK: bridge ready (GUI 待 S5)')
        win.setWindowTitle('hand_eye_planner')
    win.show()

    rc = app.exec_()
    bridge.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
