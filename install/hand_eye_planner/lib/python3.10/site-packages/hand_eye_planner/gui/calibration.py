"""物理 j2 校准 + IMU 标定。只做业务，UI 更新由 MainWindow 完成。"""
import math

from PyQt5.QtWidgets import QInputDialog, QMessageBox


# ---------------------------------------------------------------- 物理 j2
def require_phys_j2(window, bridge):
    """启动时计算 j2 零点 offset。返回 True 表示校准成功、动作按钮可启用。"""
    q = bridge.get_q_enc_5()
    if q is None:
        QMessageBox.warning(window, '无法读取关节', '/joint_states 未就绪')
        return False

    j1_deg = math.degrees(q[0])
    j2_enc_deg = math.degrees(q[1])
    j3_deg = math.degrees(q[2])

    # 先清零，计算训练零点 δ0
    bridge.offline.set_global_offset(0.0)
    bridge.j2_offset_deg = 0.0
    delta0_train = bridge.offline.j2_phys(j1_deg, 0.0, j3_deg)

    text, ok = QInputDialog.getDouble(
        window, '确认大臂物理角度（j2 编码器=0 时）',
        f'离线表训练零点 δ0 = {delta0_train:+.3f}°\n'
        f'  （训练时 j2 编码器=0 对应物理角）\n\n'
        f'当前编码器 j2 = {j2_enc_deg:+.3f}°\n\n'
        f'请输入：当前 j2 编码器=0 时大臂的实际物理角度 A\n'
        f'  · 大臂竖直向上 = 0°\n'
        f'  · 大臂水平朝前 = -90°\n'
        f'  · 大臂水平朝后 = +90°\n\n'
        f'如果无法测量，可接受默认值 = δ0（即假设和训练零点一致）',
        delta0_train, -180.0, 180.0, 3)

    if not ok:
        QMessageBox.warning(window, '未确认', '未确认物理角度，动作按钮禁用')
        return False

    offset = text - delta0_train
    bridge.offline.set_global_offset(offset)
    # [KNOWN ISSUE] 保持原双重偏移行为：
    # offline.j2_phys 已加 _global_offset_deg，tip_offline 里又加 j2_offset_deg
    bridge.j2_offset_deg = offset
    bridge.zero_phys = text

    print('📌 物理 j2 校准：')
    print(f'   训练零点 δ0 = {delta0_train:+.3f}°')
    print(f'   当前 A      = {text:+.3f}°')
    print(f'   offset = A − δ0 = {offset:+.3f}°')
    j2_phys_now = bridge.offline.j2_phys(j1_deg, j2_enc_deg, j3_deg)
    print(f'   验证：编码器 {j2_enc_deg:+.3f}° → 物理 {j2_phys_now:+.3f}°')

    if abs(offset) > 10.0:
        reply = QMessageBox.warning(
            window, 'offset 偏大',
            f'offset = {offset:+.2f}° > 10°，请确认填入角度正确。\n'
            f'（如果确实如此，继续；否则取消重启）',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if reply != QMessageBox.Yes:
            bridge.offline.set_global_offset(0.0)
            bridge.j2_offset_deg = 0.0
            return False

    return True


# ---------------------------------------------------------------- IMU
def sample_imu(bridge, dur=1.5):
    """采样 IMU + 当前 j2。

    返回 {'imu_avg', 'imu_std', 'j2'} 或 None
    """
    bridge.settle(dur)
    imu_avg, imu_std = bridge.get_imu_pitch_avg(dur)
    q = bridge.get_q_enc_5()
    if imu_avg is None or q is None:
        return None
    j2 = math.degrees(q[1])
    return {'imu_avg': imu_avg, 'imu_std': imu_std, 'j2': j2}


def apply_imu_calibration(bridge, sample, zero_phys):
    """应用 IMU 标定。返回 True/False。"""
    if sample is None:
        return False
    bridge.imu_zero = sample['imu_avg']
    bridge.zero_phys = zero_phys
    print(f'IMU 标定 imu_zero={sample["imu_avg"]:+.3f}°  '
          f'zero_phys={zero_phys:+.3f}°')
    return True
