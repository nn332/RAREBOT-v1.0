#!/usr/bin/env python3
"""手眼标定采集（实时相机 + 中文显示 + 回调组隔离 + IMU 初始化）"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')

import sys
import time
import math
import json
import subprocess
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from sensor_msgs.msg import JointState, Imu
from moveit_msgs.srv import GetPositionFK
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


# ============================================================
# 常量（保持不变）
# ============================================================
K = np.array([
    [736.071693, 0.0,        621.892771],
    [0.0,        739.307270, 369.468977],
    [0.0,        0.0,        1.0       ],
], dtype=np.float64)
DIST = np.array([0.13402329, -0.26260393, -0.00192636,
                 -0.00291790, 0.11255204], dtype=np.float64)

BOARD_PATTERN = (7, 11)
SQUARE_MM = 30.0
N_CORNERS = BOARD_PATTERN[0] * BOARD_PATTERN[1]

IMU_SIGN = -1.0
IMU_TIMEOUT_SEC = 3.0

JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5']
JOINT_ALL = JOINT_NAMES + ['j6']
BASE_FRAME = 'base_link'

IMU_STD_THRES = 0.05
JOINT_STD_THRES = 0.2
STABLE_WINDOW_SEC = 0.3
STABLE_NEED = 3
STABLE_MAX_WAIT_SEC = 20
STABLE_FINAL_AVG_SEC = 1.0

GYRO_CALIB_DURATION = 2.0
GYRO_CALIB_MIN_SAMPLES = 20
VERIFY_INTERVAL_MIN = 15.0
VERIFY_TOL_DEG = 0.5

DATA_FILE = os.path.expanduser('~/ros2_ws/handeye_rt_imu_data.json')
DATASET_FILE = os.path.expanduser('~/ros2_ws/joint_imu_dataset.json')
OFFLINE_MODEL_FILE = os.path.expanduser(
    '~/ros2_ws/imu_table_model_final.json')
IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal_rt.json')

RECORD_TRACE = '--no-trace' not in sys.argv


# ============================================================
# 姿态覆盖追踪（修正上下/左右分类）
# ============================================================
class PoseCoverage:
    POSE_TYPES = {
        'front':     {'name': '正对相机',  'name_en': 'Front',
                      'need': 3, 'sym': '[F]'},
        'updown':    {'name': '上下倾斜',  'name_en': 'Tilt-UD',
                      'need': 6, 'sym': '[UD]'},
        'leftright': {'name': '左右倾斜',  'name_en': 'Tilt-LR',
                      'need': 6, 'sym': '[LR]'},
        'roll':      {'name': '绕光轴转',  'name_en': 'Roll',
                      'need': 3, 'sym': '[R]'},
        'diagonal':  {'name': '斜着45',    'name_en': 'Diag',
                      'need': 3, 'sym': '[D]'},
    }

    STAGE_INSTRUCTIONS = {
        'front': [
            ("板面完全面向相机，上下左右边等宽等长（像举纸给对面看）",
             "Face the camera directly, all edges equal length"),
            ("板面平行，稍微往前移让板占画面更小",
             "Parallel, move forward a bit (smaller in image)"),
            ("稍微往后移让板占画面更大",
             "Move back a bit (larger in image)"),
        ],
        'updown': [
            ("【顶边】往相机压，图像中上边宽下边窄（上宽梯形），倾斜 25°",
             "Top edge toward camera (wider top in image), tilt 25 deg"),
            ("【底边】往相机压，图像中下边宽上边窄（下宽梯形），倾斜 25°",
             "Bottom edge toward camera (wider bottom), tilt 25 deg"),
            ("【顶边】再压，上宽梯形更明显，倾斜 40°",
             "Top edge more (wider top), tilt 40 deg"),
            ("【底边】再压，下宽梯形更明显，倾斜 40°",
             "Bottom edge more (wider bottom), tilt 40 deg"),
            ("换位置（j1 拨 +30°），顶边倾斜 30°",
             "Change j1 to +30 deg, top tilt 30 deg"),
            ("换位置（j1 拨 -30°），底边倾斜 30°",
             "Change j1 to -30 deg, bottom tilt 30 deg"),
        ],
        'leftright': [
            ("【左边】往相机压，图像中左边高右边矮（左高梯形），倾斜 25°",
             "Left edge toward camera (taller left), tilt 25 deg"),
            ("【右边】往相机压，图像中右边高左边矮（右高梯形），倾斜 25°",
             "Right edge toward camera (taller right), tilt 25 deg"),
            ("【左边】再压，左高梯形更明显，倾斜 40°",
             "Left edge more (taller left), tilt 40 deg"),
            ("【右边】再压，右高梯形更明显，倾斜 40°",
             "Right edge more (taller right), tilt 40 deg"),
            ("换位置，左边倾斜 30°",
             "Change position, left tilt 30 deg"),
            ("换位置，右边倾斜 30°",
             "Change position, right tilt 30 deg"),
        ],
        'roll': [
            ("板面大致正对，像拧方向盘一样旋转 40°",
             "Face front, rotate like a steering wheel 40 deg"),
            ("反方向旋转 40°",
             "Rotate opposite direction 40 deg"),
            ("再转一次到 80° 左右（板看起来横了）",
             "Rotate to about 80 deg (board looks sideways)"),
        ],
        'diagonal': [
            ("向上倾斜 + 向左旋转（顶宽 + 左高），斜着 45°",
             "Tilt top + roll left (wide top, tall left), 45 deg"),
            ("向下倾斜 + 向右旋转（底宽 + 右高），斜着 45°",
             "Tilt bottom + roll right, 45 deg"),
            ("任意方向斜着 45°",
             "Any diagonal direction 45 deg"),
        ],
    }

    def __init__(self):
        self.counts = {k: 0 for k in self.POSE_TYPES}
        self.records = []

    def classify_pose(self, R_cam_board, corners_px):
        n = R_cam_board[:, 2]
        z_cam = np.array([0.0, 0.0, 1.0])
        cos_val = float(np.clip(n @ z_cam, -1.0, 1.0))
        tilt_deg = math.degrees(math.acos(cos_val))

        x_board = R_cam_board[:, 0]
        x_2d = x_board[:2]
        roll_deg = 0.0
        if np.linalg.norm(x_2d) > 0.1:
            roll_deg = math.degrees(math.atan2(x_2d[1], x_2d[0]))

        azimuth_deg = None
        pose_type = 'front'

        if tilt_deg > 15.0:
            azimuth_deg = math.degrees(math.atan2(n[1], n[0]))
            roll_folded = abs(roll_deg) % 180
            if roll_folded > 90:
                roll_folded = 180 - roll_folded
            is_rolled = 30 < roll_folded < 75

            is_diagonal = False
            if tilt_deg > 35:
                az_mod = abs(azimuth_deg) % 90
                if 25 < az_mod < 65:
                    is_diagonal = True

            if is_diagonal:
                pose_type = 'diagonal'
            elif is_rolled:
                pose_type = 'roll'
            elif 45 <= azimuth_deg < 135 or \
                 -135 <= azimuth_deg < -45:
                pose_type = 'updown'      # 法向偏向图像上下 → 上下倾斜
            else:
                pose_type = 'leftright'   # 法向偏向图像左右 → 左右倾斜

        return {
            'pose_type': pose_type,
            'tilt_deg': tilt_deg,
            'azimuth_deg': azimuth_deg,
            'roll_deg': roll_deg,
            'img_pos': self._img_pos(corners_px),
        }

    def _img_pos(self, corners_px):
        cx = float(corners_px[:, 0].mean())
        cy = float(corners_px[:, 1].mean())
        img_cx = K[0, 2]
        img_cy = K[1, 2]
        dx = (cx - img_cx) / (img_cx * 2)
        dy = (cy - img_cy) / (img_cy * 2)
        if abs(dx) < 0.15 and abs(dy) < 0.15:
            return 'C'
        return ('T' if dy < 0 else 'B') + ('L' if dx < 0 else 'R')

    def add(self, info):
        self.records.append(info)
        pt = info['pose_type']
        if pt in self.counts:
            self.counts[pt] += 1

    def get_current_stage(self):
        for key in ['front', 'updown', 'leftright', 'roll', 'diagonal']:
            if self.counts[key] < self.POSE_TYPES[key]['need']:
                return key
        return None

    def get_next_instruction(self):
        stage = self.get_current_stage()
        if stage is None:
            return None, None, None
        cfg = self.POSE_TYPES[stage]
        cur = self.counts[stage]
        instrs = self.STAGE_INSTRUCTIONS[stage]
        idx = min(cur, len(instrs) - 1)
        return stage, instrs[idx][0], instrs[idx][1]

    def evaluate(self):
        missing = [(k, self.counts[k], self.POSE_TYPES[k]['need'])
                   for k in self.POSE_TYPES
                   if self.counts[k] < self.POSE_TYPES[k]['need']]
        if not missing:
            return 'pass', missing
        if len(missing) <= 2:
            return 'partial', missing
        return 'fail', missing


# ============================================================
# 辅助函数（保持不变）
# ============================================================
def load_offline_model():
    if not os.path.exists(OFFLINE_MODEL_FILE):
        return None
    try:
        m = json.load(open(OFFLINE_MODEL_FILE))
        coef = np.array(m['coef'])
        return coef if len(coef) == 11 else None
    except Exception:
        return None


def j2_phys_offline(j1_deg, j2_enc_deg, j3_deg, coef):
    j1r = math.radians(j1_deg)
    j2r = math.radians(j2_enc_deg)
    j3r = math.radians(j3_deg)
    s1, c1 = math.sin(j1r), math.cos(j1r)
    s2, c2 = math.sin(j2r), math.cos(j2r)
    feats = [1.0, s1, c1, s2, c2,
             s1*s2, s1*c2, c1*s2, c1*c2,
             math.sin(j3r), math.cos(j3r)]
    return j2_enc_deg + float(np.dot(feats, coef))


LOG_FILE = f'/tmp/handeye_rt_{time.strftime("%Y%m%d_%H%M%S")}.log'
_log_fp = None


def log(msg):
    print(msg, flush=True)
    if _log_fp is not None:
        _log_fp.write(msg + '\n')
        _log_fp.flush()


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ])


# ============================================================
# ★ 中文字体查找（强制验证字形）
# ============================================================
_FONT_CACHE = {}


def find_cn_font(verbose=False):
    """查找可用中文字体。必须实际渲染“测试中文”并检查像素输出。"""
    if 'font_path' in _FONT_CACHE:
        return _FONT_CACHE['font_path']

    candidates = [
        '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttf',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
        '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf',
    ]

    # 用 fc-list 找更多候选
    try:
        out = subprocess.check_output(
            ['fc-list', ':lang=zh', 'file'],
            stderr=subprocess.DEVNULL, timeout=3).decode()
        for line in out.splitlines():
            path = line.split(':')[0].strip()
            if path and path not in candidates:
                candidates.append(path)
    except Exception:
        pass

    for path in candidates:
        if not os.path.exists(path):
            continue
        try:
            font = ImageFont.truetype(path, 18)
            # ★ 强制验证：渲染“测试中文”，检查是否有非零像素
            test_img = Image.new('L', (200, 40), 0)
            draw = ImageDraw.Draw(test_img)
            draw.text((5, 5), '测试中文', font=font, fill=255)
            arr = np.array(test_img)
            # 要求有足够多的像素被点亮（排除空白或全亮）
            if 100 < arr.sum() / 255 < 200 * 40 * 0.9:
                if verbose:
                    log(f"✅ 中文字体验证通过：{path}")
                _FONT_CACHE['font_path'] = path
                return path
        except Exception:
            continue

    if verbose:
        log("⚠️ 未找到有效中文字体，将使用英文显示")
        log("   建议安装：sudo apt install fonts-wqy-microhei")
    _FONT_CACHE['font_path'] = None
    return None


def draw_cn_text(img, text, pos, color=(255, 255, 255), size=18,
                  font_path=None):
    """在 BGR 图像上绘制中文。找不到字体时自动回退英文。"""
    if font_path is None:
        font_path = find_cn_font()

    if font_path is None:
        cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX,
                    size / 30.0, color, 1, cv2.LINE_AA)
        return img

    try:
        key = (font_path, size)
        if key not in _FONT_CACHE:
            _FONT_CACHE[key] = ImageFont.truetype(font_path, size)
        font = _FONT_CACHE[key]
        img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(img_pil)
        rgb_color = (color[2], color[1], color[0])
        draw.text(pos, text, font=font, fill=rgb_color)
        return cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)
    except Exception:
        cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX,
                    size / 30.0, color, 1, cv2.LINE_AA)
        return img


# ============================================================
# ★ ROS 节点（回调组隔离，避免与 RViz/MoveIt 竞争）
# ============================================================
class HandeyeCollector(Node):
    def __init__(self, coef_offline):
        super().__init__('handeye_rt_collector')
        self.coef_offline = coef_offline

        # ★ 回调组隔离：订阅和服务的回调不在同一线程，避免死锁
        self.sub_group = MutuallyExclusiveCallbackGroup()
        self.service_group = MutuallyExclusiveCallbackGroup()

        self.fk_client = self.create_client(
            GetPositionFK, '/compute_fk',
            callback_group=self.service_group)
        if not self.fk_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('/compute_fk 不可用')

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(
            JointState, '/joint_states', self.joint_cb, qos,
            callback_group=self.sub_group)
        self.create_subscription(
            Imu, '/imu/data', self.imu_cb, 10,
            callback_group=self.sub_group)

        self.latest_joints = None
        self.imu_msg = None
        self.imu_raw = None
        self.imu_filtered = None
        self.last_imu = 0.0

        self.imu_zero = None
        self.zero_phys = None
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.calibration_time = None

        # 字体（启动时检测一次）
        self.cn_font = find_cn_font(verbose=True)
        self.use_chinese = self.cn_font is not None

        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        if not self.cap.isOpened():
            raise RuntimeError('无法打开相机 0')
        ret, frame = self.cap.read()
        if ret:
            log(f'✅ 相机 {frame.shape[1]}×{frame.shape[0]}')

        log("等待话题 ...")
        t0 = time.time()
        while time.time() - t0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_q_enc_5() is not None and self.is_imu_alive():
                break
        if self.get_q_enc_5() is None:
            raise RuntimeError('/joint_states 未就绪')
        if not self.is_imu_alive():
            raise RuntimeError('/imu/data 未就绪')
        log('✅ 话题就绪')

    # ---------------- 回调 ----------------
    def joint_cb(self, msg):
        self.latest_joints = msg

    def imu_cb(self, msg):
        self.imu_msg = msg
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        pd = math.degrees(math.asin(sp))
        self.imu_raw = pd
        if self.imu_filtered is None:
            self.imu_filtered = pd
        else:
            self.imu_filtered = 0.95 * self.imu_filtered + 0.05 * pd
        self.last_imu = time.time()

    def is_imu_alive(self):
        return (self.imu_filtered is not None
                and (time.time() - self.last_imu) < IMU_TIMEOUT_SEC)

    def settle(self, dur):
        t0 = time.time()
        while time.time() - t0 < dur and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def get_q_enc_5(self):
        if self.latest_joints is None:
            return None
        names = list(self.latest_joints.name)
        pos = list(self.latest_joints.position)
        out = []
        for n in JOINT_NAMES:
            if n not in names:
                return None
            out.append(pos[names.index(n)])
        return np.array(out)

    def get_imu_pitch_avg(self, dur=0.5, record_trace=False):
        vals = []
        trace = []
        t0 = time.time()
        while time.time() - t0 < dur and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.imu_filtered is not None:
                vals.append(self.imu_filtered)
                if record_trace:
                    j = self.get_q_enc_5()
                    if j is not None:
                        trace.append({
                            't': time.time(),
                            'j1': math.degrees(j[0]),
                            'j2_enc': math.degrees(j[1]),
                            'j3': math.degrees(j[2]),
                            'j4': math.degrees(j[3]),
                            'j5': math.degrees(j[4]),
                            'imu_raw': self.imu_raw,
                            'imu_filtered': self.imu_filtered,
                        })
        if not vals:
            return None, None, trace
        return float(np.mean(vals)), float(np.std(vals)), trace

    def wait_until_stable(self, max_wait_sec=STABLE_MAX_WAIT_SEC,
                          record_trace=False, display_cb=None):
        self.settle(1.0)
        t_start = time.time()
        stable_count = 0
        last_std = float('inf')
        while time.time() - t_start < max_wait_sec:
            imu_win, j_win = [], []
            t0 = time.time()
            while time.time() - t0 < STABLE_WINDOW_SEC and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
                if self.imu_filtered is not None:
                    imu_win.append(self.imu_filtered)
                j = self.get_q_enc_5()
                if j is not None:
                    j_win.append(j)
            if len(imu_win) < 5 or len(j_win) < 5:
                continue
            imu_std = float(np.std(imu_win))
            j_std_deg = np.degrees(np.std(np.array(j_win), axis=0))
            max_j_std = float(np.max(j_std_deg))
            last_std = imu_std
            elapsed = time.time() - t_start
            if imu_std < IMU_STD_THRES and max_j_std < JOINT_STD_THRES:
                stable_count += 1
                if display_cb is not None:
                    display_cb(f"稳定中 {stable_count}/{STABLE_NEED}  "
                               f"imu_std={imu_std:.4f}deg",
                               f"Stable {stable_count}/{STABLE_NEED}  "
                               f"imu_std={imu_std:.4f}")
                if stable_count >= STABLE_NEED:
                    imu_avg, imu_std_f, trace = self.get_imu_pitch_avg(
                        STABLE_FINAL_AVG_SEC, record_trace=record_trace)
                    j_avg = self.get_q_enc_5()
                    if imu_avg is None or j_avg is None:
                        return False, None, None, None, "取平均失败", []
                    return (True, imu_avg, imu_std_f, j_avg,
                            f"稳定后 {elapsed:.1f}s", trace)
            else:
                stable_count = 0
                if display_cb is not None:
                    display_cb(f"不稳定 imu_std={imu_std:.4f}deg "
                               f"({elapsed:.1f}s)",
                               f"Unstable imu_std={imu_std:.4f} "
                               f"({elapsed:.1f}s)")
        return (False, None, None, None,
                f"等待 {max_wait_sec}s 未稳定（imu_std={last_std:.4f}°）", [])

    def calibrate_gyro_bias(self, duration=GYRO_CALIB_DURATION):
        log(f"    [陀螺零偏] 采样 {duration}s ...")
        gx, gy, gz = [], [], []
        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.imu_msg is not None:
                gx.append(self.imu_msg.angular_velocity.x)
                gy.append(self.imu_msg.angular_velocity.y)
                gz.append(self.imu_msg.angular_velocity.z)
        if len(gx) < GYRO_CALIB_MIN_SAMPLES:
            return None, None
        bx = float(np.mean(gx))
        by = float(np.mean(gy))
        bz = float(np.mean(gz))
        std = math.sqrt(float(np.std(gx))**2 + float(np.std(gy))**2
                        + float(np.std(gz))**2)
        log(f"    gyro_bias = [{bx:+.5f}, {by:+.5f}, {bz:+.5f}] rad/s")
        log(f"    gyro_std  = {std:.5f} rad/s")
        return [bx, by, bz], std

    def calibrate_imu_zero_online(self):
        log("\n" + "=" * 60)
        log("  IMU 初始化")
        log("=" * 60)
        log("  请把机械臂摆到 j2≈0°（大臂竖直），容差 ±2°")
        while True:
            ans = input("  回车开始 / q 退出: ").strip().lower()
            if ans == 'q':
                return False
            self.settle(1.5)
            ok, imu_avg, imu_std, j_avg, msg, _ = self.wait_until_stable()
            if not ok:
                log(f"  ❌ {msg}")
                c = input("  r=重试 / a=强制 / q=退出: ").strip().lower()
                if c == 'q':
                    return False
                if c == 'a':
                    imu_avg, imu_std, _ = self.get_imu_pitch_avg(0.5)
                    j_avg = self.get_q_enc_5()
                    if imu_avg is None or j_avg is None:
                        continue
                else:
                    continue
            j1 = math.degrees(j_avg[0])
            j2 = math.degrees(j_avg[1])
            log(f"  j1={j1:+.3f}°  j2={j2:+.3f}°  "
                f"IMU={imu_avg:+.4f}°  std={imu_std:.4f}°")
            if abs(j2) > 2.0:
                log(f"  ⚠️ j2 偏离 0° 太多（{j2:+.2f}°），请调整")
                continue
            gyro_bias, gyro_std = self.calibrate_gyro_bias()
            if gyro_bias is None:
                gyro_bias = [0.0, 0.0, 0.0]
                gyro_std = 0.0
            log(f"\n  ── 初始化结果 ──")
            log(f"    imu_zero   = {imu_avg:+.4f}°")
            log(f"    zero_phys  = {j2:+.4f}°")
            log(f"    gyro_bias  = [{gyro_bias[0]:+.5f}, "
                f"{gyro_bias[1]:+.5f}, {gyro_bias[2]:+.5f}] rad/s")
            if input("\n  采用？(y/n): ").strip().lower() == 'y':
                self.imu_zero = imu_avg
                self.zero_phys = j2
                self.gyro_bias = gyro_bias
                self.calibration_time = time.time()
                cal = {
                    'imu_zero': imu_avg, 'zero_phys': j2,
                    'imu_sign': IMU_SIGN, 'imu_std': imu_std,
                    'j1_ref': j1, 'gyro_bias_rad_s': gyro_bias,
                    'gyro_std_rad_s': gyro_std,
                    'timestamp': time.time(),
                    'timestamp_str': time.strftime('%Y-%m-%d %H:%M:%S'),
                }
                json.dump(cal, open(IMU_CAL_FILE, 'w'), indent=2)
                log(f"  ✅ 保存到 {IMU_CAL_FILE}")
                return True

    def verify_calibration(self, tolerance_deg=VERIFY_TOL_DEG):
        log(f"\n{'='*60}")
        log(f"  零位验证")
        log(f"{'='*60}")
        if self.calibration_time is None:
            log(f"  ⚠️ 无初始化记录")
            return False
        elapsed_min = (time.time() - self.calibration_time) / 60.0
        log(f"  运行时长: {elapsed_min:.1f} 分钟")
        log(f"  请把机械臂摆到 j2≈0°，静置")
        ans = input("  回车开始 / q 跳过: ").strip().lower()
        if ans == 'q':
            return False
        self.settle(1.5)
        ok, imu_avg, _, j_avg, msg, _ = self.wait_until_stable()
        if not ok:
            log(f"  ❌ 稳定失败")
            return False
        j2 = math.degrees(j_avg[1])
        if abs(j2) > 2.0:
            log(f"  ⚠️ j2={j2:+.2f}° 偏离 0°，验证无效")
            return False
        drift = abs(imu_avg - self.imu_zero)
        log(f"  漂移量: {drift:.4f}°")
        if drift < tolerance_deg:
            log(f"  ✅ 漂移 <{tolerance_deg}°，无需重标")
            return True
        log(f"  ⚠️ 漂移 >{tolerance_deg}°，建议重标")
        if input("  立即重标？(y/n): ").strip().lower() == 'y':
            return self.calibrate_imu_zero_online()
        return False

    def j2_phys_rt(self, imu_avg):
        return self.zero_phys + IMU_SIGN * (imu_avg - self.imu_zero)

    def fk_link6(self, q_5):
        q6 = list(q_5) + [0.0]
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = q6
        fut = self.fk_client.call_async(req)
        # 使用 rclpy.spin_until_future_complete 会在回调组隔离时更安全
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        pose = r.pose_stamped[0].pose
        R = quat_to_R((pose.orientation.x, pose.orientation.y,
                       pose.orientation.z, pose.orientation.w))
        t = np.array([pose.position.x, pose.position.y, pose.position.z])
        return R, t

    def detect_board(self, gray):
        try:
            found, corners = cv2.findChessboardCornersSB(
                gray, BOARD_PATTERN, cv2.CALIB_CB_NORMALIZE_IMAGE)
            if found:
                return True, corners.astype(np.float32)
        except Exception:
            pass
        criteria = (cv2.TERM_CRITERIA_EPS +
                    cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        found, corners = cv2.findChessboardCorners(
            gray, BOARD_PATTERN,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if found:
            corners = cv2.cornerSubPix(gray, corners, (11, 11),
                                        (-1, -1), criteria)
        return bool(found), corners

    # ================================================
    # 中英文双语的绘制
    # ================================================
    def draw_text(self, img, text_cn, text_en, pos,
                   color=(255, 255, 255), size=18):
        text = text_cn if self.use_chinese else text_en
        return draw_cn_text(img, text, pos, color, size, self.cn_font)

    # ================================================
    # 构建主界面
    # ================================================
    def build_main_display(self, frame, found, corners, coverage,
                            status_msg_cn='', status_msg_en=''):
        h, w = frame.shape[:2]
        panel_h = 240
        display = np.zeros((h + panel_h, w, 3), dtype=np.uint8)
        display[:h] = frame

        # 棋盘格叠加 + 实时姿态
        if found:
            cv2.drawChessboardCorners(display[:h], BOARD_PATTERN,
                                        corners, found)
            cv2.putText(display, f'OK ({len(corners)} pts)',
                        (10, 35), cv2.FONT_HERSHEY_SIMPLEX,
                        0.9, (0, 255, 0), 2)
            try:
                objp = np.zeros((N_CORNERS, 3), np.float32)
                objp[:, :2] = np.mgrid[0:BOARD_PATTERN[0],
                                       0:BOARD_PATTERN[1]].T.reshape(
                    -1, 2) * SQUARE_MM
                ok, rvec, tvec = cv2.solvePnP(
                    objp, corners, K, DIST,
                    flags=cv2.SOLVEPNP_ITERATIVE)
                if ok:
                    R_cb, _ = cv2.Rodrigues(rvec)
                    info = coverage.classify_pose(
                        R_cb, corners.reshape(-1, 2))
                    pt = info['pose_type']
                    name = PoseCoverage.POSE_TYPES[pt]['name'] \
                        if self.use_chinese else \
                        PoseCoverage.POSE_TYPES[pt]['name_en']
                    tilt = info['tilt_deg']
                    display = self.draw_text(
                        display,
                        f"当前: {name}  倾斜 {tilt:.1f}°",
                        f"Current: {name}  tilt {tilt:.1f}deg",
                        (10, 80), (255, 255, 0), 20)
            except Exception:
                pass
        else:
            cv2.putText(display, 'NOT DETECTED',
                        (10, 35), cv2.FONT_HERSHEY_SIMPLEX,
                        0.9, (0, 0, 255), 2)

        # 底部面板
        display[h:, :] = (30, 30, 30)
        y0 = h + 10

        for i, key in enumerate(['front', 'updown', 'leftright',
                                  'roll', 'diagonal']):
            cfg = coverage.POSE_TYPES[key]
            cur = coverage.counts[key]
            need = cfg['need']
            bar_len = 10
            filled = min(int(bar_len * cur / need), bar_len)
            bar = '#' * filled + '-' * (bar_len - filled)
            color = (0, 255, 0) if cur >= need else (200, 200, 200)
            name = cfg['name'] if self.use_chinese else cfg['name_en']
            text_cn = f"{cfg['sym']} {name:<8} [{bar}] {cur}/{need}"
            display = draw_cn_text(
                display, text_cn, (15, y0 + i * 26), color, 18,
                self.cn_font)

        stage, instr_cn, instr_en = coverage.get_next_instruction()
        y_instr = y0 + 5 * 26 + 12
        if instr_cn is not None:
            display = self.draw_text(
                display,
                f"下一步: {instr_cn}",
                f"Next: {instr_en}",
                (15, y_instr), (0, 255, 255), 20)
        else:
            display = self.draw_text(
                display,
                "所有姿态已覆盖！按 q 退出，或继续多采",
                "All poses covered! Press q to exit or continue",
                (15, y_instr), (0, 255, 0), 20)

        y_status = y_instr + 32
        if status_msg_cn:
            display = self.draw_text(
                display, status_msg_cn, status_msg_en,
                (15, y_status), (200, 200, 255), 16)

        y_keys = y_status + 30
        display = self.draw_text(
            display,
            "[空格/回车]=采集  [v]=验证  [d]=详情  [q]=退出",
            "[Space/Enter]=Capture  [v]=Verify  [d]=Info  [q]=Quit",
            (15, y_keys), (180, 180, 180), 15)

        return display

    def _make_display_cb(self, win, coverage):
        def cb(text_cn, text_en):
            ret, frame = self.cap.read()
            if not ret:
                return
            disp = self.build_main_display(
                frame, False, None, coverage,
                status_msg_cn=text_cn, status_msg_en=text_en)
            cv2.imshow(win, disp)
            cv2.waitKey(1)
        return cb

    def do_capture(self, corners, win, coverage, data, dataset,
                    objp, display_cb):
        ok, imu_avg, imu_std, j_avg, msg, trace = self.wait_until_stable(
            record_trace=RECORD_TRACE, display_cb=display_cb)
        if not ok:
            log(f"  ❌ {msg}")
            return False, f"❌ {msg}", "Error"

        imu_avg2, imu_std2, _ = self.get_imu_pitch_avg(0.5)
        if imu_avg2 is None:
            imu_avg2, imu_std2 = imu_avg, imu_std
        joints = self.get_q_enc_5()
        if joints is None:
            return False, "❌ 无 joint_states", "Error: no joint_states"

        j1_deg = math.degrees(joints[0])
        j2_enc_deg = math.degrees(joints[1])
        j3_deg = math.degrees(joints[2])
        j4_deg = math.degrees(joints[3])
        j5_deg = math.degrees(joints[4])

        j2_rt = self.j2_phys_rt(imu_avg2)
        j2_off = None
        if self.coef_offline is not None:
            j2_off = j2_phys_offline(j1_deg, j2_enc_deg, j3_deg,
                                      self.coef_offline)

        q_rt = list(joints)
        q_rt[1] = math.radians(j2_rt)
        res_rt = self.fk_link6(q_rt)
        if res_rt is None:
            return False, "❌ FK 失败", "Error: FK"
        R_rt, p_rt = res_rt

        R_off, p_off = None, None
        if j2_off is not None:
            q_off = list(joints)
            q_off[1] = math.radians(j2_off)
            res_off = self.fk_link6(q_off)
            if res_off is not None:
                R_off, p_off = res_off

        ok_pnp, rvec, tvec = cv2.solvePnP(
            objp, corners, K, DIST, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok_pnp:
            return False, "❌ PnP 失败", "Error: PnP"
        rvec, tvec = cv2.solvePnPRefineLM(
            objp, corners, K, DIST, rvec, tvec)
        R_cam_board, _ = cv2.Rodrigues(rvec)
        proj, _ = cv2.projectPoints(objp, rvec, tvec, K, DIST)
        errs = np.linalg.norm(corners.reshape(-1, 2) - proj.reshape(-1, 2),
                               axis=1)

        if errs.max() > 3.0:
            return False, f"❌ 重投影 {errs.max():.2f}px > 3.0", \
                f"Error: reproj {errs.max():.2f}px"

        pose_info = coverage.classify_pose(
            R_cam_board, corners.reshape(-1, 2))
        actual_type = pose_info['pose_type']
        actual_name_cn = PoseCoverage.POSE_TYPES[actual_type]['name']
        actual_name_en = PoseCoverage.POSE_TYPES[actual_type]['name_en']

        label = f'#RT{len(data)+1}'
        ts = time.time()
        gyro_bias_now = list(self.gyro_bias)
        gyro_now = [0.0, 0.0, 0.0]
        if self.imu_msg is not None:
            gyro_now = [
                self.imu_msg.angular_velocity.x,
                self.imu_msg.angular_velocity.y,
                self.imu_msg.angular_velocity.z,
            ]

        record = {
            'label': label, 'timestamp': ts, 'source': 'handeye_rt',
            'joints_enc_deg': [j1_deg, j2_enc_deg, j3_deg,
                                j4_deg, j5_deg],
            'joints_deg': {'j1': j1_deg, 'j2': j2_enc_deg,
                            'j3': j3_deg, 'j4': j4_deg,
                            'j5': j5_deg, 'j6': 0.0},
            'imu_raw_deg': self.imu_raw,
            'imu_filtered_deg': self.imu_filtered,
            'imu_avg_deg': imu_avg2, 'imu_std_deg': imu_std2,
            'imu_zero': self.imu_zero, 'zero_phys': self.zero_phys,
            'imu_minus_zero_deg': imu_avg2 - self.imu_zero,
            'gyro_bias_rad_s': gyro_bias_now,
            'gyro_now_rad_s': gyro_now,
            'j2_enc_deg': j2_enc_deg,
            'j2_rt_deg': j2_rt, 'j2_off_deg': j2_off,
            'delta_rt_deg': j2_rt - j2_enc_deg,
            'delta_off_deg': (j2_off - j2_enc_deg
                              if j2_off is not None else None),
            'R_base_link6_rt': R_rt.tolist(),
            'p_base_link6_rt_m': p_rt.tolist(),
            'R_base_link6_off': (R_off.tolist()
                                  if R_off is not None else None),
            'p_base_link6_off_m': (p_off.tolist()
                                    if p_off is not None else None),
            'R_cam_board': R_cam_board.tolist(),
            't_cam_board_m': (tvec.flatten() / 1000.0).tolist(),
            'corners_px': corners.reshape(-1, 2).tolist(),
            'board_pattern': list(BOARD_PATTERN),
            'square_mm': SQUARE_MM,
            'pnp_rep_err_mean_px': float(errs.mean()),
            'pnp_rep_err_max_px': float(errs.max()),
            'pose_info': pose_info,
            'trace': trace if RECORD_TRACE else None,
            'n_trace': len(trace),
        }
        data.append(record)
        coverage.add(pose_info)
        json.dump(data, open(DATA_FILE, 'w'), indent=2,
                  ensure_ascii=False)

        dataset_entry = {
            'id': f'RT_{len(dataset["entries"]) + 1:04d}',
            'timestamp': ts, 'source': 'handeye_rt',
            'parent_label': label,
            'joints_deg': record['joints_deg'],
            'imu_raw_deg': self.imu_raw,
            'imu_filtered_deg': self.imu_filtered,
            'imu_avg_deg': imu_avg2, 'imu_std_deg': imu_std2,
            'imu_zero_deg': self.imu_zero,
            'zero_phys_deg': self.zero_phys,
            'imu_minus_zero_deg': imu_avg2 - self.imu_zero,
            'gyro_bias_rad_s': gyro_bias_now,
            'gyro_now_rad_s': gyro_now,
            'j2_enc_deg': j2_enc_deg,
            'j2_phys_rt_deg': j2_rt, 'j2_phys_off_deg': j2_off,
            'delta_j2_rt_deg': j2_rt - j2_enc_deg,
            'delta_j2_off_deg': (j2_off - j2_enc_deg
                                  if j2_off is not None else None),
            'pose_info': pose_info,
            'trace': trace if RECORD_TRACE else [],
            'n_trace': len(trace),
        }
        dataset['entries'].append(dataset_entry)
        dataset['last_updated'] = time.time()
        dataset['n_entries'] = len(dataset['entries'])
        json.dump(dataset, open(DATASET_FILE, 'w'), indent=2,
                  ensure_ascii=False)

        log(f"\n  ✅ 识别为【{actual_name_cn}】  "
            f"倾斜 {pose_info['tilt_deg']:.1f}°  |  "
            f"共 {len(data)} 帧")
        log(f"     j2_rt={j2_rt:+.3f}°  Δ={j2_rt - j2_enc_deg:+.3f}°")

        return True, f"✅ 已保存【{actual_name_cn}】  ({len(data)} 帧)", \
            f"Saved [{actual_name_en}] ({len(data)} frames)"

    def interactive_loop(self, coverage, data, dataset):
        win = 'Handeye Collection'
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, 1280, 960)

        objp = np.zeros((N_CORNERS, 3), np.float32)
        objp[:, :2] = np.mgrid[0:BOARD_PATTERN[0],
                               0:BOARD_PATTERN[1]].T.reshape(
            -1, 2) * SQUARE_MM

        display_cb = self._make_display_cb(win, coverage)

        status_msg_cn = '就绪，摆好姿态后按空格/回车采集'
        status_msg_en = 'Ready, press Space/Enter to capture'
        last_verify_time = time.time()

        while True:
            elapsed_min = (time.time() - last_verify_time) / 60.0
            if elapsed_min > VERIFY_INTERVAL_MIN and len(data) > 0:
                log(f"\n  ⏰ 已运行 {elapsed_min:.0f} 分钟，触发零位验证")
                self.verify_calibration(tolerance_deg=VERIFY_TOL_DEG)
                last_verify_time = time.time()
                status_msg_cn = '零位验证完成'
                status_msg_en = 'Calibration verified'

            ret, frame = self.cap.read()
            if not ret:
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = self.detect_board(gray)

            disp = self.build_main_display(
                frame, found, corners, coverage,
                status_msg_cn, status_msg_en)
            cv2.imshow(win, disp)
            key = cv2.waitKey(1) & 0xFF

            if key in (10, 13, 32):
                if not found:
                    status_msg_cn = '❌ 未检测到棋盘格，请重新摆放'
                    status_msg_en = 'Not detected, reposition board'
                    continue
                log(f"\n  ▶ 开始采集 ...")
                status_msg_cn = '⏳ 采集中...'
                status_msg_en = 'Capturing...'
                success, msg_cn, msg_en = self.do_capture(
                    corners, win, coverage, data, dataset,
                    objp, display_cb)
                status_msg_cn = msg_cn
                status_msg_en = msg_en
                if success:
                    last_verify_time = time.time()

            elif key == ord('v'):
                log(f"\n  ▶ 零位验证 ...")
                cv2.destroyWindow(win)
                self.verify_calibration()
                cv2.namedWindow(win, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(win, 1280, 960)
                status_msg_cn = '零位验证完成'
                status_msg_en = 'Calibration verified'
                last_verify_time = time.time()

            elif key == ord('d'):
                log(f"\n  ▶ 详细信息（共 {len(data)} 帧）：")
                for i, pi in enumerate(coverage.records):
                    log(f"    帧{i+1}: {pi['pose_type']:<10}  "
                        f"tilt={pi['tilt_deg']:5.1f}°  "
                        f"pos={pi.get('img_pos', '?')}")
                if len(data) > 0:
                    d = data[-1]
                    log(f"\n    最新帧 {d['label']}:")
                    log(f"      j1={d['joints_deg']['j1']:+.2f}°  "
                        f"j2={d['joints_deg']['j2']:+.2f}°  "
                        f"j3={d['joints_deg']['j3']:+.2f}°")
                    log(f"      j2_rt={d['j2_rt_deg']:+.3f}°  "
                        f"Δ={d['delta_rt_deg']:+.3f}°")
                status_msg_cn = '详细信息已打印到终端'
                status_msg_en = 'Details printed to terminal'

            elif key == ord('q'):
                break

        cv2.destroyAllWindows()


# ============================================================
# Dataset
# ============================================================
def load_dataset():
    if not os.path.exists(DATASET_FILE):
        return {
            'version': '1.0',
            'description': '关节角度-IMU 数据集',
            'created': time.time(),
            'imu_sign': IMU_SIGN,
            'entries': [],
        }
    try:
        return json.load(open(DATASET_FILE))
    except Exception:
        return {'version': '1.0', 'entries': []}


# ============================================================
# 主流程
# ============================================================
def main():
    global _log_fp
    _log_fp = open(LOG_FILE, 'w')

    log(f"\n{'='*72}")
    log(f"  手眼标定采集（实时相机预览）")
    log(f"{'='*72}")
    log(f"  手眼数据：{DATA_FILE}")
    log(f"  Dataset  ：{DATASET_FILE}")
    log(f"  IMU 初始化：{IMU_CAL_FILE}")

    coef_offline = load_offline_model()
    if coef_offline is None:
        log(f"⚠️ 离线模型不可用")
    else:
        log(f"✅ 离线模型加载")

    rclpy.init()
    try:
        node = HandeyeCollector(coef_offline)
    except Exception as e:
        log(f"❌ 初始化失败：{e}")
        rclpy.shutdown()
        return

    log(f"\n{'='*72}\n  1. IMU 初始化\n{'='*72}")
    if not node.calibrate_imu_zero_online():
        log("取消")
        rclpy.shutdown()
        return

    data = []
    if os.path.exists(DATA_FILE):
        try:
            data = json.load(open(DATA_FILE))
            log(f"\n已加载 {len(data)} 帧历史")
            if input("  清空重来？(y/n): ").strip().lower() == 'y':
                data = []
        except Exception:
            data = []

    dataset = load_dataset()
    log(f"已加载 {len(dataset['entries'])} 条 dataset")

    coverage = PoseCoverage()
    for d in data:
        if 'pose_info' in d:
            coverage.add(d['pose_info'])

    log(f"\n{'='*72}\n  2. 采集（相机实时显示）\n{'='*72}")
    log(f"  📷 看窗口画面，摆好姿态后按空格/回车采集")
    log(f"  🎯 底部进度条和引导告诉你下一步摆什么")
    log(f"  ⌨️  [空格/回车]=采集  [v]=验证  [d]=详情  [q]=退出")

    # ★ 使用 MultiThreadedExecutor 配合回调组隔离，避免与 RViz 竞争
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    # 在独立线程中 spin，主线程处理 GUI
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.interactive_loop(coverage, data, dataset)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    # 完成检查
    log(f"\n{'='*72}\n  3. 采集完成\n{'='*72}")
    if len(data) < 10:
        log(f"❌ 数据太少（{len(data)} 帧），至少 10")
        return

    log(f"  手眼数据 {len(data)} 帧")
    log(f"  Dataset  {len(dataset['entries'])} 条")

    log(f"\n  姿态覆盖：")
    for key in ['front', 'updown', 'leftright', 'roll', 'diagonal']:
        cfg = PoseCoverage.POSE_TYPES[key]
        cur = coverage.counts[key]
        need = cfg['need']
        mark = '✅' if cur >= need else '⚠️'
        log(f"    {cfg['sym']} {cfg['name']:<8} {cur}/{need} {mark}")

    status, missing = coverage.evaluate()
    if status == 'pass':
        log(f"\n  ✅ 所有姿态已覆盖")
    else:
        log(f"\n  ⚠️ 还缺 {len(missing)} 种姿态")

    j1s = [d['joints_enc_deg'][0] for d in data]
    j2s = [d['joints_enc_deg'][1] for d in data]
    log(f"\n  关节覆盖：")
    log(f"    j1 [{min(j1s):+.1f}, {max(j1s):+.1f}]°")
    log(f"    j2 [{min(j2s):+.1f}, {max(j2s):+.1f}]°")

    log(f"\n  → 下一步：python3 ~/ros2_ws/solve_handeye_rt.py")
    log(f"\n{'='*72}\n  完成\n{'='*72}")


if __name__ == '__main__':
    main()
