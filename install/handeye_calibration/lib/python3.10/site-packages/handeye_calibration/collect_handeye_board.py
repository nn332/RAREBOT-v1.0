#!/usr/bin/env python3
"""手眼标定采集 v7：键盘光标 + 流程优化"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Image, Imu
from moveit_msgs.srv import GetPositionFK
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')
import numpy as np
import math, time, json, cv2, yaml

DATA_FILE = os.path.expanduser('~/ros2_ws/handeye_board_data.json')
K_FILE = os.path.expanduser('~/ros2_ws/src/handeye_calibration/config/camera_params.yaml')
IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal.json')
SNAP_DIR = os.path.expanduser('~/ros2_ws/handeye_snapshots')

TOOL_T = np.array([-0.011790, -0.011140, -0.955610])
JOINT_ALL = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']

IMU_SIGN = -1.0
J2_OFF = 2.0
J1_SIN = 0.0
J1_COS = 0.0
J1J2_SIN = 3.13
J3_DEFORM = 0.0
J3_PHASE = 0.0
J5_AMP = 0.0

BOARD_COLS = 7
BOARD_ROWS = 11
SQUARE_MM = 20.0

USE_USB_CAM = True
USB_CAM_INDEX = 0
USB_W, USB_H = 1280, 720
IMAGE_TOPIC = '/camera/color/image_raw'

PREVIEW_WIN = 'Preview (q=采集 s=快照 ESC=退出)'
CLICK_WIN = 'click_tip (WASD/方向键移动, 回车=确认, ESC=取消)'
ZOOM_WIN = 'zoom (6x)'
IMU_TIMEOUT_SEC = 3.0

STAB_TOL_IMU = 0.10
STAB_TOL_JOINT = 0.10
STAB_WIN = 0.5
STAB_NEED = 2
STAB_TIMEOUT = 20.0
STAB_SETTLE = 1.5

# 方向键 keycode（兼容 Qt / X11 / 8-bit）
KEY_LEFT = {81, 65361, 2424832}
KEY_UP = {82, 65362, 2490368}
KEY_RIGHT = {83, 65363, 2555904}
KEY_DOWN = {84, 65364, 2621440}
KEY_ENTER = {10, 13, 65293}
KEY_ESC = {27, 65307}


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ])


def load_camera_K(path):
    if not os.path.exists(path):
        return None, None
    try:
        fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        if fs.isOpened():
            kn = fs.getNode('camera_matrix')
            dn = fs.getNode('dist_coeffs')
            if not kn.empty():
                K = kn.mat()
                dist = dn.mat().flatten() if not dn.empty() else np.zeros(5)
                fs.release()
                return K, dist
            fs.release()
    except Exception:
        pass
    with open(path, 'r') as f:
        d = yaml.safe_load(f)
    cm = d['camera_matrix']
    if isinstance(cm, dict) and 'data' in cm:
        K = np.array(cm['data'], dtype=np.float64).reshape(cm['rows'], cm['cols'])
    else:
        K = np.array(cm, dtype=np.float64).reshape(3, 3)
    dc = d.get('dist_coeffs', [0, 0, 0, 0, 0])
    if isinstance(dc, dict) and 'data' in dc:
        dist = np.array(dc['data'], dtype=np.float64).flatten()
    else:
        dist = np.array(dc, dtype=np.float64).flatten()
    return K, dist


def make_objp():
    objp = np.zeros((BOARD_COLS * BOARD_ROWS, 3), np.float32)
    objp[:, :2] = np.mgrid[0:BOARD_COLS, 0:BOARD_ROWS].T.reshape(-1, 2) * SQUARE_MM
    return objp


class Collector(Node):
    def __init__(self):
        super().__init__('handeye_board_collect')

        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        print("等待 /compute_fk ...")
        t0 = time.time()
        while time.time() - t0 < 30.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.fk_client.service_is_ready():
                print(f"✅ /compute_fk 就绪（{time.time()-t0:.1f}s）")
                break
        if not self.fk_client.service_is_ready():
            print(f"❌ 30s 内没发现 /compute_fk")
            print(f"   ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '未设置')}")
            raise RuntimeError("compute_fk 不可用")

        self.joints = None
        self.latest_img = None
        self.imu_raw_pitch = None
        self.imu_filtered_pitch = None
        self.imu_zero = None
        self.zero_phys = None
        self.imu_valid = False
        self.last_imu_time = 0.0

        self.bridge = None
        if not USE_USB_CAM:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
            self.create_subscription(Image, IMAGE_TOPIC, self.icb, 10)
            print(f"✅ 订阅 ROS 图像 {IMAGE_TOPIC}")

        self.create_subscription(JointState, '/joint_states', self.jcb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)

        if os.path.exists(IMU_CAL_FILE):
            try:
                cal = json.load(open(IMU_CAL_FILE))
                self.imu_zero = cal['imu_zero']
                self.zero_phys = cal['zero_phys']
                print(f"✅ IMU 标定：imu_zero={self.imu_zero:+.4f}°, "
                      f"zero_phys={self.zero_phys:+.4f}°")
            except Exception as e:
                print(f"⚠️ 读 imu_cal.json 失败：{e}")
        else:
            print(f"⚠️ 找不到 {IMU_CAL_FILE}，j2 将用纯编码器（不推荐）")

    def jcb(self, m): self.joints = m

    def icb(self, m):
        try:
            self.latest_img = self.bridge.imgmsg_to_cv2(m, 'bgr8')
        except Exception:
            self.latest_img = self.bridge.imgmsg_to_cv2(m, 'mono8')

    def imu_cb(self, msg):
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0*(q.w*q.y - q.z*q.x)))
        pd = math.degrees(math.asin(sp))
        self.imu_raw_pitch = pd
        if self.imu_filtered_pitch is None:
            self.imu_filtered_pitch = pd
        else:
            a = 0.05
            self.imu_filtered_pitch = (1-a)*self.imu_filtered_pitch + a*pd
        self.imu_valid = True
        self.last_imu_time = time.time()

    def is_imu_alive(self):
        return (self.imu_valid and self.imu_filtered_pitch is not None
                and (time.time() - self.last_imu_time) < IMU_TIMEOUT_SEC)

    def get_joints_rad(self):
        if self.joints is None: return None
        names = list(self.joints.name)
        pos = list(self.joints.position)
        return [pos[names.index(n)] if n in names else 0.0 for n in JOINT_ALL]

    def get_j2_phys_deg(self, n=20):
        if self.imu_zero is None or not self.is_imu_alive():
            return None
        vals = []
        for _ in range(n):
            rclpy.spin_once(self, timeout_sec=0.03)
            if self.imu_filtered_pitch is not None:
                vals.append(self.zero_phys + IMU_SIGN *
                            (self.imu_filtered_pitch - self.imu_zero))
        return float(np.mean(vals)) if vals else None

    def compute_corrected_q(self, q_raw_rad):
        j1_enc = math.degrees(q_raw_rad[0])
        j2_enc = math.degrees(q_raw_rad[1])
        j3_enc = math.degrees(q_raw_rad[2])
        j4_enc = math.degrees(q_raw_rad[3])
        j5_enc = math.degrees(q_raw_rad[4])

        j2_phys = self.get_j2_phys_deg(20)
        used_imu = j2_phys is not None
        if not used_imu:
            j2_phys = j2_enc
            print("  ⚠️ IMU 无数据，退回纯编码器 j2")

        s1 = math.sin(q_raw_rad[0])
        c1 = math.cos(q_raw_rad[0])
        s2 = math.sin(math.radians(j2_phys))
        j1j2 = J1J2_SIN * s1 * s2
        j1s = J1_SIN * s1
        j1c = J1_COS * c1
        j2_corr = j2_phys + J2_OFF - j1s - j1c - j1j2

        arm = j2_corr + j3_enc + J3_PHASE
        j3_deform = J3_DEFORM * math.sin(math.radians(arm))
        j3_corr = j3_enc + j3_deform

        j5_back = 0.0
        j5_corr = j5_enc
        if J5_AMP > 0 and abs(j5_enc) > 1e-6:
            j5_back = J5_AMP * (1 if j5_enc >= 0 else -1)
            j5_corr = j5_enc - j5_back

        q_corr = list(q_raw_rad)
        q_corr[1] = math.radians(j2_corr)
        q_corr[2] = math.radians(j3_corr)
        q_corr[4] = math.radians(j5_corr)

        info = {
            'used_imu': used_imu,
            'j1_enc': j1_enc, 'j2_enc': j2_enc, 'j3_enc': j3_enc,
            'j4_enc': j4_enc, 'j5_enc': j5_enc,
            'j1_corr': j1_enc, 'j2_corr': j2_corr, 'j3_corr': j3_corr,
            'j4_corr': j4_enc, 'j5_corr': j5_corr,
            'j2_phys': j2_phys,
            'imu_raw': self.imu_raw_pitch,
            'imu_filtered': self.imu_filtered_pitch,
            'imu_zero': self.imu_zero,
            'zero_phys': self.zero_phys,
            'j1j2_term': j1j2,
            'j5_backlash': j5_back,
        }
        return q_corr, info

    def fk_tip_base(self, q_corr_rad):
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = list(q_corr_rad)
        fut = self.fk_client.call_async(req)
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
        r = fut.result()
        if r is None or r.error_code.val != 1: return None
        pose = r.pose_stamped[0].pose
        p6 = np.array([pose.position.x, pose.position.y, pose.position.z])
        R6 = quat_to_R((pose.orientation.x, pose.orientation.y,
                        pose.orientation.z, pose.orientation.w))
        return R6 @ TOOL_T + p6


def detect_board(img, K, dist, objp):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(gray, (BOARD_COLS, BOARD_ROWS), flags)
    if not ok: return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
    ret, rvec, tvec = cv2.solvePnP(objp, corners, K, dist)
    if not ret: return None
    R, _ = cv2.Rodrigues(rvec)
    return {
        'corners': corners.reshape(-1, 2).astype(np.float32).tolist(),
        'rvec': rvec.flatten().tolist(),
        'tvec': tvec.flatten().tolist(),
        'R': R.tolist(),
    }


def wait_stable(node, timeout=STAB_TIMEOUT, tol_imu=STAB_TOL_IMU,
                tol_joint=STAB_TOL_JOINT, win=STAB_WIN, need=STAB_NEED,
                settle=STAB_SETTLE):
    t0 = time.time()
    while time.time() - t0 < settle:
        rclpy.spin_once(node, timeout_sec=0.05)
    t_start = time.time()
    good = 0
    last_imu = float('inf')
    last_joint = float('inf')
    while time.time() - t_start < timeout:
        imu_vals = []
        joint_vals = []
        t1 = time.time()
        while time.time() - t1 < win:
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.imu_filtered_pitch is not None:
                imu_vals.append(node.imu_filtered_pitch)
            j = node.get_joints_rad()
            if j is not None:
                joint_vals.append(j)
        if len(imu_vals) < 5 or len(joint_vals) < 5:
            good = 0; continue
        imu_rng = max(imu_vals) - min(imu_vals)
        jr = 0.0
        for k in range(5):
            col = [v[k] for v in joint_vals]
            jr = max(jr, max(col) - min(col))
        jr_deg = math.degrees(jr)
        last_imu = imu_rng
        last_joint = jr_deg
        if imu_rng <= tol_imu and jr_deg <= tol_joint:
            good += 1
            if good >= need:
                return True, time.time() - t_start, imu_rng, jr_deg
        else:
            good = 0
    return False, time.time() - t_start, last_imu, last_joint


def click_tip_with_zoom(node, img, board):
    """键盘控制光标点尖点（6× 放大 + 中心红圈标记）
    操作：
      WASD/方向键   = 1px 移动
      大写 WASD     = 10px 快速移动
      , .           = X 方向 0.1px 微调
      ; '           = Y 方向 0.1px 微调
      回车          = 确认
      ESC           = 取消
    """
    corners_f32 = np.array(board['corners'], dtype=np.float32).reshape(-1, 1, 2)
    base_img = img.copy()
    cv2.drawChessboardCorners(base_img, (BOARD_COLS, BOARD_ROWS),
                              corners_f32, True)

    h, w = img.shape[:2]
    corners_flat = corners_f32.reshape(-1, 2)
    cx = float(np.mean(corners_flat[:, 0]))
    cy = float(np.mean(corners_flat[:, 1]))
    if not (0 <= cx < w and 0 <= cy < h):
        cx, cy = w / 2.0, h / 2.0

    cv2.namedWindow(CLICK_WIN, cv2.WINDOW_NORMAL)
    cv2.namedWindow(ZOOM_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(CLICK_WIN, 1600, 900)
    cv2.resizeWindow(ZOOM_WIN, 500, 500)

    ZOOM = 6
    CROP_HALF = 40  # 6× 下，放大后显示 ±40px 的区域 ≈ 480×480

    while True:
        rclpy.spin_once(node, timeout_sec=0.001)

        cxi, cyi = int(round(cx)), int(round(cy))

        # ===== 主窗口：光标十字 + 圆圈 =====
        display = base_img.copy()
        cv2.line(display, (cxi, 0), (cxi, h), (0, 255, 255), 1)
        cv2.line(display, (0, cyi), (w, cyi), (0, 255, 255), 1)
        cv2.circle(display, (cxi, cyi), 14, (0, 0, 255), 2)
        cv2.putText(display, f"({cx:.2f}, {cy:.2f})",
                    (cxi + 18, max(cyi - 15, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(display,
                    "WASD/方向=1px  大写=10px  ,/.';=0.1px  回车确认  ESC取消",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        cv2.imshow(CLICK_WIN, display)

        # ===== 放大镜：6× + 中心红圈 + 十字 =====
        x1 = max(0, cxi - CROP_HALF)
        y1 = max(0, cyi - CROP_HALF)
        x2 = min(w, x1 + CROP_HALF * 2)
        y2 = min(h, y1 + CROP_HALF * 2)
        crop = img[y1:y2, x1:x2]
        if crop.size > 0:
            zoom = cv2.resize(crop, None, fx=ZOOM, fy=ZOOM,
                              interpolation=cv2.INTER_NEAREST)
            zc = (zoom.shape[1] // 2, zoom.shape[0] // 2)

            # 十字贯穿
            cv2.line(zoom, (zc[0], 0), (zc[0], zoom.shape[0]),
                     (0, 0, 255), 1)
            cv2.line(zoom, (0, zc[1]), (zoom.shape[1], zc[1]),
                     (0, 0, 255), 1)

            # 醒目红圈（半径大一些，6× 下更明显）
            cv2.circle(zoom, zc, 24, (0, 0, 255), 2)
            cv2.circle(zoom, zc, 6, (0, 0, 255), 1)
            # 中心点
            cv2.circle(zoom, zc, 2, (0, 0, 255), -1)

            cv2.putText(zoom, "CURSOR", (5, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
            cv2.putText(zoom, f"({cx:.2f},{cy:.2f})",
                        (5, zoom.shape[0] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
            cv2.imshow(ZOOM_WIN, zoom)

        k = cv2.waitKeyEx(30)
        if k == -1:
            continue

        if k in KEY_ESC:
            cv2.destroyWindow(CLICK_WIN)
            cv2.destroyWindow(ZOOM_WIN)
            return None
        if k in KEY_ENTER:
            cv2.destroyWindow(CLICK_WIN)
            cv2.destroyWindow(ZOOM_WIN)
            return (float(cx), float(cy))

        if k in KEY_LEFT or k == ord('a'):
            cx = max(0.0, cx - 1.0)
        elif k in KEY_RIGHT or k == ord('d'):
            cx = min(float(w - 1), cx + 1.0)
        elif k in KEY_UP or k == ord('w'):
            cy = max(0.0, cy - 1.0)
        elif k in KEY_DOWN or k == ord('s'):
            cy = min(float(h - 1), cy + 1.0)
        elif k == ord('A'):
            cx = max(0.0, cx - 10.0)
        elif k == ord('D'):
            cx = min(float(w - 1), cx + 10.0)
        elif k == ord('W'):
            cy = max(0.0, cy - 10.0)
        elif k == ord('S'):
            cy = min(float(h - 1), cy + 10.0)
        elif k == ord(','):
            cx = max(0.0, cx - 0.1)
        elif k == ord('.'):
            cx = min(float(w - 1), cx + 0.1)
        elif k == ord(';'):
            cy = max(0.0, cy - 0.1)
        elif k == ord("'"):
            cy = min(float(h - 1), cy + 0.1)
def preview_loop(cap, node, K, dist, objp):
    """预览：q=进入采集，s=快照，ESC=退出"""
    print("\n实时预览：q=采集  s=快照  ESC=退出")
    cv2.namedWindow(PREVIEW_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(PREVIEW_WIN, 1600, 900)
    while True:
        if cap is not None:
            ok, frame = cap.read()
            if not ok: continue
            rclpy.spin_once(node, timeout_sec=0.001)
        else:
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.latest_img is None: continue
            frame = node.latest_img.copy()

        display = frame.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ok_b, corners = cv2.findChessboardCorners(
            gray, (BOARD_COLS, BOARD_ROWS),
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok_b:
            cv2.drawChessboardCorners(display, (BOARD_COLS, BOARD_ROWS),
                                      corners.astype(np.float32), True)
            cv2.putText(display, "BOARD OK", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        else:
            cv2.putText(display, "NO BOARD", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

        if node.is_imu_alive():
            cv2.putText(display, f"IMU {node.imu_filtered_pitch:+.2f}",
                        (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        else:
            cv2.putText(display, "IMU NO DATA", (10, 110),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(display, "q=采集 s=快照 ESC=退出", (10, 70),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.imshow(PREVIEW_WIN, display)
        k = cv2.waitKey(10) & 0xFF
        if k == ord('q'):
            cv2.destroyWindow(PREVIEW_WIN)
            return 'collect'
        if k == 27:
            cv2.destroyWindow(PREVIEW_WIN)
            return 'quit'
        if k == ord('s'):
            os.makedirs(SNAP_DIR, exist_ok=True)
            snap = os.path.join(SNAP_DIR, f'preview_{int(time.time())}.png')
            cv2.imwrite(snap, frame)
            print(f"  快照 {snap}")


def main():
    rclpy.init()
    node = Collector()
    K, dist = load_camera_K(K_FILE)
    if K is None:
        print(f"❌ 找不到 {K_FILE}")
        rclpy.shutdown(); return
    print(f"✅ 内参加载")
    objp = make_objp()
    print(f"棋盘格 {BOARD_COLS}×{BOARD_ROWS} 内角点，方格 {SQUARE_MM}mm")

    usb_cap = None
    if USE_USB_CAM:
        usb_cap = cv2.VideoCapture(USB_CAM_INDEX)
        usb_cap.set(cv2.CAP_PROP_FRAME_WIDTH, USB_W)
        usb_cap.set(cv2.CAP_PROP_FRAME_HEIGHT, USB_H)
        if not usb_cap.isOpened():
            print(f"❌ 无法打开 USB 相机 {USB_CAM_INDEX}")
            rclpy.shutdown(); return
        print(f"✅ USB 相机 {USB_CAM_INDEX} 已打开")

    print("等待 /joint_states 和 /imu/data ...")
    t0 = time.time()
    while time.time() - t0 < 15:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.joints is not None and node.is_imu_alive():
            break
    if node.joints is None:
        print("❌ /joint_states 未就绪")
        if usb_cap is not None: usb_cap.release()
        rclpy.shutdown(); return
    if not node.is_imu_alive():
        print("⚠️ /imu/data 未就绪，将退回纯编码器 j2（不推荐）")
    else:
        print("✅ /joint_states + /imu/data OK")
        time.sleep(1.0)

    data = []
    if os.path.exists(DATA_FILE):
        data = json.load(open(DATA_FILE))
        print(f"已加载 {len(data)} 点")

    while True:
        action = preview_loop(usb_cap, node, K, dist, objp)
        if action == 'quit':
            break

        n = len(data)
        print(f"\n{'='*60}\n第 {n+1} 点采集\n{'='*60}")

        time.sleep(0.3)
        img = None
        if usb_cap is not None:
            for _ in range(5):
                ok, f = usb_cap.read()
                if ok: img = f
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=0.02)
        else:
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.05)
                if node.latest_img is not None:
                    img = node.latest_img.copy(); break
        if img is None:
            print("  ⚠️ 无图像，返回预览")
            continue

        board = detect_board(img, K, dist, objp)
        if board is None:
            print("  ⚠️ 棋盘格检测失败，返回预览（调好位置再按 q）")
            os.makedirs(SNAP_DIR, exist_ok=True)
            cv2.imwrite(os.path.join(SNAP_DIR, f'fail_board_{n+1}.png'), img)
            continue

        pix = click_tip_with_zoom(node, img, board)
        if pix is None:
            print("  取消，返回预览")
            continue

        print(f"  检查稳定性（settle={STAB_SETTLE}s，"
              f"tol_imu={STAB_TOL_IMU}°，tol_joint={STAB_TOL_JOINT}°，"
              f"{STAB_NEED}×{STAB_WIN}s，最长 {STAB_TIMEOUT}s）...")
        ok_stab, el, imu_r, joint_r = wait_stable(node)
        if not ok_stab:
            print(f"  ⚠️ {el:.1f}s 内未稳定：IMU range={imu_r:.4f}°，"
                  f"关节 range={joint_r:.4f}°")
            ans = input("    a=强制记录 / r=重采本点 / q=结束: ").strip().lower()
            if ans == 'r': continue
            if ans == 'q': break
            if ans != 'a': continue
        else:
            print(f"  ✅ 稳定：{el:.1f}s，IMU range={imu_r:.4f}°，"
                  f"关节 range={joint_r:.4f}°")

        q_raw = node.get_joints_rad()
        if q_raw is None:
            print("  ⚠️ 无 joint_states"); continue
        q_corr, info = node.compute_corrected_q(q_raw)
        p_tip = node.fk_tip_base(q_corr)
        if p_tip is None:
            print("  ⚠️ FK 失败"); continue

        print(f"  j2_enc={info['j2_enc']:+.2f}°  j2_phys={info['j2_phys']:+.2f}°  "
              f"j2_corr={info['j2_corr']:+.2f}°  "
              f"(IMU {'✅' if info['used_imu'] else '❌'})")
        print(f"  像素=({pix[0]:.1f},{pix[1]:.1f})  "
              f"base=({p_tip[0]*1000:.1f},{p_tip[1]*1000:.1f},{p_tip[2]*1000:.1f})mm")

        os.makedirs(SNAP_DIR, exist_ok=True)
        snap_img = img.copy()
        snap_img_corners = np.array(board['corners'], dtype=np.float32).reshape(-1, 1, 2)
        cv2.drawChessboardCorners(snap_img, (BOARD_COLS, BOARD_ROWS),
                                  snap_img_corners, True)
        cv2.circle(snap_img, (int(pix[0]), int(pix[1])), 8, (0, 255, 0), 2)
        cv2.putText(snap_img, f"#{n+1} pix=({pix[0]:.0f},{pix[1]:.0f})",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        snap_path = os.path.join(SNAP_DIR, f'pt_{n+1:02d}.png')
        cv2.imwrite(snap_path, snap_img)
        print(f"  快照 {snap_path}")

        data.append({
            'tip_pixel': list(pix),
            'tip_base': p_tip.tolist(),
            'j1_enc_raw': info['j1_enc'], 'j2_enc_raw': info['j2_enc'],
            'j3_enc_raw': info['j3_enc'], 'j4_enc_raw': info['j4_enc'],
            'j5_enc_raw': info['j5_enc'],
            'j1_enc_corr': info['j1_corr'], 'j2_enc_corr': info['j2_corr'],
            'j3_enc_corr': info['j3_corr'], 'j4_enc_corr': info['j4_corr'],
            'j5_enc_corr': info['j5_corr'],
            'imu_raw': info['imu_raw'], 'imu_filtered': info['imu_filtered'],
            'j2_phys': info['j2_phys'], 'j1j2_term': info['j1j2_term'],
            'imu_zero': info['imu_zero'], 'zero_phys': info['zero_phys'],
            'used_imu': info['used_imu'],
            'stab_imu_range': imu_r, 'stab_joint_range': joint_r,
            'stab_ok': ok_stab,
            'board_rvec': board['rvec'], 'board_tvec': board['tvec'],
            'board_R': board['R'], 'board_corners': board['corners'],
            'snapshot': snap_path,
        })
        json.dump(data, open(DATA_FILE, 'w'), indent=2)
        print(f"  ✅ 已保存（{len(data)} 点）")

    if usb_cap is not None: usb_cap.release()
    print(f"\n采集结束，{len(data)} 点，数据在 {DATA_FILE}")
    print(f"快照目录：{SNAP_DIR}")
    rclpy.shutdown()


if __name__ == '__main__':
    main()
