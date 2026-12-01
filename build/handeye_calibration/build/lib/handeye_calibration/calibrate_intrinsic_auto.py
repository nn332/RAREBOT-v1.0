#!/usr/bin/env python3
"""内参标定：自动定时抓拍 + 事后筛选 + 标定
棋盘格 7×11 内角点，方格 30mm（卡尺实测）
操作：
  抓拍阶段：手持棋盘格在相机前移动，程序每 1.5s 自动抓一张
          覆盖图像四角+中心+不同倾斜，拍 20~30 张后按 q
  筛选阶段：逐张显示，k=保留 d=删除 a=全保留剩余 q=结束筛选
  标定阶段：自动计算，输出 yaml
"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')
import cv2
import numpy as np
import yaml
import time

# ===== 参数 =====
BOARD_COLS = 7
BOARD_ROWS = 11
SQUARE_MM = 30.0

USB_IDX = 0
W, H = 1280, 720

CAPTURE_INTERVAL = 1.5    # 自动抓拍间隔（秒）
MIN_BLUR = 80.0           # 拉普拉斯方差阈值，低于此值判为模糊跳过

TS = time.strftime('%Y%m%d_%H%M%S')
SESSION_DIR = os.path.expanduser(f'~/ros2_ws/intrinsic_session_{TS}')
RAW_DIR = os.path.join(SESSION_DIR, 'raw')
OUT_YAML = os.path.expanduser(f'~/ros2_ws/camera_intrinsic_{TS}.yaml')
os.makedirs(RAW_DIR, exist_ok=True)

CAP_WIN = '抓拍 (q=结束抓拍)'
FILT_WIN = '筛选 (k=保留 d=删除 a=全保留 q=结束)'


def detect(gray):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(gray, (BOARD_COLS, BOARD_ROWS), flags)
    if not ok:
        return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)


def capture_phase(cap):
    objp = np.zeros((BOARD_COLS * BOARD_ROWS, 3), np.float32)
    objp[:, :2] = np.mgrid[0:BOARD_COLS, 0:BOARD_ROWS].T.reshape(-1, 2) * SQUARE_MM

    captured = []   # list of dict: {'img_path', 'corners', 'blur'}
    last_t = 0.0

    print(f"\n{'='*60}\n  抓拍阶段\n{'='*60}")
    print(f"每 {CAPTURE_INTERVAL}s 自动抓一张，检测到棋盘格且不模糊才存")
    print(f"目标：覆盖图像 四角+中心，每处倾斜 ±20°，拍 20~30 张")
    print(f"按 q 结束抓拍进入筛选\n")

    cv2.namedWindow(CAP_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(CAP_WIN, 1400, 800)

    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        display = frame.copy()

        corners = detect(gray)
        blur = float(cv2.Laplacian(gray, cv2.CV_64F).var())

        now = time.time()
        can_capture = (now - last_t) >= CAPTURE_INTERVAL

        if corners is not None:
            cv2.drawChessboardCorners(display, (BOARD_COLS, BOARD_ROWS),
                                      corners, True)
            status = "BOARD OK"
            color = (0, 255, 0)
        else:
            status = "NO BOARD"
            color = (0, 0, 255)

        # 自动抓拍
        if corners is not None and can_capture:
            if blur < MIN_BLUR:
                note = f"模糊跳过 blur={blur:.0f}"
            else:
                idx = len(captured) + 1
                img_path = os.path.join(RAW_DIR, f'raw_{idx:03d}.png')
                cv2.imwrite(img_path, frame)
                captured.append({
                    'img_path': img_path,
                    'corners': corners.copy(),
                    'blur': blur,
                })
                last_t = now
                note = f"✅ 抓拍 #{idx}  blur={blur:.0f}"

            cv2.putText(display, note, (10, H - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        cv2.putText(display, status, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)
        cv2.putText(display, f"已拍 {len(captured)} 张   blur={blur:.0f}   "
                             f"q=结束抓拍",
                    (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 0), 2)
        cv2.imshow(CAP_WIN, display)

        if cv2.waitKey(10) & 0xFF == ord('q'):
            break

    cv2.destroyWindow(CAP_WIN)
    return captured, objp


def filter_phase(captured):
    print(f"\n{'='*60}\n  筛选阶段（共 {len(captured)} 张）\n{'='*60}")
    print("k=保留  d=删除  a=全保留剩余  q=结束筛选")
    print("建议：保留覆盖四角+中心+不同倾斜的，删除重复位置和边缘/模糊的\n")

    cv2.namedWindow(FILT_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(FILT_WIN, 1200, 700)

    kept = []
    n = len(captured)
    i = 0
    auto_keep = False

    while i < n:
        if auto_keep:
            kept.append(captured[i])
            i += 1
            continue

        c = captured[i]
        img = cv2.imread(c['img_path'])
        if img is None:
            i += 1
            continue
        display = img.copy()
        cv2.drawChessboardCorners(display, (BOARD_COLS, BOARD_ROWS),
                                  c['corners'], True)
        cv2.putText(display, f"[{i+1}/{n}]  blur={c['blur']:.0f}  "
                             f"k=保留  d=删除  a=全保留  q=结束",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 0), 2)
        cv2.putText(display, f"已保留 {len(kept)}",
                    (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 0), 2)
        cv2.imshow(FILT_WIN, display)

        key = cv2.waitKey(0) & 0xFF
        if key == ord('k'):
            kept.append(c)
            print(f"  保留 #{i+1}")
            i += 1
        elif key == ord('d'):
            print(f"  删除 #{i+1}")
            i += 1
        elif key == ord('a'):
            auto_keep = True
            print(f"  剩余全保留")
        elif key == ord('q'):
            break

    cv2.destroyWindow(FILT_WIN)
    print(f"\n筛选完成：保留 {len(kept)}/{n}")
    return kept


def calibrate_phase(kept, objp):
    print(f"\n{'='*60}\n  标定阶段（{len(kept)} 帧）\n{'='*60}")

    if len(kept) < 8:
        print(f"❌ 保留帧太少（{len(kept)}），至少 8 帧")
        return None

    objpoints = [objp for _ in kept]
    imgpoints = [c['corners'] for c in kept]

    ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, (W, H), None, None)

    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    fov_x = 2 * np.degrees(np.arctan(W / (2 * fx)))
    fov_y = 2 * np.degrees(np.arctan(H / (2 * fy)))

    print(f"  重投影 RMSE = {ret:.4f}px  "
          f"({'✅ 好' if ret < 0.5 else '⚠️ 偏高' if ret < 1.0 else '❌ 差'})")
    print(f"\n  fx = {fx:.2f}")
    print(f"  fy = {fy:.2f}")
    print(f"  cx = {cx:.2f}")
    print(f"  cy = {cy:.2f}")
    print(f"  畸变 = {dist.flatten()}")
    print(f"\n  fx/fy 差 = {abs(fx - fy) / fx * 100:.2f}%  "
          f"({'✅' if abs(fx - fy) / fx < 0.05 else '⚠️'})")
    print(f"  cx vs W/2 = {abs(cx - W/2):.1f}px  "
          f"({'✅' if abs(cx - W/2) < 50 else '⚠️'})")
    print(f"  cy vs H/2 = {abs(cy - H/2):.1f}px  "
          f"({'✅' if abs(cy - H/2) < 50 else '⚠️'})")
    print(f"\n  水平 FOV ≈ {fov_x:.1f}°")
    print(f"  垂直 FOV ≈ {fov_y:.1f}°")

    # 提示
    if ret > 1.0:
        print(f"\n  ⚠️ RMSE 偏高，可能原因：")
        print(f"     - 保留帧覆盖不够（需四角+中心+倾斜）")
        print(f"     - 有模糊或离群帧")
    if abs(fx - fy) / fx > 0.05:
        print(f"\n  ⚠️ fx 和 fy 差 >5%，可能棋盘格倾斜角度不够")

    # 保存
    result = {
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': K.flatten().tolist()},
        'dist_coeffs': {'rows': 1, 'cols': 5, 'data': dist.flatten().tolist()},
        'image_width': W,
        'image_height': H,
        'board_cols': BOARD_COLS,
        'board_rows': BOARD_ROWS,
        'square_mm': SQUARE_MM,
        'reproj_rmse': float(ret),
        'n_frames_used': len(kept),
        'fov_x_deg': float(fov_x),
        'fov_y_deg': float(fov_y),
    }
    with open(OUT_YAML, 'w') as f:
        yaml.dump(result, f)
    print(f"\n已保存：{OUT_YAML}")

    # 打印可直接粘贴的 Python
    print(f"\n{'='*60}\n  可直接粘贴到采集/解算脚本\n{'='*60}")
    print(f"K = np.array([")
    print(f"    [{fx:.6f}, 0.0, {cx:.6f}],")
    print(f"    [0.0, {fy:.6f}, {cy:.6f}],")
    print(f"    [0.0, 0.0, 1.0]")
    print(f"], dtype=np.float64)")
    print(f"DIST = np.array([{', '.join(f'{v:.8f}' for v in dist.flatten())}],")
    print(f"                dtype=np.float64)")

    return K, dist, ret


def main():
    cap = cv2.VideoCapture(USB_IDX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    if not cap.isOpened():
        print(f"❌ 无法打开 USB 相机 {USB_IDX}")
        return

    ok, frame = cap.read()
    if not ok:
        print("❌ 读帧失败")
        return
    h, w = frame.shape[:2]
    print(f"✅ 相机实际分辨率：{w}×{h}")
    if abs(w - W) > 10 or abs(h - H) > 10:
        print(f"⚠️ 实际不是 {W}×{H}")

    captured, objp = capture_phase(cap)
    cap.release()

    if len(captured) < 8:
        print(f"\n❌ 只抓拍了 {len(captured)} 张，太少")
        return

    kept = filter_phase(captured)
    if len(kept) < 8:
        print(f"\n❌ 筛选后只剩 {len(kept)} 张，太少")
        return

    calibrate_phase(kept, objp)
    print(f"\n原始图片：{RAW_DIR}")
    print(f"会话目录：{SESSION_DIR}")


if __name__ == '__main__':
    main()
