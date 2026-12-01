#!/usr/bin/env python3
import cv2
import numpy as np
import os
import yaml

# 棋盘格参数
PATTERN_SIZE = (7, 11)  # 内角点数（列, 行）
SQUARE_SIZE = 20.0      # 方格边长（毫米）

# 采集参数
TARGET_PER_REGION = 5   # 每个区域目标采集数
GRID_ROWS = 3
GRID_COLS = 3

# 全局变量
mouse_click = False
click_type = None
click_x, click_y = 0, 0

# 区域统计
region_counts = np.zeros((GRID_ROWS, GRID_COLS), dtype=int)
total_saved = 0
all_objpoints = []
all_imgpoints = []

def mouse_callback(event, x, y, flags, param):
    global mouse_click, click_type, click_x, click_y
    if event == cv2.EVENT_LBUTTONDOWN:
        mouse_click = True
        click_type = 'left'
        click_x, click_y = x, y
    elif event == cv2.EVENT_RBUTTONDOWN:
        mouse_click = True
        click_type = 'right'
        click_x, click_y = x, y

def get_region(x, y, w, h):
    """根据图像坐标确定落在哪个区域 (0..GRID_COLS-1, 0..GRID_ROWS-1)"""
    col = int(x / w * GRID_COLS)
    row = int(y / h * GRID_ROWS)
    col = min(col, GRID_COLS-1)
    row = min(row, GRID_ROWS-1)
    return row, col

def draw_grid_and_counts(display, w, h):
    """在图像上绘制网格和区域计数"""
    for r in range(GRID_ROWS):
        for c in range(GRID_COLS):
            x1 = int(c * w / GRID_COLS)
            y1 = int(r * h / GRID_ROWS)
            x2 = int((c+1) * w / GRID_COLS)
            y2 = int((r+1) * h / GRID_ROWS)
            cv2.rectangle(display, (x1, y1), (x2, y2), (100,100,100), 1)
            count = region_counts[r, c]
            status = "✓" if count >= TARGET_PER_REGION else str(count)
            cv2.putText(display, status, (x1+5, y1+20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255) if count >= TARGET_PER_REGION else (200,200,200), 1)

def check_quality(corners, img_shape):
    """简单的质量检查：角点是否接近图像边缘（太边缘则不稳定）"""
    # 检查角点是否靠近边界（前5%或后5%）
    h, w = img_shape[:2]
    margin = 0.05
    for pt in corners.reshape(-1,2):
        x, y = pt[0], pt[1]
        if x < margin*w or x > (1-margin)*w or y < margin*h or y > (1-margin)*h:
            return False
    return True

def main():
    global mouse_click, click_type, total_saved, region_counts, all_objpoints, all_imgpoints
    
    print("="*60)
    print("相机内参标定工具 (OpenCV) - 优化版")
    print(f"棋盘格: {PATTERN_SIZE[0]}x{PATTERN_SIZE[1]} 内角点, 边长: {SQUARE_SIZE}mm")
    print(f"目标: 每个区域至少 {TARGET_PER_REGION} 张有效图像 (3x3网格)")
    print("鼠标左键: 采集（自动质量筛选），鼠标右键: 退出计算")
    print("="*60)
    
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("无法打开摄像头")
        return
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    
    # 准备3D点
    objp = np.zeros((PATTERN_SIZE[0]*PATTERN_SIZE[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:PATTERN_SIZE[0], 0:PATTERN_SIZE[1]].T.reshape(-1, 2)
    objp *= SQUARE_SIZE
    
    cv2.namedWindow("Calibration", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Calibration", 960, 540)
    cv2.setMouseCallback("Calibration", mouse_callback)
    
    print("\n请操作：左键采集（需检测到棋盘格且质量合格），右键退出计算")
    print("黄色数字表示该区域已达标，灰色表示还需采集数量")
    
    while True:
        ret, frame = cap.read()
        if not ret:
            break
        display = frame.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape
        
        ret_corners, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, None)
        
        if ret_corners:
            cv2.drawChessboardCorners(display, PATTERN_SIZE, corners, ret_corners)
            # 计算角点中心
            center_x = np.mean(corners[:,0,0])
            center_y = np.mean(corners[:,0,1])
            row, col = get_region(center_x, center_y, w, h)
            cv2.putText(display, f"Region: ({row+1},{col+1})", (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,0), 2)
        else:
            cv2.putText(display, "NOT DETECTED", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0,0,255), 2)
        
        # 绘制网格和计数
        draw_grid_and_counts(display, w, h)
        cv2.putText(display, f"Saved: {total_saved}", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,0), 2)
        cv2.imshow("Calibration", display)
        
        if mouse_click:
            if click_type == 'left':
                if ret_corners:
                    # 质量检查：角点不要太靠边缘
                    if check_quality(corners, gray.shape):
                        # 检查该区域是否已达标
                        if region_counts[row, col] < TARGET_PER_REGION:
                            # 亚像素精炼
                            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
                            corners_sub = cv2.cornerSubPix(gray, corners, (11,11), (-1,-1), criteria)
                            all_objpoints.append(objp)
                            all_imgpoints.append(corners_sub)
                            region_counts[row, col] += 1
                            total_saved += 1
                            print(f"✅ 采集成功，区域({row+1},{col+1}) 累计 {region_counts[row, col]}")
                            # 检查是否所有区域都达标
                            if np.all(region_counts >= TARGET_PER_REGION):
                                print("🎉 所有区域均已达标！自动退出计算...")
                                cap.release()
                                cv2.destroyAllWindows()
                                break
                        else:
                            print(f"⚠️ 区域({row+1},{col+1})已达标，请移动棋盘格到其他区域")
                    else:
                        print("⚠️ 棋盘格太靠近图像边缘，请移至中心区域")
                else:
                    print("⚠️ 未检测到棋盘格")
                mouse_click = False
            elif click_type == 'right':
                print("用户右键退出，准备计算...")
                break
        
        cv2.waitKey(10)
    
    cap.release()
    cv2.destroyAllWindows()
    
    if len(all_objpoints) < 15:
        print(f"有效数据 {len(all_objpoints)} 组，至少需要15组。")
        return
    
    print(f"\n开始标定，共 {len(all_objpoints)} 组数据...")
    ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        all_objpoints, all_imgpoints, gray.shape[::-1], None, None
    )
    
    if ret:
        print("="*60)
        print("标定成功！")
        print(f"相机矩阵:\n{camera_matrix}")
        print(f"畸变系数:\n{dist_coeffs}")
        print(f"重投影误差: {ret:.4f} 像素")
        print("="*60)
        # 保存结果
        result = {
            'camera_matrix': {'rows': 3, 'cols': 3, 'data': camera_matrix.flatten().tolist()},
            'dist_coeffs': {'rows': 1, 'cols': 5, 'data': dist_coeffs.flatten().tolist()}
        }
        output_path = os.path.expanduser('~/camera_calib_result.yaml')
        with open(output_path, 'w') as f:
            yaml.dump(result, f)
        print(f"结果已保存到 {output_path}")
    else:
        print("标定失败")

if __name__ == '__main__':
    main()
