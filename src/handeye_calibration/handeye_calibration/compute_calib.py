#!/usr/bin/env python3
import cv2
import numpy as np
import json
import os
import yaml
from itertools import product

def main():
    data_path = os.path.expanduser('~/handeye_data.json')
    if not os.path.exists(data_path):
        print(f"错误: 未找到数据文件 {data_path}")
        return
    
    with open(data_path, 'r') as f:
        data = json.load(f)
    
    count = len(data['R_gripper2base'])
    print(f"加载数据: {count} 组")
    
    R_gripper2base = [np.array(R) for R in data['R_gripper2base']]
    t_gripper2base = [np.array(t) for t in data['t_gripper2base']]
    R_board2cam_orig = [np.array(R) for R in data['R_board2cam']]
    t_board2cam_orig = [np.array(t) for t in data['t_board2cam']]
    
    # ===== 固定平移量：实际短杆长度 730mm =====
    d_end = np.array([0.0, 0.0, -730.0], dtype=np.float64)
    print(f"\n固定平移: {d_end} mm")
    print(f"实际相机位置 (参考): (100, 200, -100) mm\n")
    
    # ===== 生成所有候选旋转组合 =====
    angles = [-np.pi, -np.pi/2, 0, np.pi/2, np.pi]
    candidates = []
    
    # 单轴旋转
    for ax in ['x', 'y', 'z']:
        for ang in angles:
            rvec = np.zeros(3, dtype=np.float64)
            if ax == 'x':
                rvec[0] = ang
            elif ax == 'y':
                rvec[1] = ang
            else:
                rvec[2] = ang
            candidates.append((f"{ax.upper()} {np.degrees(ang):.0f}°", rvec))
    
    # 双轴组合（关键）
    key_angles = [-np.pi/2, 0, np.pi/2]
    for a1 in key_angles:
        for a2 in key_angles:
            rvec = np.array([a1, a2, 0.0], dtype=np.float64)
            candidates.append((f"X {np.degrees(a1):.0f}° Y {np.degrees(a2):.0f}°", rvec))
            rvec = np.array([a1, 0.0, a2], dtype=np.float64)
            candidates.append((f"X {np.degrees(a1):.0f}° Z {np.degrees(a2):.0f}°", rvec))
            rvec = np.array([0.0, a1, a2], dtype=np.float64)
            candidates.append((f"Y {np.degrees(a1):.0f}° Z {np.degrees(a2):.0f}°", rvec))
    
    actual = np.array([100, 200, -100], dtype=np.float64)
    all_results = []
    
    print(f"测试 {len(candidates)} 种旋转组合...\n")
    
    for name, rvec in candidates:
        R_comp = cv2.Rodrigues(rvec)[0]
        R_board2cam_comp = []
        t_board2cam_comp = []
        
        for R, t in zip(R_board2cam_orig, t_board2cam_orig):
            R_new = R_comp @ R
            t_new = t + R @ d_end
            R_board2cam_comp.append(R_new)
            t_board2cam_comp.append(t_new)
        
        try:
            R_cam2base, t_cam2base = cv2.calibrateHandEye(
                R_gripper2base, t_gripper2base,
                R_board2cam_comp, t_board2cam_comp,
                method=cv2.CALIB_HAND_EYE_TSAI
            )
            t_vec = t_cam2base.flatten()
            error = np.linalg.norm(t_vec - actual)
            all_results.append((name, t_vec, error, rvec, R_cam2base))
        except Exception as e:
            print(f"  跳过 {name}: {e}")
    
    # 按误差升序排序
    all_results.sort(key=lambda x: x[2])
    
    # 输出所有结果
    print("="*90)
    print(f"{'排名':<4} {'旋转组合':<20} {'X (mm)':<10} {'Y (mm)':<10} {'Z (mm)':<10} {'误差 (mm)':<10}")
    print("="*90)
    for idx, (name, t_vec, error, _, _) in enumerate(all_results, 1):
        print(f"{idx:<4} {name:<20} {t_vec[0]:<10.1f} {t_vec[1]:<10.1f} {t_vec[2]:<10.1f} {error:<10.2f}")
    print("="*90)
    
    # 最佳结果
    if all_results:
        best_name, best_t, best_error, best_rvec, best_R = all_results[0]
        print(f"\n✅ 最佳旋转组合: {best_name}")
        print(f"   平移向量: {best_t}")
        print(f"   误差: {best_error:.2f} mm")
        
        T_cam2base = np.eye(4)
        T_cam2base[:3, :3] = best_R
        T_cam2base[:3, 3] = best_t
        
        np.savez(os.path.expanduser('~/handeye_result.npz'), 
                 R_cam2base=best_R, t_cam2base=best_t, T_cam2base=T_cam2base)
        
        print("\n请在 collect_data.py 中设置：")
        print(f"  translation = np.array({d_end.tolist()})  # 实际短杆长度")
        print(f"  rvec = np.array({best_rvec.tolist()})  # {best_name}")
        print(f"旋转矩阵 R:\n{best_R}")
    else:
        print("未找到有效结果。")

if __name__ == '__main__':
    main()
