"""4 点 PnP + 像素反投影。纯算法，不依赖 ROS / Qt。"""
import numpy as np
import cv2


def solve_pnp_4pts(pts_px, K, DIST, obj_w_mm, obj_l_mm):
    """4 角点 solvePnP（SQPNP + RefineLM）。

    参数
    ----
    pts_px      : list[(u, v)]，4 个像素点，顺序为 左上→右上→右下→左下
    K           : 3x3 相机内参
    DIST        : 畸变系数
    obj_w_mm    : 物体宽度（mm）
    obj_l_mm    : 物体长度（mm）

    返回
    ----
    (T_cam_obj, errs_mean, errs_max, objp) 或 None
        T_cam_obj : 4x4，物体坐标系在相机坐标系下的位姿（米）
        objp      : 4x3，物体 4 角点（毫米，物体坐标系）
    """
    if len(pts_px) < 4:
        return None

    objp = np.array([
        [-obj_w_mm / 2.0, -obj_l_mm / 2.0, 0.0],
        [ obj_w_mm / 2.0, -obj_l_mm / 2.0, 0.0],
        [ obj_w_mm / 2.0,  obj_l_mm / 2.0, 0.0],
        [-obj_w_mm / 2.0,  obj_l_mm / 2.0, 0.0],
    ], dtype=np.float32)

    pts_arr = np.array(pts_px[:4], dtype=np.float32)

    ok, rvec, tvec = cv2.solvePnP(
        objp, pts_arr, K, DIST, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None

    rvec, tvec = cv2.solvePnPRefineLM(objp, pts_arr, K, DIST, rvec, tvec)
    R_co, _ = cv2.Rodrigues(rvec)
    T_cam_obj = np.eye(4)
    T_cam_obj[:3, :3] = R_co
    T_cam_obj[:3, 3] = tvec.flatten() / 1000.0

    proj, _ = cv2.projectPoints(objp, rvec, tvec, K, DIST)
    errs = np.linalg.norm(pts_arr - proj.reshape(-1, 2), axis=1)

    return T_cam_obj, float(errs.mean()), float(errs.max()), objp


def recompute_plane(pts_px, K, DIST, obj_w_mm, obj_l_mm, T_base_cam):
    """一步到位：solvePnP → 转到 base 系 → 4 角点 base 坐标（mm）。

    返回
    ----
    (T_cam_obj, corners_base_mm, errs_mean, errs_max) 或 (None, None, None, None)
    """
    result = solve_pnp_4pts(pts_px, K, DIST, obj_w_mm, obj_l_mm)
    if result is None:
        return None, None, None, None
    T_cam_obj, errs_mean, errs_max, objp = result

    T_base_obj = T_base_cam @ T_cam_obj
    R_bo = T_base_obj[:3, :3]
    t_bo = T_base_obj[:3, 3]
    corners_m = (R_bo @ (objp.T / 1000.0)).T + t_bo
    corners_mm = corners_m * 1000.0

    return T_cam_obj, corners_mm, errs_mean, errs_max


def pixel_to_base(u, v, T_cam_obj, K, T_base_cam):
    """把像素 (u, v) 反投影到物体平面（z_obj=0），返回 base 坐标（米）或 None。

    反投影只用 K（畸变已在 solvePnP 里吸收），不需要 DIST。
    """
    if T_cam_obj is None:
        return None

    K_inv = np.linalg.inv(K)
    p_norm = K_inv @ np.array([u, v, 1.0])
    d_cam = p_norm / np.linalg.norm(p_norm)

    R_co = T_cam_obj[:3, :3]
    t_co = T_cam_obj[:3, 3]
    n_cam = R_co[:, 2]  # 物体平面法向（相机系）

    denom = float(n_cam @ d_cam)
    if abs(denom) < 1e-6:
        return None
    t = float(n_cam @ t_co) / denom
    if t <= 0:
        return None

    p_cam = t * d_cam
    p_base = T_base_cam @ np.append(p_cam, 1.0)
    return p_base[:3]
