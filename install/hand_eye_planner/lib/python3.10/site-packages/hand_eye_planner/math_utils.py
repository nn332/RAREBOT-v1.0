import math
import numpy as np


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ])


def _trapz_t_norm(alpha, T_acc=0.2):
    alpha = max(0.0, min(1.0, alpha))
    if alpha <= 0.0:
        return 0.0
    if alpha >= 1.0:
        return 1.0
    V_max = 1.0 / (1.0 - T_acc)
    s_acc = 0.5 * V_max * T_acc
    s_dec_start = 1.0 - s_acc
    if alpha <= s_acc:
        return math.sqrt(2.0 * alpha * T_acc / V_max)
    elif alpha <= s_dec_start:
        return T_acc + (alpha - s_acc) / V_max
    else:
        remain = 1.0 - alpha
        return 1.0 - math.sqrt(2.0 * remain * T_acc / V_max)


def make_T_base_cam(params):
    x, y, z = params['x'], params['y'], params['z']
    p = math.radians(params['pitch'])
    yw = math.radians(params['yaw'])
    r = math.radians(params['roll'])
    z_cam = np.array([math.cos(p)*math.cos(yw),
                      math.cos(p)*math.sin(yw),
                      -math.sin(p)])
    z_cam /= np.linalg.norm(z_cam)
    up = np.array([0.0, 0.0, 1.0])
    x0 = np.cross(z_cam, up)
    if np.linalg.norm(x0) < 0.1:
        up = np.array([1.0, 0.0, 0.0])
        x0 = np.cross(z_cam, up)
    x0 /= np.linalg.norm(x0)
    y0 = np.cross(z_cam, x0)
    y0 /= np.linalg.norm(y0)
    R_noroll = np.column_stack([x0, y0, z_cam])
    R_roll = np.array([
        [math.cos(r), -math.sin(r), 0.0],
        [math.sin(r),  math.cos(r), 0.0],
        [0.0,          0.0,         1.0],
    ])
    T = np.eye(4)
    T[:3, :3] = R_noroll @ R_roll
    T[:3, 3] = [x/1000.0, y/1000.0, z/1000.0]
    return T


def euler_to_quat(roll_deg, pitch_deg, yaw_deg):
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    cy, sy = math.cos(yaw*0.5), math.sin(yaw*0.5)
    cp, sp = math.cos(pitch*0.5), math.sin(pitch*0.5)
    cr, sr = math.cos(roll*0.5), math.sin(roll*0.5)
    return (sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy,
            cr*cp*cy + sr*sp*sy)


def slerp_quat(q1, q2, t):
    q1 = np.array(q1, dtype=float); q2 = np.array(q2, dtype=float)
    dot = np.dot(q1, q2)
    if dot < 0:
        q1 = -q1; dot = -dot
    if dot > 0.9995:
        r = q1 + t*(q2-q1)
        return (r/np.linalg.norm(r)).tolist()
    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    theta = theta_0 * t
    s1 = math.cos(theta) - dot*math.sin(theta)/math.sin(theta_0)
    s2 = math.sin(theta)/math.sin(theta_0)
    r = s1*q1 + s2*q2
    return (r/np.linalg.norm(r)).tolist()


def quat_from_axis_angle(axis, angle_rad):
    half = angle_rad*0.5
    s = math.sin(half)
    axis = np.array(axis, dtype=float)
    axis = axis/np.linalg.norm(axis)
    return [axis[0]*s, axis[1]*s, axis[2]*s, math.cos(half)]


def quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return [
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    ]
