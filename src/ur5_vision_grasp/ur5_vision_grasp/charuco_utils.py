# -*- coding: utf-8 -*-
"""视觉公共工具：ChArUco/ArUco 检测 + PnP + 坐标变换小函数。

帧约定（本项目统一）：
  - PnP 的输入输出都在 camera_optical_frame（光学系：z 前向, x 右, y 下）。
    Gazebo 相机插件的 frame_name 已设为 camera_optical_frame，TF 链也如此定义。
  - solvePnP 返回 rvec/tvec = T_cam_target：把 target 系的点变到相机系。
  - OpenCV calibrateHandEye 输入 R_target2cam/t_target2cam 就是这里的 T_cam_target。
"""
import cv2
import numpy as np

# ---- 标定板（法兰上，手眼标定用）----
BOARD_SX, BOARD_SY = 5, 5
BOARD_SQUARE = 0.05
BOARD_MARKER = 0.0375

# ---- 物体顶面单 marker ----
OBJ_MARKER_SIZE = 0.044
OBJ_MARKER_IDS = (1, 2, 3)          # DICT_4X4_50（与标定板字典不同，避免混检）

_charuco_cache = None
_objdict_cache = None


def get_charuco():
    """(dictionary, board, detector_params)，进程内缓存。"""
    global _charuco_cache
    if _charuco_cache is None:
        d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_5X5_250)
        b = cv2.aruco.CharucoBoard_create(BOARD_SX, BOARD_SY, BOARD_SQUARE, BOARD_MARKER, d)
        p = cv2.aruco.DetectorParameters_create()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        _charuco_cache = (d, b, p)
    return _charuco_cache


def get_obj_dictionary():
    global _objdict_cache
    if _objdict_cache is None:
        _objdict_cache = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    return _objdict_cache


def detect_charuco(gray, K, D, min_corners=8):
    """检测 ChArUco 并解 PnP。返回 dict(n, rvec, tvec, reproj, corners, ids) 或 None。"""
    d, b, p = get_charuco()
    corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=p)
    if len(corners) < 4:
        return None
    n, cc, cid = cv2.aruco.interpolateCornersCharuco(corners, ids, gray, b)
    if n < min_corners:
        return None
    cc = cv2.cornerSubPix(gray, cc, (5, 5), (-1, -1),
                          (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    obj = np.asarray(b.chessboardCorners)[cid.flatten()]
    ok, rvec, tvec = cv2.solvePnP(obj, cc, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    err = float(np.linalg.norm(proj.reshape(-1, 2) - cc.reshape(-1, 2), axis=1).mean())
    return dict(n=n, rvec=rvec, tvec=tvec, reproj=err, corners=cc, ids=cid)


# 单 marker 角点（以 marker 中心为原点）：与 detectMarkers 输出顺序对应
# （图像左上、右上、右下、左下）
_OBJ_CORNERS = np.array([
    [-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]
]) * (OBJ_MARKER_SIZE / 2.0)


def detect_object_marker(gray, K, D, marker_id=None):
    """检测物体顶面 ArUco 并解 PnP（原点=marker 中心=物体顶面中心）。返回 dict 或 None。"""
    d = get_obj_dictionary()
    p = cv2.aruco.DetectorParameters_create()
    corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=p)
    if ids is None or len(corners) == 0:
        return None
    for c, i in zip(corners, ids.flatten()):
        if marker_id is not None and int(i) != int(marker_id):
            continue
        c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        ok, rvec, tvec = cv2.solvePnP(_OBJ_CORNERS, c, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        proj, _ = cv2.projectPoints(_OBJ_CORNERS, rvec, tvec, K, D)
        err = float(np.linalg.norm(proj.reshape(-1, 2) - c.reshape(-1, 2), axis=1).mean())
        return dict(id=int(i), rvec=rvec, tvec=tvec, reproj=err, corners=c)
    return None


def camera_info_to_K_D(info):
    K = np.array(info.k, dtype=np.float64).reshape(3, 3)
    D = np.array(info.d, dtype=np.float64).reshape(-1, 1)
    if D.size == 0:
        D = np.zeros((5, 1))
    return K, D


def rvec_tvec_to_T(rvec, tvec):
    """(3x1 rvec, 3x1 tvec) -> 4x4 齐次矩阵。"""
    R, _ = cv2.Rodrigues(np.asarray(rvec).reshape(3, 1))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tvec).reshape(3)
    return T


def T_inv(T):
    """刚体 4x4 求逆。"""
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def quat_to_R(x, y, z, w):
    """四元数 -> 3x3 旋转矩阵。"""
    q = np.array([x, y, z, w], dtype=np.float64)
    n = np.linalg.norm(q)
    if n < 1e-12:
        return np.eye(3)
    q /= n
    R = np.eye(3)
    R[0, 0] = 1 - 2 * (q[2] ** 2 + q[3] ** 2)
    R[0, 1] = 2 * (q[1] * q[2] - q[3] * q[0])
    R[0, 2] = 2 * (q[1] * q[3] + q[2] * q[0])
    R[1, 0] = 2 * (q[1] * q[2] + q[3] * q[0])
    R[1, 1] = 1 - 2 * (q[1] ** 2 + q[3] ** 2)
    R[1, 2] = 2 * (q[2] * q[3] - q[1] * q[0])
    R[2, 0] = 2 * (q[1] * q[3] - q[2] * q[0])
    R[2, 1] = 2 * (q[2] * q[3] + q[1] * q[0])
    R[2, 2] = 1 - 2 * (q[1] ** 2 + q[2] ** 2)
    return R


def transform_to_quat_pos(T):
    """4x4 -> (position[3], quat_xyzw[4])。"""
    from transforms3d.quaternions import mat2quat
    q = mat2quat(T[:3, :3])          # (w, x, y, z)
    return T[:3, 3].tolist(), [q[1], q[2], q[3], q[0]]


def transform_stamped_to_T(st):
    """geometry_msgs/TransformStamped -> 4x4（T_parent_child，即 child 在 parent 系下的位姿）。"""
    t = st.transform.translation
    r = st.transform.rotation
    T = np.eye(4)
    T[:3, :3] = quat_to_R(r.x, r.y, r.z, r.w)
    T[:3, 3] = [t.x, t.y, t.z]
    return T
