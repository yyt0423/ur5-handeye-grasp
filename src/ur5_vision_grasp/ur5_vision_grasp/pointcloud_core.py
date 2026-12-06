# -*- coding: utf-8 -*-
"""
点云 6D 位姿核心算法（无 ROS 依赖：只 import numpy / open3d / transforms3d）。

两条使用路径共用这一份实现（避免离线/在线算法漂移）：
  1) 离线批处理：scripts/pointcloud/icp_pose.py、fpfh_global.py（读场景文件、算误差、写 csv）
  2) 在线精化：object_detector.py 在 use_icp:=true 时对 PnP 结果做 ICP 精化（W12 抓取源切换）

帧与单位约定：
  - 输入 depth：float32 米（0=无效）；K：3x3 内参；T_base_camera：4x4（W7 手眼产物，
    base → camera_optical_frame）。
  - 模板原点 = 立方体几何中心；返回的 position 即"盒心"位姿。
    抓取需要"顶面中心"时由调用方自行 +CUBE/2（object_detector 已处理）。
"""
import numpy as np

# ROI（base 系）：抓取作业区（与 workcell_parts.xacro 场景对应；改场景同步改这里）
ROI = dict(x=(0.50, 1.15), y=(-0.40, 0.40), z=(0.55, 1.00))
TABLE_PLANE_DIST = 0.005        # RANSAC 平面内点距离（m）
ABOVE_MIN, ABOVE_MAX = 0.004, 0.15   # 桌面上方点带（m）
CUBE = 0.06                     # 物体边长（m）
VOX_COARSE, VOX_FINE = 0.008, 0.004   # 两阶段 ICP 的体素降采样（m）
CORR_COARSE, CORR_FINE = 0.03, 0.01   # 两阶段 ICP 的对应距离（m）


def depth_to_cloud_base(depth, K, T_base_camera):
    """深度图 → 光学系点云 → base 系点云。"""
    import open3d as o3d
    depth = np.asarray(depth, dtype=np.float32)
    d = depth.copy()
    d[d <= 0] = 0.0                      # 无效深度会被 create_from_depth_image 丢弃
    intrinsic = o3d.camera.PinholeCameraIntrinsic(
        d.shape[1], d.shape[0],
        float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]))
    pcd = o3d.geometry.PointCloud.create_from_depth_image(
        o3d.geometry.Image(d), intrinsic, depth_scale=1.0, depth_trunc=3.0)
    if T_base_camera is not None:
        pcd.transform(np.asarray(T_base_camera))
    return pcd


def crop_roi(pcd):
    import open3d as o3d
    bb = o3d.geometry.AxisAlignedBoundingBox(
        min_bound=(ROI["x"][0], ROI["y"][0], ROI["z"][0]),
        max_bound=(ROI["x"][1], ROI["y"][1], ROI["z"][1]))
    return pcd.crop(bb)


def extract_object_cluster(pcd, verbose=True):
    """统计离群剔除 → RANSAC 桌面分割 → 平面上方点带 → DBSCAN 取最大簇。"""
    import open3d as o3d
    pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    if len(pcd.points) < 200:
        raise RuntimeError(f"点太少（{len(pcd.points)}），检查深度图/ROI/手眼变换")

    plane, inliers = pcd.segment_plane(distance_threshold=TABLE_PLANE_DIST,
                                       ransac_n=3, num_iterations=1000)
    a, b, c, d = plane
    n = np.array([a, b, c])
    n /= np.linalg.norm(n)
    if n[2] < 0:
        n, d = -n, -d
    pts = np.asarray(pcd.points)
    above = ((pts @ n + d) > ABOVE_MIN) & ((pts @ n + d) < ABOVE_MAX)
    above_idx = np.where(above)[0]
    if len(above_idx) < 100:
        raise RuntimeError("平面上方点太少，检查桌面分割")
    obj = pcd.select_by_index(above_idx)

    labels = np.array(obj.cluster_dbscan(eps=0.01, min_points=30))
    if labels.max() < 0:
        raise RuntimeError("DBSCAN 没聚出簇")
    counts = np.bincount(labels[labels >= 0])
    best = counts.argmax()
    cluster = obj.select_by_index(np.where(labels == best)[0])
    if verbose:
        print(f"  平面法向 {np.round(n, 3)}；上方位点 {len(above_idx)}；"
              f"簇数 {labels.max() + 1}，取最大簇 {counts[best]} 点")
    return cluster


def make_template():
    """0.06m 立方体模板点云，原点=几何中心。换物体形状时改这里。"""
    import open3d as o3d
    mesh = o3d.geometry.TriangleMesh.create_box(CUBE, CUBE, CUBE)
    mesh.translate((-CUBE / 2, -CUBE / 2, -CUBE / 2))
    return mesh.sample_points_uniformly(number_of_points=4000)


def run_icp(tmpl, cluster, T_init):
    """两段 ICP：coarse（点-点，大对应距离）→ fine（点-面，小对应距离）。
    返回 (template→scene 总变换, fitness)。"""
    import open3d as o3d
    src = tmpl.voxel_down_sample(VOX_COARSE)
    tgt = cluster.voxel_down_sample(VOX_COARSE)
    res_c = o3d.pipelines.registration.registration_icp(
        src, tgt, CORR_COARSE, T_init,
        o3d.pipelines.registration.TransformationEstimationPointToPoint())

    src_f = tmpl.voxel_down_sample(VOX_FINE)
    tgt_f = cluster.voxel_down_sample(VOX_FINE)
    tgt_f.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.02, max_nn=30))
    try:
        res_f = o3d.pipelines.registration.registration_icp(
            src_f, tgt_f, CORR_FINE, res_c.transformation,
            o3d.pipelines.registration.TransformationEstimationPointToPlane())
    except RuntimeError:
        res_f = o3d.pipelines.registration.registration_icp(
            src_f, tgt_f, CORR_FINE, res_c.transformation,
            o3d.pipelines.registration.TransformationEstimationPointToPoint())

    T_total = T_init @ res_c.transformation
    T_total = T_total @ res_f.transformation
    return T_total, float(res_f.fitness)


def estimate_pose(depth, K, T_base_camera, pnp_top_position, verbose=False):
    """在线/离线统一入口：PnP 顶面中心做初值 → ICP 精化。

    参数：
      depth            float32 米（0=无效）
      K                3x3 内参
      T_base_camera    4x4（base→camera_optical_frame），无则为 None（点云留在光学系）
      pnp_top_position 顶面中心在 base 系的坐标（PnP 输出）
    返回 dict(position_center=[x,y,z], quat_xyzw=[...], fitness=float)
    """
    pcd = crop_roi(depth_to_cloud_base(depth, K, T_base_camera))
    if len(pcd.points) < 200:
        raise RuntimeError(f"ROI 内点太少（{len(pcd.points)}）")
    cluster = extract_object_cluster(pcd, verbose=verbose)
    tmpl = make_template()
    T_init = np.eye(4)
    T_init[:3, 3] = [pnp_top_position[0], pnp_top_position[1],
                     pnp_top_position[2] - CUBE / 2.0]
    T_total, fitness = run_icp(tmpl, cluster, T_init)
    from transforms3d.quaternions import mat2quat
    q = mat2quat(T_total[:3, :3])
    return dict(position_center=T_total[:3, 3].tolist(), quat=list(q), fitness=fitness)


def quat_angle_diff(q1, q2):
    """四元数 (x,y,z,w) 旋转差角度（度）。"""
    def to_wxyz(q):
        return np.array([q[3], q[0], q[1], q[2]])

    from transforms3d.quaternions import qmult, qconjugate, quat2mat
    q1, q2 = to_wxyz(q1), to_wxyz(q2)
    dq = qmult(qconjugate(q1), q2)
    R = quat2mat(dq)
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
