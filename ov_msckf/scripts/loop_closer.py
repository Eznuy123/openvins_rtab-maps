#!/usr/bin/env python3
"""
Standalone Visual + RGB-D Loop Closure & 4-DoF Pose-Graph Optimizer for OpenVINS.

Works WITHOUT any prior map (and can also run alongside `map_localizer.py`):
  1. Builds keyframes (CLAHE global appearance descriptor + 3D metric ORB
     features + voxelized D435 depth scan) from sharp frames.
  2. Detects loop closures via 3-stage verification:
       a) Global descriptor cosine retrieval + ORB Hamming ratio matching,
       b) 3D-3D Kabsch/SVD RANSAC with IMU gravity consistency gate (< 7 deg),
       c) Dense 3D ICP geometric verification against the loop target submap.
  3. Solves a sparse 4-DoF (x, y, z, yaw) Gauss-Newton Pose Graph (`scipy.sparse`)
     preserving VIO's gravity-observable roll and pitch.
  4. Publishes `/ov_msckf/path_loop` and `/ov_msckf/loop_markers`, and when
     `publish_map_tf:=true` (map-free SLAM mode), broadcasts `TF: map -> global`,
     publishes `/map_cloud` (online loop-closed 3D map), and exposes
     `/ov_msckf/save_map` (`std_srvs/Trigger`) to export `.pcd + .pgm + .yaml`.
"""

from collections import deque
from dataclasses import dataclass
import math
import os
import struct
import sys
import threading
import time
from typing import List, Optional, Tuple

import cv2
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def wrap_angle_arr(a: np.ndarray) -> np.ndarray:
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def voxel_downsample(pts: np.ndarray, voxel_size: float) -> np.ndarray:
    if len(pts) == 0:
        return pts
    coords = np.floor(pts[:, :3] / voxel_size).astype(np.int64)
    c = coords - coords.min(axis=0)
    keys = (c[:, 0] << 40) | (c[:, 1] << 20) | c[:, 2]
    _, uniq_idx = np.unique(keys, return_index=True)
    return pts[uniq_idx]


def make_pointcloud2(points_xyz: np.ndarray, frame_id: str, stamp) -> PointCloud2:
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    n = len(points_xyz)
    msg.height = 1
    msg.width = n
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * n
    msg.is_dense = True
    arr = np.asarray(points_xyz, dtype=np.float32)
    if arr.ndim == 2 and arr.shape[1] == 3:
        arr = np.column_stack([arr, arr[:, 2]])
    msg.data = np.ascontiguousarray(arr, dtype=np.float32).tobytes()
    return msg


def parse_opencv_yaml_imucam(path: str):
    with open(path, "r") as f:
        lines = [l for l in f.readlines() if not l.strip().startswith("%YAML")]
    data = yaml.safe_load("".join(lines))
    cam0 = data["cam0"]
    T_imu_cam = np.array(cam0["T_imu_cam"], dtype=np.float64)
    intr = [float(x) for x in cam0["intrinsics"]]
    return T_imu_cam, intr


def kabsch_svd(P: np.ndarray, Q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Solve Q ~ R @ P + t for (N, 3) point sets P and Q."""
    cp = P.mean(axis=0)
    cq = Q.mean(axis=0)
    H = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T
    t = cq - R @ cp
    return R, t


def ransac_3d_3d(
    P_k: np.ndarray,
    P_j: np.ndarray,
    R_GI_k: np.ndarray,
    R_GI_j: np.ndarray,
    iters: int = 200,
    inlier_thresh: float = 0.12,
    max_gravity_err_deg: float = 7.5,
) -> Optional[Tuple[np.ndarray, int]]:
    """
    Solve P_j ~ R_jk @ P_k + t_jk with 3-point RANSAC + IMU gravity consistency check.
    In both frames, row 2 of R_GI is the world +Z (up) axis expressed in the IMU frame:
      u_j = R_GI_j[2, :],  u_k = R_GI_k[2, :]  =>  u_j ~ R_jk @ u_k.
    """
    n = len(P_k)
    if n < 12:
        return None

    u_j = R_GI_j[2, :]
    u_k = R_GI_k[2, :]
    cos_min = math.cos(math.radians(max_gravity_err_deg))

    best_inliers = None
    best_count = 0

    for _ in range(iters):
        idx = np.random.choice(n, 3, replace=False)
        p3 = P_k[idx]
        q3 = P_j[idx]
        # Reject collinear 3-point samples
        if np.linalg.norm(np.cross(p3[1] - p3[0], p3[2] - p3[0])) < 1e-3:
            continue
        R_cand, t_cand = kabsch_svd(p3, q3)
        # Physical IMU gravity consistency gate
        if float(np.dot(u_j, R_cand @ u_k)) < cos_min:
            continue
        pred = (R_cand @ P_k.T).T + t_cand
        err = np.linalg.norm(pred - P_j, axis=1)
        inl = err < inlier_thresh
        cnt = int(np.count_nonzero(inl))
        if cnt > best_count:
            best_count = cnt
            best_inliers = inl

    if best_inliers is None or best_count < 18:
        return None

    R_ref, t_ref = kabsch_svd(P_k[best_inliers], P_j[best_inliers])
    if float(np.dot(u_j, R_ref @ u_k)) < cos_min:
        return None

    pred = (R_ref @ P_k.T).T + t_ref
    inl2 = np.linalg.norm(pred - P_j, axis=1) < inlier_thresh
    cnt2 = int(np.count_nonzero(inl2))
    if cnt2 < 18:
        return None
    R_fin, t_fin = kabsch_svd(P_k[inl2], P_j[inl2])

    T_jk = np.eye(4, dtype=np.float64)
    T_jk[:3, :3] = R_fin
    T_jk[:3, 3] = t_fin
    return T_jk, cnt2


def refine_icp_point_to_point(
    src_pts: np.ndarray,
    dst_pts: np.ndarray,
    T_init: np.ndarray,
    R_GI_src: np.ndarray,
    R_GI_dst: np.ndarray,
    max_iters: int = 12,
    max_corr: float = 0.25,
) -> Tuple[np.ndarray, float, float]:
    """Refine T_dst_src via trimmed 3D ICP with gravity check."""
    tree = cKDTree(dst_pts)
    T = T_init.copy()
    inl_ratio = 0.0
    rmse = 999.0

    for _ in range(max_iters):
        pred = (T[:3, :3] @ src_pts.T).T + T[:3, 3]
        dists, idx = tree.query(pred, workers=-1)
        mask = dists < max_corr
        n_in = int(np.count_nonzero(mask))
        if n_in < 30:
            return T, 0.0, 999.0
        R_new, t_new = kabsch_svd(src_pts[mask], dst_pts[idx[mask]])
        T[:3, :3] = R_new
        T[:3, 3] = t_new
        res_d = dists[mask]
        rmse = float(np.sqrt(np.mean(res_d ** 2)))
        inl_ratio = float(np.mean(dists < 0.18))

    # Enforce gravity consistency on final ICP result
    if float(np.dot(R_GI_dst[2, :], T[:3, :3] @ R_GI_src[2, :])) < math.cos(math.radians(7.5)):
        return T, 0.0, 999.0
    return T, inl_ratio, rmse


@dataclass
class Keyframe:
    kf_id: int
    timestamp: float
    cum_dist: float
    T_G_I_vio: np.ndarray      # 4x4 original VIO pose
    yaw_vio: float             # yaw of R_G_I_vio
    opt_xyz: np.ndarray        # (3,) optimized position in map/loop frame
    opt_yaw: float             # optimized yaw
    global_desc: np.ndarray    # (D,) L2-normalized appearance vector
    orb_desc: np.ndarray       # (M, 32) uint8 ORB descriptors
    orb_pts_I: np.ndarray      # (M, 3) metric 3D points in IMU frame
    cloud_I: np.ndarray        # (K, 3) downsampled 3D depth scan in IMU frame

    def T_opt(self) -> np.ndarray:
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = rot_z(self.opt_yaw - self.yaw_vio) @ self.T_G_I_vio[:3, :3]
        T[:3, 3] = self.opt_xyz
        return T


@dataclass
class Edge4DoF:
    i: int
    j: int
    d_pos: np.ndarray   # (3,) displacement in i's heading frame
    d_yaw: float        # wrapped yaw delta
    w_pos: float
    w_yaw: float
    is_loop: bool


def make_edge_4dof(kf_i: Keyframe, kf_j: Keyframe, T_Ii_Ij: np.ndarray, w_pos: float, w_yaw: float, is_loop: bool) -> Edge4DoF:
    """Convert a 6-DoF relative measurement T_Ii_Ij into a gravity-consistent 4-DoF edge."""
    T0_i = np.eye(4, dtype=np.float64)
    T0_i[:3, :3] = kf_i.T_G_I_vio[:3, :3]
    T0_j = T0_i @ T_Ii_Ij
    yaw_i = kf_i.yaw_vio
    yaw_j = float(math.atan2(T0_j[1, 0], T0_j[0, 0]))
    d_yaw = wrap_angle(yaw_j - yaw_i)
    d_pos = rot_z(-yaw_i) @ T0_j[:3, 3]
    return Edge4DoF(i=kf_i.kf_id, j=kf_j.kf_id, d_pos=d_pos, d_yaw=d_yaw, w_pos=w_pos, w_yaw=w_yaw, is_loop=is_loop)


class LoopCloser(Node):

    def __init__(self):
        super().__init__("loop_closer")

        self.declare_parameter("imucam_config_path", "")
        self.declare_parameter("pose_topic", "/ov_msckf/poseimu")
        self.declare_parameter("color_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("publish_map_tf", False)
        self.declare_parameter("save_map_dir", "/home/yunze/open_vins/d435_lpms/maps/online_loop_map")

        imucam_path = self.get_parameter("imucam_config_path").value
        pose_topic = self.get_parameter("pose_topic").value
        color_topic = self.get_parameter("color_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        caminfo_topic = self.get_parameter("camera_info_topic").value
        self.publish_map_tf = bool(self.get_parameter("publish_map_tf").value)
        self.save_map_dir = self.get_parameter("save_map_dir").value

        if imucam_path and os.path.isfile(imucam_path):
            self.T_I_C, intr = parse_opencv_yaml_imucam(imucam_path)
            self.fx, self.fy, self.cx, self.cy = intr
        else:
            self.T_I_C = np.array([
                [0.0, 0.0, 1.0, 0.08075],
                [-1.0, 0.0, 0.0, 0.00250],
                [0.0, -1.0, 0.0, 0.00050],
                [0.0, 0.0, 0.0, 1.0],
            ], dtype=np.float64)
            self.fx, self.fy, self.cx, self.cy = 605.136, 603.840, 431.930, 251.461

        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self.orb = cv2.ORB_create(nfeatures=500, scaleFactor=1.2, nlevels=8, fastThreshold=15)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)

        self.lock = threading.Lock()
        self.pose_buf = deque(maxlen=300)
        self.depth_buf = deque(maxlen=60)  # (ts, depth_m_float32)
        self.keyframes: List[Keyframe] = []
        self.edges: List[Edge4DoF] = []
        self.loop_pairs: List[Tuple[int, int]] = []
        self.cum_dist = 0.0
        self.last_vio_pos = None
        self.T_M_G = np.eye(4, dtype=np.float64)
        self.last_loop_kf_id = -10

        # Frame ID for loop trajectory & markers ("map" if standalone TF owner, else "global" so it overlays in RViz)
        self.viz_frame = "map" if self.publish_map_tf else "global"

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_path_loop = self.create_publisher(Path, "/ov_msckf/path_loop", 10)
        self.pub_markers = self.create_publisher(Marker, "/ov_msckf/loop_markers", 10)
        if self.publish_map_tf:
            self.pub_map_pose = self.create_publisher(PoseWithCovarianceStamped, "/ov_msckf/pose_in_map", 10)
            self.pub_map_path = self.create_publisher(Path, "/ov_msckf/path_in_map", 10)
            self.pub_map_cloud = self.create_publisher(PointCloud2, "/map_cloud", latched_qos)
            self.tf_br = TransformBroadcaster(self)
            self.create_timer(1.0 / 30.0, self.timer_tf)
            self.create_timer(3.0, self.timer_online_map)

        self.create_subscription(PoseWithCovarianceStamped, pose_topic, self.cb_pose, 50)
        self.create_subscription(Image, depth_topic, self.cb_depth, 10)
        self.create_subscription(Image, color_topic, self.cb_color, 10)
        self.create_subscription(CameraInfo, caminfo_topic, self.cb_caminfo, 10)
        self.create_service(Trigger, "/ov_msckf/save_map", self.srv_save_map)

        self.get_logger().info(
            f"Visual+RGB-D Loop Closer started (publish_map_tf={self.publish_map_tf}, save_map service=/ov_msckf/save_map)"
        )

    def cb_caminfo(self, msg: CameraInfo):
        if msg.k[0] > 0:
            self.fx = float(msg.k[0])
            self.fy = float(msg.k[4])
            self.cx = float(msg.k[2])
            self.cy = float(msg.k[5])

    def cb_pose(self, msg: PoseWithCovarianceStamped):
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        T_G_I = np.eye(4, dtype=np.float64)
        T_G_I[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        T_G_I[:3, 3] = [p.x, p.y, p.z]

        with self.lock:
            if self.last_vio_pos is not None:
                step = float(np.linalg.norm(T_G_I[:3, 3] - self.last_vio_pos))
                if step < 2.0:
                    self.cum_dist += step
            self.last_vio_pos = T_G_I[:3, 3].copy()
            self.pose_buf.append((ts, T_G_I))
            T_M_G = self.T_M_G.copy()

        if self.publish_map_tf:
            T_M_I = T_M_G @ T_G_I
            q_mi = Rotation.from_matrix(T_M_I[:3, :3]).as_quat()
            out = PoseWithCovarianceStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = "map"
            out.pose.pose.position.x = float(T_M_I[0, 3])
            out.pose.pose.position.y = float(T_M_I[1, 3])
            out.pose.pose.position.z = float(T_M_I[2, 3])
            out.pose.pose.orientation.x = float(q_mi[0])
            out.pose.pose.orientation.y = float(q_mi[1])
            out.pose.pose.orientation.z = float(q_mi[2])
            out.pose.pose.orientation.w = float(q_mi[3])
            out.pose.covariance = msg.pose.covariance
            self.pub_map_pose.publish(out)

    def cb_depth(self, msg: Image):
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if msg.encoding in ("16UC1", "mono16"):
            d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float32) * 0.001
        elif msg.encoding == "32FC1":
            d = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width).copy()
        else:
            return
        with self.lock:
            self.depth_buf.append((ts, d))

    def _get_synced_pose_and_depth(self, ts: float):
        with self.lock:
            if not self.pose_buf or not self.depth_buf:
                return None, None
            # Closest depth within 45 ms
            best_d = min(self.depth_buf, key=lambda x: abs(x[0] - ts))
            if abs(best_d[0] - ts) > 0.045:
                return None, None
            times = [x[0] for x in self.pose_buf]
            if ts < times[0] - 0.08 or ts > times[-1] + 0.08:
                return None, None
            if len(self.pose_buf) == 1 or ts <= times[0]:
                T_G_I = self.pose_buf[0][1].copy()
            elif ts >= times[-1]:
                T_G_I = self.pose_buf[-1][1].copy()
            else:
                idx = int(np.searchsorted(times, ts))
                t0, T0 = self.pose_buf[idx - 1]
                t1, T1 = self.pose_buf[idx]
                alpha = float(np.clip((ts - t0) / max(t1 - t0, 1e-6), 0.0, 1.0))
                rots = Rotation.from_matrix(np.stack([T0[:3, :3], T1[:3, :3]], axis=0))
                T_G_I = np.eye(4, dtype=np.float64)
                T_G_I[:3, :3] = Slerp([0.0, 1.0], rots)([alpha])[0].as_matrix()
                T_G_I[:3, 3] = (1.0 - alpha) * T0[:3, 3] + alpha * T1[:3, 3]
            return T_G_I, best_d[1]

    def _compute_global_descriptor(self, gray_eq: np.ndarray) -> np.ndarray:
        """Compact illumination-resistant appearance descriptor (400-D L2-normalized)."""
        thumb = cv2.resize(gray_eq, (16, 12), interpolation=cv2.INTER_AREA).astype(np.float32)
        thumb = (thumb - thumb.mean()) / (thumb.std() + 1e-5)
        gx = cv2.Sobel(gray_eq, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(gray_eq, cv2.CV_32F, 0, 1, ksize=3)
        mag = np.hypot(gx, gy)
        mag_thumb = cv2.resize(mag, (16, 12), interpolation=cv2.INTER_AREA)
        mag_thumb = mag_thumb / (mag_thumb.mean() + 1e-5)
        ang = (np.arctan2(gy, gx) + np.pi) * (16.0 / (2.0 * np.pi))
        bins = np.clip(ang.astype(np.int32), 0, 15)
        hist = np.bincount(bins.ravel(), weights=mag.ravel(), minlength=16).astype(np.float32)
        hist /= (np.linalg.norm(hist) + 1e-6)
        vec = np.concatenate([thumb.ravel(), mag_thumb.ravel(), hist * 3.0])
        vec /= max(float(np.linalg.norm(vec)), 1e-6)
        return vec

    def cb_color(self, msg: Image):
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        T_G_I, depth_m = self._get_synced_pose_and_depth(ts)
        if T_G_I is None:
            return

        with self.lock:
            if self.keyframes:
                last_kf = self.keyframes[-1]
                dp = float(np.linalg.norm(T_G_I[:3, 3] - last_kf.T_G_I_vio[:3, 3]))
                dtheta = Rotation.from_matrix(last_kf.T_G_I_vio[:3, :3].T @ T_G_I[:3, :3]).magnitude()
                if dp < 0.40 and dtheta < math.radians(25.0):
                    return
            cum_d = self.cum_dist

        # Convert to grayscale
        if msg.encoding in ("rgb8", "RGB8"):
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
        elif msg.encoding in ("bgr8", "BGR8"):
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        elif msg.encoding in ("mono8", "8UC1"):
            gray = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
        else:
            return

        # Reject heavily motion-blurred frames
        sharpness = float(cv2.Laplacian(gray[::2, ::2], cv2.CV_32F).var())
        if sharpness < 25.0:
            return

        gray_eq = self.clahe.apply(gray)
        kps, desc = self.orb.detectAndCompute(gray_eq, None)
        if desc is None or len(kps) < 40:
            return

        # Keep keypoints that have valid metric depth in [0.25, 5.5] m
        H, W = depth_m.shape
        uv = np.array([kp.pt for kp in kps], dtype=np.float32)
        ix = np.clip(np.rint(uv[:, 0]).astype(np.int32), 0, W - 1)
        iy = np.clip(np.rint(uv[:, 1]).astype(np.int32), 0, H - 1)
        dz = depth_m[iy, ix]
        valid_kp = np.isfinite(dz) & (dz >= 0.25) & (dz <= 5.5)
        if int(np.count_nonzero(valid_kp)) < 30:
            return

        uv_v = uv[valid_kp]
        dz_v = dz[valid_kp].astype(np.float64)
        desc_v = desc[valid_kp]
        pts_C_kp = np.column_stack([
            (uv_v[:, 0] - self.cx) * dz_v / self.fx,
            (uv_v[:, 1] - self.cy) * dz_v / self.fy,
            dz_v,
        ])
        pts_I_kp = (self.T_I_C[:3, :3] @ pts_C_kp.T).T + self.T_I_C[:3, 3]

        # Build downsampled 3D depth scan in IMU frame for ICP & online mapping
        stride = 8
        ds = depth_m[::stride, ::stride]
        val_s = np.isfinite(ds) & (ds >= 0.30) & (ds <= 5.0)
        if int(np.count_nonzero(val_s)) < 40:
            return
        vv, uu = np.meshgrid(
            np.arange(0, H, stride, dtype=np.float32),
            np.arange(0, W, stride, dtype=np.float32),
            indexing="ij",
        )
        zs = ds[val_s].astype(np.float64)
        pts_C_scan = np.column_stack([
            (uu[val_s] - self.cx) * zs / self.fx,
            (vv[val_s] - self.cy) * zs / self.fy,
            zs,
        ])
        pts_I_scan = voxel_downsample((self.T_I_C[:3, :3] @ pts_C_scan.T).T + self.T_I_C[:3, 3], 0.12)

        gdesc = self._compute_global_descriptor(gray_eq)
        yaw_vio = float(math.atan2(T_G_I[1, 0], T_G_I[0, 0]))

        with self.lock:
            kf_id = len(self.keyframes)
            if kf_id == 0:
                opt_xyz = T_G_I[:3, 3].copy()
                opt_yaw = yaw_vio
            else:
                prev = self.keyframes[-1]
                T_prev_cur = np.linalg.inv(prev.T_G_I_vio) @ T_G_I
                T_opt_cur = prev.T_opt() @ T_prev_cur
                opt_xyz = T_opt_cur[:3, 3].copy()
                opt_yaw = float(math.atan2(T_opt_cur[1, 0], T_opt_cur[0, 0]))

            kf = Keyframe(
                kf_id=kf_id,
                timestamp=ts,
                cum_dist=cum_d,
                T_G_I_vio=T_G_I.copy(),
                yaw_vio=yaw_vio,
                opt_xyz=opt_xyz,
                opt_yaw=opt_yaw,
                global_desc=gdesc,
                orb_desc=desc_v,
                orb_pts_I=pts_I_kp,
                cloud_I=pts_I_scan,
            )
            self.keyframes.append(kf)
            if kf_id > 0:
                prev = self.keyframes[kf_id - 1]
                T_rel = np.linalg.inv(prev.T_G_I_vio) @ kf.T_G_I_vio
                self.edges.append(make_edge_4dof(prev, kf, T_rel, w_pos=25.0, w_yaw=60.0, is_loop=False))

        # Check for loop closure with older keyframes
        self._try_detect_loop(kf)
        self._publish_loop_viz()

    def _try_detect_loop(self, kf: Keyframe):
        with self.lock:
            if kf.kf_id < 25 or (kf.kf_id - self.last_loop_kf_id) < 4:
                return
            past_kfs = self.keyframes[:-22]

        # Filter by minimum path separation (>= 3.5 m) and plausible drift radius
        cands = []
        for pkf in past_kfs:
            path_sep = kf.cum_dist - pkf.cum_dist
            if path_sep < 3.5:
                continue
            max_radius = max(4.5, 0.20 * path_sep)
            if float(np.linalg.norm(kf.opt_xyz[:2] - pkf.opt_xyz[:2])) > max_radius:
                continue
            sim = float(np.dot(kf.global_desc, pkf.global_desc))
            if sim >= 0.45:
                cands.append((sim, pkf))

        if not cands:
            return
        cands.sort(key=lambda x: x[0], reverse=True)

        for sim, pkf in cands[:6]:
            matches = self.matcher.knnMatch(kf.orb_desc, pkf.orb_desc, k=2)
            good_k, good_j = [], []
            for pair in matches:
                if len(pair) == 2 and pair[0].distance < 0.76 * pair[1].distance and pair[0].distance < 55:
                    good_k.append(pair[0].queryIdx)
                    good_j.append(pair[0].trainIdx)
            if len(good_k) < 25:
                continue

            P_k = kf.orb_pts_I[good_k]
            P_j = pkf.orb_pts_I[good_j]
            res_ransac = ransac_3d_3d(P_k, P_j, kf.T_G_I_vio[:3, :3], pkf.T_G_I_vio[:3, :3])
            if res_ransac is None:
                continue
            T_jk_init, n_inl = res_ransac

            # Build small target submap around pkf in pkf's IMU frame for dense ICP verification
            with self.lock:
                lo = max(0, pkf.kf_id - 2)
                hi = min(len(self.keyframes), pkf.kf_id + 3)
                T_j_inv = np.linalg.inv(pkf.T_opt())
                target_clouds = []
                for nbr in self.keyframes[lo:hi]:
                    T_j_nbr = T_j_inv @ nbr.T_opt()
                    target_clouds.append((T_j_nbr[:3, :3] @ nbr.cloud_I.T).T + T_j_nbr[:3, 3])
            dst_pts = voxel_downsample(np.vstack(target_clouds), 0.10)

            T_jk, inl_ratio, rmse = refine_icp_point_to_point(
                kf.cloud_I, dst_pts, T_jk_init, kf.T_G_I_vio[:3, :3], pkf.T_G_I_vio[:3, :3]
            )
            if inl_ratio < 0.45 or rmse > 0.095:
                continue

            # Validated loop closure! Add edge and run 4-DoF Pose Graph Optimization
            with self.lock:
                self.edges.append(make_edge_4dof(pkf, kf, T_jk, w_pos=40.0, w_yaw=80.0, is_loop=True))
                self.loop_pairs.append((pkf.kf_id, kf.kf_id))
                self.last_loop_kf_id = kf.kf_id
                t_opt0 = time.time()
                self._optimize_pose_graph(max_iters=8)
                latest = self.keyframes[-1]
                self.T_M_G = latest.T_opt() @ np.linalg.inv(latest.T_G_I_vio)
                dt_ms = (time.time() - t_opt0) * 1000.0

            self.get_logger().info(
                f"[LOOP-CLOSURE] Matched KF {kf.kf_id} <-> KF {pkf.kf_id} "
                f"(sim={sim:.2f}, orb_inl={n_inl}, icp_inl={inl_ratio*100:.1f}%, rmse={rmse*100:.1f}cm) | "
                f"PGO solved {len(self.keyframes)} KFs in {dt_ms:.1f}ms!"
            )
            break

    def _optimize_pose_graph(self, max_iters: int = 8):
        """Sparse 4-DoF Gauss-Newton Pose Graph Optimization (gauge-fixing KF 0)."""
        n = len(self.keyframes)
        if n < 3:
            return

        x = np.zeros(4 * n, dtype=np.float64)
        for kf in self.keyframes:
            base = 4 * kf.kf_id
            x[base:base + 3] = kf.opt_xyz
            x[base + 3] = kf.opt_yaw

        m = len(self.edges)
        ii = np.array([e.i for e in self.edges], dtype=np.int32)
        jj = np.array([e.j for e in self.edges], dtype=np.int32)
        d_pos = np.array([e.d_pos for e in self.edges], dtype=np.float64)
        d_yaw = np.array([e.d_yaw for e in self.edges], dtype=np.float64)
        w_pos = np.array([e.w_pos for e in self.edges], dtype=np.float64)
        w_yaw = np.array([e.w_yaw for e in self.edges], dtype=np.float64)
        is_loop = np.array([e.is_loop for e in self.edges], dtype=bool)

        for _ in range(max_iters):
            rows, cols, vals = [], [], []
            r_vec = np.zeros(4 * m, dtype=np.float64)

            ti = x.reshape(n, 4)[ii, :3]
            tj = x.reshape(n, 4)[jj, :3]
            psii = x.reshape(n, 4)[ii, 3]
            psij = x.reshape(n, 4)[jj, 3]

            dt = tj - ti
            c = np.cos(psii)
            s = np.sin(psii)

            # r_pos = Rz(-psii) @ dt - d_pos
            rx = c * dt[:, 0] + s * dt[:, 1] - d_pos[:, 0]
            ry = -s * dt[:, 0] + c * dt[:, 1] - d_pos[:, 1]
            rz = dt[:, 2] - d_pos[:, 2]
            ryaw = wrap_angle_arr((psij - psii) - d_yaw)

            # Huber robust scaling on loop edges
            err_norm = np.sqrt(rx ** 2 + ry ** 2 + rz ** 2 + 0.25 * ryaw ** 2)
            huber = np.where(is_loop & (err_norm > 0.25), 0.25 / np.maximum(err_norm, 1e-6), 1.0)
            sp_w = np.sqrt(w_pos * huber)
            sy_w = np.sqrt(w_yaw * huber)

            r_vec[0::4] = sp_w * rx
            r_vec[1::4] = sp_w * ry
            r_vec[2::4] = sp_w * rz
            r_vec[3::4] = sy_w * ryaw

            # Vectorized COO triplet assembly for J (4m x 4n)
            e_idx = np.arange(m, dtype=np.int32)
            r0, r1, r2, r3 = 4 * e_idx, 4 * e_idx + 1, 4 * e_idx + 2, 4 * e_idx + 3
            ci0, ci1, ci2, ci3 = 4 * ii, 4 * ii + 1, 4 * ii + 2, 4 * ii + 3
            cj0, cj1, cj2, cj3 = 4 * jj, 4 * jj + 1, 4 * jj + 2, 4 * jj + 3

            dpsi_x = -s * dt[:, 0] + c * dt[:, 1]
            dpsi_y = -c * dt[:, 0] - s * dt[:, 1]

            triplets = [
                # rx derivatives
                (r0, ci0, -sp_w * c), (r0, ci1, -sp_w * s), (r0, ci3, sp_w * dpsi_x),
                (r0, cj0, sp_w * c), (r0, cj1, sp_w * s),
                # ry derivatives
                (r1, ci0, sp_w * s), (r1, ci1, -sp_w * c), (r1, ci3, sp_w * dpsi_y),
                (r1, cj0, -sp_w * s), (r1, cj1, sp_w * c),
                # rz derivatives
                (r2, ci2, -sp_w), (r2, cj2, sp_w),
                # ryaw derivatives
                (r3, ci3, -sy_w), (r3, cj3, sy_w),
            ]
            for rr, cc, vv in triplets:
                rows.append(rr)
                cols.append(cc)
                vals.append(vv)

            J = sp.coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(4 * m, 4 * n)).tocsc()
            # Fix gauge on KF 0 (variables 0..3) and solve active variables 4..4n-1
            J_act = J[:, 4:]
            H = J_act.T @ J_act + 1e-4 * sp.eye(4 * (n - 1), format="csc")
            b = -(J_act.T @ r_vec)
            dx = spla.spsolve(H, b)
            if not np.all(np.isfinite(dx)):
                break
            x[4:] += dx
            x[3::4] = wrap_angle_arr(x[3::4])
            if float(np.linalg.norm(dx)) < 1e-4:
                break

        for kf in self.keyframes:
            base = 4 * kf.kf_id
            kf.opt_xyz = x[base:base + 3].copy()
            kf.opt_yaw = float(x[base + 3])

    def _publish_loop_viz(self):
        now = self.get_clock().now().to_msg()
        with self.lock:
            kfs = list(self.keyframes)
            loops = list(self.loop_pairs)

        path_msg = Path()
        path_msg.header.stamp = now
        path_msg.header.frame_id = self.viz_frame
        for kf in kfs:
            T = kf.T_opt()
            q = Rotation.from_matrix(T[:3, :3]).as_quat()
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(T[0, 3])
            ps.pose.position.y = float(T[1, 3])
            ps.pose.position.z = float(T[2, 3])
            ps.pose.orientation.x = float(q[0])
            ps.pose.orientation.y = float(q[1])
            ps.pose.orientation.z = float(q[2])
            ps.pose.orientation.w = float(q[3])
            path_msg.poses.append(ps)
        self.pub_path_loop.publish(path_msg)
        if self.publish_map_tf:
            self.pub_map_path.publish(path_msg)

        if loops:
            mk = Marker()
            mk.header.stamp = now
            mk.header.frame_id = self.viz_frame
            mk.ns = "loop_closures"
            mk.id = 0
            mk.type = Marker.LINE_LIST
            mk.action = Marker.ADD
            mk.scale.x = 0.05
            mk.color.r = 1.0
            mk.color.g = 0.85
            mk.color.b = 0.0
            mk.color.a = 1.0
            for i_id, j_id in loops:
                pi = kfs[i_id].opt_xyz
                pj = kfs[j_id].opt_xyz
                mk.points.append(Point(x=float(pi[0]), y=float(pi[1]), z=float(pi[2])))
                mk.points.append(Point(x=float(pj[0]), y=float(pj[1]), z=float(pj[2])))
            self.pub_markers.publish(mk)

    def _build_global_cloud(self) -> np.ndarray:
        with self.lock:
            kfs = list(self.keyframes)
        if not kfs:
            return np.zeros((0, 3), dtype=np.float32)
        clouds = []
        for kf in kfs:
            T = kf.T_opt()
            clouds.append((T[:3, :3] @ kf.cloud_I.T).T + T[:3, 3])
        return voxel_downsample(np.vstack(clouds), 0.12).astype(np.float32)

    def timer_online_map(self):
        pts = self._build_global_cloud()
        if len(pts) > 0:
            self.pub_map_cloud.publish(make_pointcloud2(pts, "map", self.get_clock().now().to_msg()))

    def timer_tf(self):
        with self.lock:
            T = self.T_M_G.copy()
        q = Rotation.from_matrix(T[:3, :3]).as_quat()
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = "map"
        tf_msg.child_frame_id = "global"
        tf_msg.transform.translation.x = float(T[0, 3])
        tf_msg.transform.translation.y = float(T[1, 3])
        tf_msg.transform.translation.z = float(T[2, 3])
        tf_msg.transform.rotation.x = float(q[0])
        tf_msg.transform.rotation.y = float(q[1])
        tf_msg.transform.rotation.z = float(q[2])
        tf_msg.transform.rotation.w = float(q[3])
        self.tf_br.sendTransform(tf_msg)

    def srv_save_map(self, req, res):
        pts = self._build_global_cloud()
        if len(pts) < 100:
            res.success = False
            res.message = "Not enough keyframes accumulated to save map."
            return res

        os.makedirs(self.save_map_dir, exist_ok=True)
        pcd_path = os.path.join(self.save_map_dir, "online_map.pcd")
        pgm_path = os.path.join(self.save_map_dir, "online_map.pgm")
        yaml_path = os.path.join(self.save_map_dir, "online_map.yaml")

        # Save binary float32 x,y,z,intensity PCD
        xyzi = np.column_stack([pts[:, :3], pts[:, 2]]).astype(np.float32)
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z intensity\n"
            "SIZE 4 4 4 4\n"
            "TYPE F F F F\n"
            "COUNT 1 1 1 1\n"
            f"WIDTH {len(xyzi)}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {len(xyzi)}\n"
            "DATA binary\n"
        ).encode("ascii")
        with open(pcd_path, "wb") as f:
            f.write(header)
            f.write(np.ascontiguousarray(xyzi).tobytes())

        # Project obstacle slice into 5 cm 2D PGM + YAML compatible with map_localizer.py
        res_2d = 0.05
        pad = 1.5
        xmin, ymin = float(pts[:, 0].min() - pad), float(pts[:, 1].min() - pad)
        xmax, ymax = float(pts[:, 0].max() + pad), float(pts[:, 1].max() + pad)
        W = max(20, int(math.ceil((xmax - xmin) / res_2d)))
        H = max(20, int(math.ceil((ymax - ymin) / res_2d)))
        grid = np.full((H, W), 205, dtype=np.uint8)

        z_floor = float(np.percentile(pts[:, 2], 5))
        z_ceil = float(np.percentile(pts[:, 2], 95))
        free_pts = pts[(pts[:, 2] <= z_floor + 0.25) | (pts[:, 2] >= z_ceil - 0.25)]
        obs_pts = pts[(pts[:, 2] > z_floor + 0.25) & (pts[:, 2] < z_ceil - 0.25)]

        for sub, val in ((free_pts, 254), (obs_pts, 0)):
            if len(sub) > 0:
                ix = np.clip(np.rint((sub[:, 0] - xmin) / res_2d).astype(np.int32), 0, W - 1)
                iy = np.clip(np.rint((sub[:, 1] - ymin) / res_2d).astype(np.int32), 0, H - 1)
                grid[iy, ix] = val

        cv2.imwrite(pgm_path, np.flipud(grid))
        with open(yaml_path, "w") as f:
            f.write(
                "image: ./online_map.pgm\n"
                f"resolution: {res_2d:.6f}\n"
                f"origin: [{xmin:.6f}, {ymin:.6f}, 0.000000]\n"
                "negate: 0\n"
                "occupied_thresh: 0.65\n"
                "free_thresh: 0.196\n"
                "mode: trinary\n"
            )

        res.success = True
        res.message = f"Saved {len(xyzi)} points to {self.save_map_dir}"
        self.get_logger().info(res.message)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = LoopCloser()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
