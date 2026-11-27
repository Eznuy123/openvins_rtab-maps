#!/usr/bin/env python3
"""
Real-time 6-DoF prior-map localizer for OpenVINS + aligned RGB-D depth.

Loads a 3D LiDAR point cloud map (.pcd) and 2D occupancy grid (.pgm + .yaml),
accumulates a rolling 3D local submap from D435 aligned depth in OpenVINS's
gravity-aligned `global` frame, and maintains a drift-free `map -> global` TF
transform via:
  1. Automatic global 4-DoF correlative search + 3D Point-to-Plane ICP, OR
  2. Instant RViz2 "2D Pose Estimate" (/initialpose) click-to-localize,
  3. Continuous 5 Hz Huber-weighted 3D Point-to-Plane ICP tracking.
"""

from collections import deque
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import yaml
from scipy.ndimage import binary_erosion, distance_transform_edt
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def voxel_downsample(pts: np.ndarray, voxel_size: float) -> np.ndarray:
    """Fast vectorized voxel grid downsampling (keeps first/centroid approx)."""
    if len(pts) == 0:
        return pts
    coords = np.floor(pts[:, :3] / voxel_size).astype(np.int64)
    # Shift to non-negative and pack into 1D 64-bit hash key
    mins = coords.min(axis=0)
    c = coords - mins
    # Safe bit-packing up to +/- 100,000 voxels per axis
    keys = (c[:, 0] << 40) | (c[:, 1] << 20) | c[:, 2]
    _, uniq_idx = np.unique(keys, return_index=True)
    return pts[uniq_idx]


def make_pointcloud2(points_xyzi: np.ndarray, frame_id: str, stamp) -> PointCloud2:
    """Zero-loop NumPy serialization to sensor_msgs/PointCloud2."""
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    n = len(points_xyzi)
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
    arr = np.asarray(points_xyzi, dtype=np.float32)
    if arr.ndim == 2 and arr.shape[1] == 3:
        arr = np.column_stack([arr, arr[:, 2]])
    msg.data = np.ascontiguousarray(arr, dtype=np.float32).tobytes()
    return msg


def load_binary_pcd(path: str) -> np.ndarray:
    """Load binary float32 x,y,z,intensity PCD file."""
    with open(path, "rb") as f:
        num_pts = 0
        fields = 4
        data_mode = "binary"
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError(f"Unexpected EOF in PCD header: {path}")
            s = line.decode("ascii", errors="ignore").strip()
            if s.startswith("POINTS"):
                num_pts = int(s.split()[1])
            elif s.startswith("FIELDS"):
                fields = len(s.split()) - 1
            elif s.startswith("DATA"):
                data_mode = s.split()[1]
                break
        if data_mode == "ascii":
            pts = np.loadtxt(f, dtype=np.float32)
        else:
            raw = f.read(num_pts * fields * 4)
            pts = np.frombuffer(raw, dtype=np.float32).reshape(-1, fields)
    if pts.shape[1] < 4:
        pts = np.column_stack([pts[:, :3], pts[:, 2]])
    else:
        pts = pts[:, :4].copy()
    valid = np.isfinite(pts[:, :3]).all(axis=1)
    return pts[valid]


def estimate_normals(pts_xyz: np.ndarray, tree: cKDTree, k: int = 12) -> np.ndarray:
    """Vectorized PCA surface normal estimation."""
    _, idx = tree.query(pts_xyz, k=k, workers=-1)
    neighbors = pts_xyz[idx]  # (N, k, 3)
    centered = neighbors - neighbors.mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", centered, centered)  # (N, 3, 3)
    _, eigvecs = np.linalg.eigh(cov)
    normals = eigvecs[:, :, 0]  # smallest eigenvalue = normal
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = normals / np.maximum(norms, 1e-8)
    return normals.astype(np.float64)


def parse_opencv_yaml_imucam(path: str):
    """Parse T_imu_cam and intrinsics from OpenCV %YAML:1.0 file."""
    with open(path, "r") as f:
        lines = [l for l in f.readlines() if not l.strip().startswith("%YAML")]
    data = yaml.safe_load("".join(lines))
    cam0 = data["cam0"]
    T_imu_cam = np.array(cam0["T_imu_cam"], dtype=np.float64)
    intr = [float(x) for x in cam0["intrinsics"]]
    return T_imu_cam, intr


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def clamp_tilt(R: np.ndarray, max_tilt_rad: float = math.radians(2.5)) -> np.ndarray:
    """Keep gravity alignment of R_map_global within max_tilt_rad."""
    rpy = Rotation.from_matrix(R).as_euler("xyz", degrees=False)
    rpy[0] = float(np.clip(rpy[0], -max_tilt_rad, max_tilt_rad))
    rpy[1] = float(np.clip(rpy[1], -max_tilt_rad, max_tilt_rad))
    return Rotation.from_euler("xyz", rpy, degrees=False).as_matrix()


class MapLocalizer(Node):

    def __init__(self):
        super().__init__("map_localizer")

        self.declare_parameter("map_dir", "")
        self.declare_parameter("imucam_config_path", "")
        self.declare_parameter("pose_topic", "/ov_msckf/poseimu")
        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("auto_global_localize", True)

        map_dir = self.get_parameter("map_dir").value
        imucam_path = self.get_parameter("imucam_config_path").value
        pose_topic = self.get_parameter("pose_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        caminfo_topic = self.get_parameter("camera_info_topic").value
        self.auto_global = bool(self.get_parameter("auto_global_localize").value)

        if not map_dir or not os.path.isdir(map_dir):
            raise RuntimeError(f"Invalid map_dir: '{map_dir}'")

        # Find .yaml and .pcd inside map_dir
        yaml_files = [f for f in os.listdir(map_dir) if f.endswith(".yaml")]
        pcd_files = [f for f in os.listdir(map_dir) if f.endswith(".pcd")]
        if not yaml_files or not pcd_files:
            raise RuntimeError(f"Expected both .yaml and .pcd in {map_dir}")
        self.map_yaml_path = os.path.join(map_dir, yaml_files[0])
        self.map_pcd_path = os.path.join(map_dir, pcd_files[0])

        # Load camera-IMU calibration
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

        t_start = time.time()
        self._load_maps()
        self.get_logger().info(
            f"Loaded map in {time.time() - t_start:.2f}s: "
            f"{len(self.icp_pts)} ICP voxels, floor_z={self.floor_z:.2f}m, ceiling_z={self.ceiling_z:.2f}m"
        )

        # State protected by lock
        self.lock = threading.Lock()
        self.pose_buf = deque(maxlen=300)  # (ts, T_G_I)
        # Keep a compact 16-keyframe (~2 m) window so internal VIO drift inside the
        # local submap stays < 10-15 cm during long uncalibrated walks.
        self.keyframes = deque(maxlen=16)  # each is (N, 3) float64 in global
        self.kf_origins = deque(maxlen=16)  # (p_C_in_G, fwd_G)
        self.latest_scan_G = None
        self.submap_G = np.zeros((0, 3), dtype=np.float64)
        self.last_kf_pos = None
        self.last_kf_R = None

        # Transform T_M_G (map <- global)
        self.T_M_G = np.eye(4, dtype=np.float64)
        self.T_M_G[2, 3] = 0.30  # nominal desk height prior before relocalization
        self.localized = False
        self.global_search_busy = False
        self.last_global_search_time = 0.0
        self.path_poses = []
        self.last_path_pos = None

        # Publishers
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_occ = self.create_publisher(OccupancyGrid, "/map", latched_qos)
        self.pub_map_cloud = self.create_publisher(PointCloud2, "/map_cloud", latched_qos)
        self.pub_submap = self.create_publisher(PointCloud2, "/ov_msckf/submap_in_map", 10)
        self.pub_map_pose = self.create_publisher(PoseWithCovarianceStamped, "/ov_msckf/pose_in_map", 10)
        self.pub_map_path = self.create_publisher(Path, "/ov_msckf/path_in_map", 10)
        self.tf_br = TransformBroadcaster(self)

        # Publish static map topics immediately and refresh periodically so RViz2
        # receives them regardless of Volatile vs TransientLocal subscriber QoS.
        self._publish_static_maps()
        self.create_timer(2.5, self._publish_static_maps)

        # Subscribers
        self.create_subscription(PoseWithCovarianceStamped, pose_topic, self.cb_pose, 50)
        self.create_subscription(Image, depth_topic, self.cb_depth, 10)
        self.create_subscription(CameraInfo, caminfo_topic, self.cb_caminfo, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.cb_initialpose, 10)

        # Relocalize service
        self.create_service(Trigger, "/ov_msckf/relocalize", self.srv_relocalize)

        # Tracking & TF timers
        self.create_timer(1.0 / 30.0, self.timer_tf)
        self.create_timer(0.20, self.timer_icp_track)

        self.get_logger().info(
            "Map localizer ready! Move/pan the camera to accumulate 3D geometry for auto-localization, "
            "or click '2D Pose Estimate' in RViz2 on /map for instant initialization."
        )

    def _load_maps(self):
        with open(self.map_yaml_path, "r") as f:
            meta = yaml.safe_load(f)
        img_path = os.path.join(os.path.dirname(self.map_yaml_path), meta["image"])
        pgm = cv2.imread(img_path, cv2.IMREAD_UNCHANGED)
        if pgm is None:
            raise RuntimeError(f"Could not read PGM image: {img_path}")

        self.res_2d = float(meta["resolution"])
        self.ox_2d, self.oy_2d, _ = [float(v) for v in meta["origin"]]
        self.H_2d, self.W_2d = pgm.shape

        # Load 3D PCD and crop indoor region around 2D map bounds
        raw_pcd = load_binary_pcd(self.map_pcd_path)
        xmin, xmax = self.ox_2d - 2.0, self.ox_2d + self.W_2d * self.res_2d + 2.0
        ymin, ymax = self.oy_2d - 2.0, self.oy_2d + self.H_2d * self.res_2d + 2.0
        mask = (
            (raw_pcd[:, 0] >= xmin)
            & (raw_pcd[:, 0] <= xmax)
            & (raw_pcd[:, 1] >= ymin)
            & (raw_pcd[:, 1] <= ymax)
            & (raw_pcd[:, 2] >= -1.0)
            & (raw_pcd[:, 2] <= 3.2)
        )
        indoor_pcd = raw_pcd[mask]

        # Estimate floor and ceiling Z from histogram peaks
        hist, edges = np.histogram(indoor_pcd[:, 2], bins=80, range=(-0.8, 3.0))
        low_bins = np.where(edges[:-1] < 0.2)[0]
        high_bins = np.where(edges[:-1] > 1.8)[0]
        b_floor = low_bins[np.argmax(hist[low_bins])]
        b_ceil = high_bins[np.argmax(hist[high_bins])]
        self.floor_z = float(0.5 * (edges[b_floor] + edges[b_floor + 1]))
        self.ceiling_z = float(0.5 * (edges[b_ceil] + edges[b_ceil + 1]))

        # Voxel clouds for visualization (15 cm) and ICP (20 cm)
        self.viz_pcd = voxel_downsample(indoor_pcd, 0.15)
        icp_pcd = voxel_downsample(indoor_pcd, 0.20)
        self.icp_pts = icp_pcd[:, :3].astype(np.float64)
        self.tree_3d = cKDTree(self.icp_pts)
        self.icp_normals = estimate_normals(self.icp_pts, self.tree_3d, k=12)

        # Build OccupancyGrid message (row 0 of PGM is top = y_max; flipud for ROS row-major from origin)
        pgm_flipped = np.flipud(pgm)
        occ = np.full(pgm_flipped.shape, -1, dtype=np.int8)
        occ[pgm_flipped >= 210] = 0
        occ[pgm_flipped <= 80] = 100
        self.occ_grid_msg = OccupancyGrid()
        self.occ_grid_msg.info.resolution = self.res_2d
        self.occ_grid_msg.info.width = self.W_2d
        self.occ_grid_msg.info.height = self.H_2d
        self.occ_grid_msg.info.origin.position.x = self.ox_2d
        self.occ_grid_msg.info.origin.position.y = self.oy_2d
        self.occ_grid_msg.info.origin.position.z = self.floor_z
        self.occ_grid_msg.info.origin.orientation.w = 1.0
        self.occ_grid_msg.data = occ.ravel().tolist()

        # Precompute 2D Euclidean distance field (in meters) on flipped grid [iy, ix]
        is_occ = (pgm_flipped <= 80)
        self.dist_2d = (distance_transform_edt(~is_occ) * self.res_2d).astype(np.float32)
        self.dist_2d = np.minimum(self.dist_2d, 0.80)

        # Candidate free-space grid cells (0.40 m stride, >= 0.35 m away from walls)
        is_free = (pgm_flipped >= 210)
        erode_px = max(1, int(round(0.30 / self.res_2d)))
        safe_free = binary_erosion(is_free, iterations=erode_px)
        step_px = max(1, int(round(0.40 / self.res_2d)))
        iy_grid, ix_grid = np.where(safe_free[::step_px, ::step_px])
        iy_grid *= step_px
        ix_grid *= step_px
        self.cand_xy = np.column_stack([
            self.ox_2d + ix_grid * self.res_2d,
            self.oy_2d + iy_grid * self.res_2d,
        ]).astype(np.float32)

    def _publish_static_maps(self):
        now = self.get_clock().now().to_msg()
        self.occ_grid_msg.header.stamp = now
        self.occ_grid_msg.header.frame_id = "map"
        self.pub_occ.publish(self.occ_grid_msg)
        # Colorize map_cloud intensity by Z height for clear 3D visualization in RViz
        viz_xyzi = self.viz_pcd.copy()
        viz_xyzi[:, 3] = viz_xyzi[:, 2]
        self.pub_map_cloud.publish(make_pointcloud2(viz_xyzi, "map", now))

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
            self.pose_buf.append((ts, T_G_I))
            T_M_G = self.T_M_G.copy()
            is_loc = self.localized

        # Publish localized pose & path in map frame
        T_M_I = T_M_G @ T_G_I
        q_mi = Rotation.from_matrix(T_M_I[:3, :3]).as_quat()

        out_pose = PoseWithCovarianceStamped()
        out_pose.header.stamp = msg.header.stamp
        out_pose.header.frame_id = "map"
        out_pose.pose.pose.position.x = float(T_M_I[0, 3])
        out_pose.pose.pose.position.y = float(T_M_I[1, 3])
        out_pose.pose.pose.position.z = float(T_M_I[2, 3])
        out_pose.pose.pose.orientation.x = float(q_mi[0])
        out_pose.pose.pose.orientation.y = float(q_mi[1])
        out_pose.pose.pose.orientation.z = float(q_mi[2])
        out_pose.pose.pose.orientation.w = float(q_mi[3])
        out_pose.pose.covariance = msg.pose.covariance
        self.pub_map_pose.publish(out_pose)

        if is_loc:
            cur_p = T_M_I[:3, 3]
            if self.last_path_pos is None or np.linalg.norm(cur_p - self.last_path_pos) >= 0.03:
                ps = PoseStamped()
                ps.header = out_pose.header
                ps.pose = out_pose.pose.pose
                self.path_poses.append(ps)
                if len(self.path_poses) > 4000:
                    self.path_poses = self.path_poses[::2]
                self.last_path_pos = cur_p.copy()
                path_msg = Path()
                path_msg.header.stamp = msg.header.stamp
                path_msg.header.frame_id = "map"
                path_msg.poses = self.path_poses
                self.pub_map_path.publish(path_msg)

    def _interp_pose(self, ts: float):
        """Interpolate T_G_I at depth timestamp ts."""
        with self.lock:
            if not self.pose_buf:
                return None
            if len(self.pose_buf) == 1:
                dt = abs(ts - self.pose_buf[0][0])
                return self.pose_buf[0][1].copy() if dt < 0.15 else None
            times = [x[0] for x in self.pose_buf]
            if ts <= times[0]:
                return self.pose_buf[0][1].copy() if (times[0] - ts) < 0.10 else None
            if ts >= times[-1]:
                return self.pose_buf[-1][1].copy() if (ts - times[-1]) < 0.10 else None
            idx = int(np.searchsorted(times, ts))
            t0, T0 = self.pose_buf[idx - 1]
            t1, T1 = self.pose_buf[idx]

        if t1 - t0 < 1e-6:
            return T0.copy()
        alpha = float(np.clip((ts - t0) / (t1 - t0), 0.0, 1.0))
        rots = Rotation.from_matrix(np.stack([T0[:3, :3], T1[:3, :3]], axis=0))
        R_interp = Slerp([0.0, 1.0], rots)([alpha])[0].as_matrix()
        p_interp = (1.0 - alpha) * T0[:3, 3] + alpha * T1[:3, 3]
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = R_interp
        T[:3, 3] = p_interp
        return T

    def cb_depth(self, msg: Image):
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        T_G_I = self._interp_pose(ts)
        if T_G_I is None:
            return

        # Parse depth image (16UC1 mm or 32FC1 m) on a 6x6 pixel stride
        stride = 6
        if msg.encoding in ("16UC1", "mono16"):
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)[::stride, ::stride]
            z = depth.astype(np.float32) * 0.001
        elif msg.encoding == "32FC1":
            depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)[::stride, ::stride]
            z = depth
        else:
            return

        valid = np.isfinite(z) & (z >= 0.30) & (z <= 5.0)
        if np.count_nonzero(valid) < 40:
            return

        vv, uu = np.meshgrid(
            np.arange(0, msg.height, stride, dtype=np.float32),
            np.arange(0, msg.width, stride, dtype=np.float32),
            indexing="ij",
        )
        zv = z[valid]
        uv = uu[valid]
        vv_m = vv[valid]
        pts_C = np.column_stack([
            (uv - self.cx) * zv / self.fx,
            (vv_m - self.cy) * zv / self.fy,
            zv,
        ]).astype(np.float64)

        T_G_C = T_G_I @ self.T_I_C
        pts_G = (T_G_C[:3, :3] @ pts_C.T).T + T_G_C[:3, 3]
        pts_G = voxel_downsample(pts_G, 0.10)

        p_cur = T_G_I[:3, 3]
        R_cur = T_G_I[:3, :3]
        add_kf = False
        with self.lock:
            self.latest_scan_G = pts_G
            if self.last_kf_pos is None:
                add_kf = True
            else:
                dp = np.linalg.norm(p_cur - self.last_kf_pos)
                dtheta = Rotation.from_matrix(self.last_kf_R.T @ R_cur).magnitude()
                if dp >= 0.12 or dtheta >= math.radians(8.0):
                    add_kf = True

            if add_kf:
                self.keyframes.append(pts_G)
                self.kf_origins.append((T_G_C[:3, 3].copy(), T_G_C[:3, 2].copy()))
                self.last_kf_pos = p_cur.copy()
                self.last_kf_R = R_cur.copy()
                all_pts = np.vstack(list(self.keyframes))
                self.submap_G = voxel_downsample(all_pts, 0.10)
                if len(self.submap_G) > 4500:
                    idx = np.random.choice(len(self.submap_G), 4500, replace=False)
                    self.submap_G = self.submap_G[idx]

            T_M_G = self.T_M_G.copy()
            submap_copy = self.submap_G.copy()

        # Publish submap in map frame when keyframe added
        if add_kf and len(submap_copy) > 0:
            pts_M = (T_M_G[:3, :3] @ submap_copy.T).T + T_M_G[:3, 3]
            self.pub_submap.publish(make_pointcloud2(pts_M, "map", msg.header.stamp))

    def _run_point_to_plane_icp(
        self,
        pts_G: np.ndarray,
        T_init: np.ndarray,
        max_iters: int = 15,
        max_corr_dist: float = 0.40,
        huber_delta: float = 0.08,
    ):
        """Huber-weighted 6-DoF Point-to-Plane ICP with gravity tilt clamping."""
        T = T_init.copy()
        inlier_ratio = 0.0
        rmse = 999.0

        for _ in range(max_iters):
            R = T[:3, :3]
            t = T[:3, 3]
            pts_M = (R @ pts_G.T).T + t
            dists, idx = self.tree_3d.query(pts_M, workers=-1)
            mask = dists < max_corr_dist
            n_in = int(np.count_nonzero(mask))
            if n_in < 30:
                return T, 0.0, 999.0

            inlier_ratio = n_in / float(len(pts_G))
            p_in = pts_M[mask]
            q_in = self.icp_pts[idx[mask]]
            n_m = self.icp_normals[idx[mask]]

            res = np.einsum("ij,ij->i", p_in - q_in, n_m)
            rmse = float(np.sqrt(np.mean(res ** 2)))

            abs_r = np.abs(res)
            w = np.where(abs_r <= huber_delta, 1.0, huber_delta / np.maximum(abs_r, 1e-6))

            # Jacobian J = [p_in x n_m, n_m] (N_in x 6)
            pxn = np.cross(p_in, n_m)
            J = np.hstack([pxn, n_m])
            Jw = J * w[:, None]
            H = Jw.T @ J
            b = -(Jw.T @ res)

            # Soft prior keeping roll/pitch smooth and preventing under-constrained drift
            H[0, 0] += 50.0
            H[1, 1] += 50.0
            H[2, 2] += 1e-2
            H[3, 3] += 1e-2
            H[4, 4] += 1e-2
            H[5, 5] += 1e-2

            try:
                dx = np.linalg.solve(H, b)
            except np.linalg.LinAlgError:
                break

            dR = Rotation.from_rotvec(dx[:3]).as_matrix()
            R_new = clamp_tilt(dR @ R)
            t_new = dR @ t + dx[3:]
            T[:3, :3] = R_new
            T[:3, 3] = t_new

            if np.linalg.norm(dx[:3]) < 1e-4 and np.linalg.norm(dx[3:]) < 5e-4:
                break

        return T, inlier_ratio, rmse

    def cb_initialpose(self, msg: PoseWithCovarianceStamped):
        """Instant initialization from RViz2 '2D Pose Estimate' tool on /map."""
        with self.lock:
            if not self.pose_buf:
                self.get_logger().warn("Received /initialpose, but no VIO pose received yet.")
                return
            _, T_G_I = self.pose_buf[-1]
            pts_G = self.submap_G.copy() if len(self.submap_G) >= 50 else self.latest_scan_G

        p_click = msg.pose.pose.position
        q_click = msg.pose.pose.orientation
        yaw_click = Rotation.from_quat([q_click.x, q_click.y, q_click.z, q_click.w]).as_euler("xyz")[2]

        # Extract current VIO yaw & roll/pitch so only yaw & translation differ between map and global
        rpy_gi = Rotation.from_matrix(T_G_I[:3, :3]).as_euler("xyz")
        dyaw_base = yaw_click - rpy_gi[2]

        if pts_G is None or len(pts_G) < 40:
            T_M_G = np.eye(4, dtype=np.float64)
            T_M_G[:3, :3] = rot_z(dyaw_base)
            p_I_M = np.array([p_click.x, p_click.y, 0.40], dtype=np.float64)
            T_M_G[:3, 3] = p_I_M - T_M_G[:3, :3] @ T_G_I[:3, 3]
            with self.lock:
                self.T_M_G = T_M_G
                self.localized = True
                self.path_poses.clear()
            self.get_logger().info(f"Initialized from /initialpose at ({p_click.x:.2f}, {p_click.y:.2f})")
            return

        # Search small neighborhood of heights and yaws around user's click via 3D ICP
        pts_icp = pts_G if len(pts_G) <= 1500 else pts_G[np.random.choice(len(pts_G), 1500, replace=False)]
        best_score = -1e9
        best_T = None
        best_inlier = 0.0
        best_rmse = 999.0

        for z_cam in (0.10, 0.45, 0.85, 1.25):
            for dyaw_off in (-0.30, -0.15, 0.0, 0.15, 0.30):
                R_mg = rot_z(dyaw_base + dyaw_off)
                p_I_M = np.array([p_click.x, p_click.y, z_cam], dtype=np.float64)
                T0 = np.eye(4, dtype=np.float64)
                T0[:3, :3] = R_mg
                T0[:3, 3] = p_I_M - R_mg @ T_G_I[:3, 3]
                T_fit, inl, rmse = self._run_point_to_plane_icp(pts_icp, T0, max_iters=15, max_corr_dist=0.55)
                score = inl - 1.5 * rmse
                if score > best_score:
                    best_score = score
                    best_T = T_fit
                    best_inlier = inl
                    best_rmse = rmse

        if best_T is not None:
            with self.lock:
                self.T_M_G = best_T
                self.localized = True
                self.path_poses.clear()
                self.last_path_pos = None
            T_M_I = best_T @ T_G_I
            self.get_logger().info(
                f"Locked onto map via /initialpose! Pose in map = "
                f"({T_M_I[0,3]:.2f}, {T_M_I[1,3]:.2f}, {T_M_I[2,3]:.2f}), "
                f"inliers={best_inlier*100:.1f}%, rmse={best_rmse*100:.1f}cm"
            )

    def srv_relocalize(self, req, res):
        with self.lock:
            self.localized = False
            self.last_global_search_time = 0.0
        res.success = True
        res.message = "Triggered global relocalization"
        return res

    def _global_relocalize_worker(self, submap_G: np.ndarray, T_G_I: np.ndarray, fov_span_deg: float):
        try:
            t0 = time.time()
            p_I_G = T_G_I[:3, 3]

            # Candidate Z offsets (dz = z_map - z_global) from ceiling/floor percentiles + nominal heights
            z_p5 = float(np.percentile(submap_G[:, 2], 4))
            z_p96 = float(np.percentile(submap_G[:, 2], 96))
            cand_dz = [
                0.35 - p_I_G[2],
                0.85 - p_I_G[2],
                self.floor_z - z_p5,
                self.ceiling_z - z_p96,
            ]
            # Deduplicate candidate dz within 15 cm
            dz_list = []
            for dz in cand_dz:
                if -2.0 <= dz <= 2.5 and all(abs(dz - d0) > 0.18 for d0 in dz_list):
                    dz_list.append(dz)
            if not dz_list:
                dz_list = [0.40 - p_I_G[2]]

            # Extract wall/obstacle points (middle Z band) centered around p_I_G[:2] for 2D grid matching
            dz_ref = dz_list[0]
            z_est_M = submap_G[:, 2] + dz_ref
            wall_mask = (z_est_M > self.floor_z + 0.25) & (z_est_M < self.ceiling_z - 0.25)
            wall_pts = submap_G[wall_mask]
            if len(wall_pts) < 40:
                wall_pts = submap_G
            wall_2d = voxel_downsample(np.column_stack([wall_pts[:, :2], np.zeros(len(wall_pts))]), 0.15)[:, :2]
            if len(wall_2d) > 300:
                wall_2d = wall_2d[np.random.choice(len(wall_2d), 300, replace=False)]
            rel_2d = (wall_2d - p_I_G[:2]).astype(np.float32)  # (K, 2)

            # Evaluate 72 yaw angles x all free-space cells on 2D distance field
            yaws = np.linspace(-math.pi, math.pi, 72, endpoint=False, dtype=np.float32)
            cand_xy = self.cand_xy  # (M, 2)
            inv_res = 1.0 / self.res_2d
            W, H = self.W_2d, self.H_2d
            ox, oy = self.ox_2d, self.oy_2d
            dist_2d = self.dist_2d

            scored_peaks = []
            for yaw in yaws:
                c, s = math.cos(float(yaw)), math.sin(float(yaw))
                R2 = np.array([[c, -s], [s, c]], dtype=np.float32)
                rot_pts = rel_2d @ R2.T  # (K, 2)
                # (M, K) grid indices
                gx = np.rint((cand_xy[:, 0:1] + rot_pts[None, :, 0] - ox) * inv_res).astype(np.int32)
                gy = np.rint((cand_xy[:, 1:2] + rot_pts[None, :, 1] - oy) * inv_res).astype(np.int32)
                inb = (gx >= 0) & (gx < W) & (gy >= 0) & (gy < H)
                gx_c = np.clip(gx, 0, W - 1)
                gy_c = np.clip(gy, 0, H - 1)
                d_vals = np.where(inb, dist_2d[gy_c, gx_c], 0.80)
                costs = d_vals.mean(axis=1)
                best_m = int(np.argmin(costs))
                scored_peaks.append((float(costs[best_m]), float(cand_xy[best_m, 0]), float(cand_xy[best_m, 1]), float(yaw)))

            scored_peaks.sort(key=lambda x: x[0])

            # Non-maximum suppression across (x, y, yaw)
            top_cands = []
            for cost, cx, cy, cyaw in scored_peaks:
                distinct = True
                for _, tx, ty, tyaw in top_cands:
                    dyaw = abs((cyaw - tyaw + math.pi) % (2 * math.pi) - math.pi)
                    if math.hypot(cx - tx, cy - ty) < 1.5 and dyaw < math.radians(30.0):
                        distinct = False
                        break
                if distinct:
                    top_cands.append((cost, cx, cy, cyaw))
                    if len(top_cands) >= 10:
                        break

            # 3D Point-to-Plane ICP refinement on top candidates
            pts_icp = submap_G if len(submap_G) <= 1500 else submap_G[np.random.choice(len(submap_G), 1500, replace=False)]
            icp_results = []
            for _, cx, cy, cyaw in top_cands:
                R_mg = rot_z(cyaw)
                for dz in dz_list[:3]:
                    T0 = np.eye(4, dtype=np.float64)
                    T0[:3, :3] = R_mg
                    p_I_M = np.array([cx, cy, p_I_G[2] + dz], dtype=np.float64)
                    T0[:3, 3] = p_I_M - R_mg @ p_I_G
                    T_fit, inl, rmse = self._run_point_to_plane_icp(pts_icp, T0, max_iters=15, max_corr_dist=0.35)
                    # Evaluate tighter 20 cm inlier fraction for ranking
                    pts_M = (T_fit[:3, :3] @ pts_icp.T).T + T_fit[:3, 3]
                    d20, _ = self.tree_3d.query(pts_M, workers=-1)
                    tight_inl = float(np.mean(d20 < 0.20))
                    score = tight_inl - 1.2 * rmse
                    icp_results.append((score, tight_inl, rmse, T_fit))

            icp_results.sort(key=lambda x: x[0], reverse=True)
            best_score, best_inl, best_rmse, best_T = icp_results[0]

            # Check distinct second-best hypothesis to avoid false lock in symmetric cubicles
            second_score = -1e9
            best_p = (best_T @ np.append(p_I_G, 1.0))[:3]
            best_yaw = Rotation.from_matrix(best_T[:3, :3]).as_euler("xyz")[2]
            for sc, _, _, Tc in icp_results[1:]:
                pc = (Tc @ np.append(p_I_G, 1.0))[:3]
                yc = Rotation.from_matrix(Tc[:3, :3]).as_euler("xyz")[2]
                dyaw = abs((yc - best_yaw + math.pi) % (2 * math.pi) - math.pi)
                if np.linalg.norm(pc[:2] - best_p[:2]) > 1.5 or dyaw > math.radians(30.0):
                    second_score = sc
                    break

            margin = best_score - second_score
            dt_ms = (time.time() - t0) * 1000.0

            # Accept if fit is strong AND unambiguous (wider FoV relaxes margin slightly)
            min_margin = 0.05 if fov_span_deg >= 75.0 else 0.10
            if best_inl >= 0.72 and best_rmse <= 0.085 and margin >= min_margin:
                with self.lock:
                    if not self.localized:
                        self.T_M_G = best_T
                        self.localized = True
                        self.path_poses.clear()
                        self.last_path_pos = None
                self.get_logger().info(
                    f"[GLOBAL-LOC] Locked in {dt_ms:.0f}ms! Map pose=({best_p[0]:.2f}, {best_p[1]:.2f}, {best_p[2]:.2f}), "
                    f"inliers={best_inl*100:.1f}%, rmse={best_rmse*100:.1f}cm, margin={margin:.3f}"
                )
            else:
                self.get_logger().info(
                    f"[GLOBAL-LOC] Candidate ({best_p[0]:.2f}, {best_p[1]:.2f}) inliers={best_inl*100:.1f}%, "
                    f"rmse={best_rmse*100:.1f}cm, margin={margin:.3f} (FoV={fov_span_deg:.0f} deg, {dt_ms:.0f}ms) - "
                    f"pan/walk more or click '2D Pose Estimate' in RViz2"
                )
        except Exception as e:
            self.get_logger().warn(f"Global relocalization error: {e}")
        finally:
            with self.lock:
                self.global_search_busy = False

    def timer_icp_track(self):
        with self.lock:
            is_loc = self.localized
            busy = self.global_search_busy
            submap_G = self.submap_G.copy()
            latest_G = None if self.latest_scan_G is None else self.latest_scan_G.copy()
            T_M_G = self.T_M_G.copy()
            T_G_I = self.pose_buf[-1][1].copy() if self.pose_buf else None
            origins = list(self.kf_origins)

        if T_G_I is None or len(submap_G) < 80:
            return

        # Keep RViz submap visualization refreshed in map frame
        pts_viz_M = (T_M_G[:3, :3] @ submap_G.T).T + T_M_G[:3, 3]
        self.pub_submap.publish(make_pointcloud2(pts_viz_M, "map", self.get_clock().now().to_msg()))

        if not is_loc:
            if not self.auto_global or busy or (time.time() - self.last_global_search_time) < 2.5:
                return
            # Compute horizontal FoV span covered by accumulated keyframes
            if origins:
                angs = [math.atan2(fwd[1], fwd[0]) for _, fwd in origins]
                angs_s = sorted(angs)
                gaps = [angs_s[i + 1] - angs_s[i] for i in range(len(angs_s) - 1)]
                gaps.append(2 * math.pi - (angs_s[-1] - angs_s[0]))
                fov_span_deg = math.degrees(2 * math.pi - max(gaps)) + 60.0
            else:
                fov_span_deg = 60.0

            if len(submap_G) >= 150:
                with self.lock:
                    self.global_search_busy = True
                    self.last_global_search_time = time.time()
                threading.Thread(
                    target=self._global_relocalize_worker,
                    args=(submap_G, T_G_I, fov_span_deg),
                    daemon=True,
                ).start()
            return

        # Continuous tracking: weight newest live scan 2x alongside recent submap
        # and run coarse-to-fine ICP so fast walking drift snaps immediately with zero lag.
        if latest_G is not None and len(latest_G) > 50:
            sub_samp = submap_G if len(submap_G) <= 1200 else submap_G[np.random.choice(len(submap_G), 1200, replace=False)]
            lat_samp = latest_G if len(latest_G) <= 600 else latest_G[np.random.choice(len(latest_G), 600, replace=False)]
            pts_track = np.vstack([sub_samp, lat_samp, lat_samp])
        else:
            pts_track = submap_G if len(submap_G) <= 2000 else submap_G[np.random.choice(len(submap_G), 2000, replace=False)]

        T_mid, _, _ = self._run_point_to_plane_icp(pts_track, T_M_G, max_iters=4, max_corr_dist=0.45)
        T_new, inl, rmse = self._run_point_to_plane_icp(pts_track, T_mid, max_iters=6, max_corr_dist=0.25)
        if inl >= 0.35 and rmse < 0.15:
            # Responsive exponential blend on SE(3) eliminating trailing lag
            alpha = 0.55
            dR = Rotation.from_matrix(T_M_G[:3, :3].T @ T_new[:3, :3]).as_rotvec()
            R_blend = clamp_tilt(T_M_G[:3, :3] @ Rotation.from_rotvec(alpha * dR).as_matrix())
            t_blend = (1.0 - alpha) * T_M_G[:3, 3] + alpha * T_new[:3, 3]
            with self.lock:
                self.T_M_G[:3, :3] = R_blend
                self.T_M_G[:3, 3] = t_blend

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


def main(args=None):
    rclpy.init(args=args)
    node = MapLocalizer()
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
