# D435 + LPMS-IG1 + OpenVINS（含先验地图定位与回环闭合）

基于 ROS 2 Jazzy 的视觉惯性里程计（VIO）、先验地图 6-DoF 定位与视觉/RGB-D 回环闭合工程：

| 模块 | 位置 | 作用 |
| --- | --- | --- |
| OpenVINS | `ov_core` `ov_init` `ov_msckf` `ov_eval` | 视觉惯性估计器（MSCKF + SLAM），利用对齐深度给 SLAM 特征赋米制初值，含速度显式约束 ZUPT |
| LPMS-IG1 驱动 | `drivers/openzen_driver` | OpenZen ROS 2 驱动（100 Hz 传感器时钟最小延迟对齐、支架轴系旋转、`±16 g` + 双陀螺 `±2000°/s` 防饱和切换） |
| D435 驱动 | `drivers/realsense` | 本机 `realsense2_camera` **4.58.4** + `librealsense` **2.58.4**（848×480 @ 30 Hz 彩色 + 对齐深度，二进制不进 Git） |
| 先验地图定位 | `ov_msckf/scripts/map_localizer.py` | 加载 `.pcd` + `.pgm/.yaml` 先验地图，自动全局搜索 / RViz 点击初值 + 5 Hz 两阶段 Point-to-Plane ICP 实时消除 VIO 漂移 |
| 视觉+RGB-D 回环 | `ov_msckf/scripts/loop_closer.py` | 无需先验地图的独立回环检测（全局描述子 + ORB + 3D-3D Kabsch RANSAC + 重力一致性门控 + ICP 复核）与稀疏 4-DoF 位姿图优化，支持一键导出新地图 |

`drivers/openzen_driver` 基于 LP-Research `openzenros2`，内置 OpenZen SDK（`openzen/`）。Ceres / glog / SuiteSparse 位于 `/home/yunze/.local/cvdeps/prefix/usr`（供 `ov_init` 使用）。

---

## 1. 编译与环境

```bash
# 全量或增量编译（安装到 d435_lpms/install）
/home/yunze/open_vins/d435_lpms/build.sh

# 仅更新 ov_msckf（改了配置、launch 或 Python 节点后）
/home/yunze/open_vins/d435_lpms/build.sh --packages-select ov_msckf
```

每次新开终端先加载环境：

```bash
source /home/yunze/open_vins/d435_lpms/setup_env.sh
```

---

## 2. 启动与运行模式

### 模式 A：先验地图 6-DoF 定位 + 回环（默认）

默认加载 `d435_lpms/maps/co7-1008`（3D 点云 `co7-1008.pcd` + 2D 栅格 `co7-1008.pgm/.yaml`），同时运行前端 VIO、先验地图定位与回环检测：

```bash
ros2 launch ov_msckf d435_lpmsig1.launch.py rviz_enable:=true
```

切换到其他地图目录：

```bash
ros2 launch ov_msckf d435_lpmsig1.launch.py map_dir:=/path/to/your_map rviz_enable:=true
```

- **初始化定位**：
  - **自动全局重定位**：手持设备平移/环视积累约 1.5–2 m 局部三维结构后，自动完成 4-DoF 相关性搜索 + 3D ICP 收敛。
  - **RViz2 一键给初值（最快）**：在 RViz2 工具栏点击 **`2D Pose Estimate`**，在 `/map` 平面图上按当前位置与朝向拖一下，立即完成 3D ICP 精配准。
  - **手动触发重新全局定位**：
    ```bash
    ros2 service call /ov_msckf/relocalize std_srvs/srv/Trigger "{}"
    ```
- **持续跟踪**：采用 16 关键帧紧凑局部子图窗口（最新深度帧 2× 加权）+ 5 Hz 粗到精（`0.45 m -> 0.25 m`）Huber 加权 Point-to-Plane ICP，持续修正 `TF: map -> global`。

### 模式 B：无先验地图独立 SLAM（视觉 + RGB-D 回环闭合 + 导出地图）

在新环境没有先验地图时关闭 `enable_map_loc`，由 `loop_closer.py` 自动接管 `TF: map -> global` 并在线构建闭合三维地图：

```bash
ros2 launch ov_msckf d435_lpmsig1.launch.py enable_map_loc:=false enable_loop_closure:=true rviz_enable:=true
```

走完一圈触发回环闭合（RViz2 中绿线 `/ov_msckf/path_loop` 与连线 `/ov_msckf/loop_markers` 更新）后，可将闭合后的 3D 点云与 2D 栅格地图导出为 `.pcd + .pgm + .yaml`（默认输出至 `d435_lpms/maps/online_loop_map`，之后可直接传给模式 A 的 `map_dir` 复用）：

```bash
ros2 service call /ov_msckf/save_map std_srvs/srv/Trigger "{}"
```

### 模式 C：纯前端 VIO

```bash
ros2 launch ov_msckf d435_lpmsig1.launch.py enable_map_loc:=false enable_loop_closure:=false rviz_enable:=true
```

---

## 3. 核心话题与服务

| 类别 | 名称 | 说明 |
| --- | --- | --- |
| 传感器输入 | `/openzen/data` | LPMS-IG1 100 Hz IMU（已转入机体轴系，硬件时钟戳） |
| 传感器输入 | `/camera/camera/color/image_raw` | D435 848×480 @ 30 Hz RGB8 彩色图 |
| 传感器输入 | `/camera/camera/aligned_depth_to_color/image_raw` | 对齐到彩色像素系的 30 Hz 深度图（Reliable QoS 订阅） |
| VIO 输出 | `/ov_msckf/poseimu` `/ov_msckf/pathimu` | VIO 在重力对齐 `global` 系下的实时位姿与轨迹 |
| 地图定位输出 | `/ov_msckf/pose_in_map` `/ov_msckf/path_in_map` | 消除漂移后在 `map` 系下的 6-DoF 位姿与轨迹 |
| 地图可视化 | `/map` `/map_cloud` `/ov_msckf/submap_in_map` | 2D 占据栅格、3D 地图点云、当前对齐后的局部深度子图 |
| 回环输出 | `/ov_msckf/path_loop` `/ov_msckf/loop_markers` | 4-DoF 位姿图优化后的闭合轨迹与回环约束连线 |
| 交互与服务 | `/initialpose` | RViz2 `2D Pose Estimate` 手动位姿初值 |
| 交互与服务 | `/ov_msckf/relocalize` | 重新触发先验地图全局搜索（`std_srvs/srv/Trigger`） |
| 交互与服务 | `/ov_msckf/save_map` | 导出回环优化后的 `.pcd + .pgm + .yaml` 地图（`std_srvs/srv/Trigger`） |

---

## 4. 硬件标定与防发散要点（已完成固化）

1. **支架轴系旋转 (`imu_frame_rotation_rpy:=0.0,0.0,-90.0`)**
   - 顶视实拍确认连接件上 D435 朝前（`+X_body`），LPMS-IG1 贴纸 `+x` 朝右（`-Y_body`）、`+y` 朝前（`+X_body`）、`+z` 朝上（`+Z_body`），已在 `d435_lpmsig1.launch.py` 默认设为 `0.0,0.0,-90.0`（度）。若更换安装方向再按贴纸调整该参数。
2. **LPMS-IG1 双陀螺防饱和与 100 Hz 时钟同步**
   - 驱动连接时自动设量程为 `AccRange = ±16 g`、`GyrRange = ±2000 deg/s`，关闭传感器内部静止零偏自校准死区，并同时开启高精度 `Gyro I` 与宽量程 `Gyro II` 校准输出。
   - 正常运动使用低噪声 `Gyro I`；当剧烈抖动角速度接近 `Gyro I` 硬件上限（`max(|g1|) >= 350°/s`，硬件满量程 `±400°/s`）时当帧无缝切换至 `Gyro II`（`±2000°/s`），防止姿态积分削顶飞掉。
   - 115200 波特率下收窄输出位集稳定跑满 **100 Hz**，采用最小延迟滤波将传感器硬件计数映射为主机时间（稳态滞后 0.5–1 ms）。
   - **线缆注意**：IG1 的 USB 与 RS232/CAN/RS485 电源线严禁同时接入；单根 M12-USB 线直连即可。
3. **D435 恒定 30 Hz 与重连自恢复**
   - Launch 中已强制 `rgb_camera.auto_exposure_priority:=false`（防止室内弱光自动降帧到 11 Hz 导致运动模糊与 KLT 断链），并开启 `initial_reset:=true` 与 `reconnect_timeout:=2.0`（防止节点重启后深度 ASIC 卡死超时）。
   - 系统已配置两条 udev 规则：`99-lpms-cp210x.rules`（串口免权限）与 `99-realsense-power.rules`（禁用 USB autosuspend）。
4. **相机内参与 IMU 噪声参数**
   - 相机内参已通过 `update_intrinsics.py` 从实机 `CameraInfo` 写入 `config/d435_lpmsig1/kalibr_imucam_chain.yaml`（`fx=605.14, fy=603.84, cx=431.93, cy=251.46 @ 848×480`）。若更换相机可重新采集写回并执行 `build.sh`：
     ```bash
     ros2 run ov_msckf update_intrinsics.py --ros-args -p config_path:=/home/yunze/open_vins/config/d435_lpmsig1/kalibr_imucam_chain.yaml -p camera_info_topic:=/camera/camera/color/camera_info
     ```
   - `config/d435_lpmsig1/kalibr_imu_chain.yaml` 已按实机振动与手持抖动包络调优动态噪声，配合 `UpdaterZeroVelocity` 显式速度约束与遮挡恢复，支持快速甩动后不丢跟、放回桌面迅速收敛。
   - **后续可选精标**：当前 `T_imu_cam` 外参基于结构件名义尺寸与正交安装角，先验地图定位/回环已能实时吸收长距离累积漂移；若需进一步降低纯前端 VIO（模式 C）百米级开环尺度/航向漂移，可用 Kalibr 录制标定板做一次相机-IMU 联合外参标定。
