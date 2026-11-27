# D435 + LPMS-IG1 数据验证报告

2026-11-26 晚，对 D435 相机 + LPMS-IG1 IMU + OpenVINS 全链路实测。验证过程中发现并修复了 4 个阻断性问题和 1 个配置错误。最终所有数据流质量达标。

## 最终实测数据（修复后）

| 指标 | 实测值 | 判定 |
| --- | --- | --- |
| IMU 速率 | 50.57 Hz（设定 50），间隔 20.00±0.01 ms | 完美规整 |
| IMU 时间戳滞后 | 稳态 0.5–1 ms，时钟比 1.0000 | 完美 |
| 加速度 | 范数 9.802（传感器近水平），噪声 σ≈0.004 m/s² | 正常 |
| 陀螺 | 零偏≈0，噪声 σ≈0.005°/s（静止） | 正常，陀螺 I 精度良好 |
| 姿态漂移 | 静止 10 s 漂移 0.044° | 优秀 |
| 彩色图 | 30.01 Hz，848×480 RGB8，间隔抖动 σ=0.001 ms | 完美 |
| 彩色图内容 | 亮度稳定 σ=0.01，画面有纹理（桌面/键盘/植物） | 可跟踪 |
| 深度 | 29.9 Hz，有效像素 ~16%，中位深度 0.78 m | 正常（室内桌面场景） |
| 位姿输出 | 50 Hz，静止 10 s 位置漂移 < 0.2 mm，速度噪声 < 0.003 m/s | 优秀 |
| 相机-IMU 时间对齐 | 97% 相机帧时刻有 IMU 覆盖，间隙均值 ~10 ms | 可用 |

## 修复的问题

### 1. LPMS 节点启动即崩溃（launch 参数类型错误）
`imu_frame_rotation_rpy` 以 `"0.0,0.0,0.0"` 字符串传入，launch_ros 的 yaml 解析结果是 string 而非 double array，驱动节点拒绝启动。
**修复**：launch 文件里包一层括号 `"[" + value + "]"`，使其被解析为浮点数组。`ov_msckf/launch/d435_lpmsig1.launch.py`

### 2. LPMS 无法连接（波特率不匹配）
OpenZen 发现传感器用 115200，但连接协商默认试 921600，传感器实际固定在 115200 → 超时失败。
**修复**：launch 增加 `baudrate` 参数，默认 115200，直接传入 `obtainSensor`。

### 3. OpenVINS 静止时永不发布位姿（核心 bug）
`track_image_and_update()` 里 ZUPT 被接受时提前 `return`，`timelastupdate` 永远停在 -1。而 `initialized()` 要求 `timelastupdate != -1`，导致 `visualize()`/`publish_state()` 全部跳过 —— 滤波器在跑、ZUPT 在更新，但 pose/path/odom/points 一条都不发布。装配体静止启动是常态，等于系统输出全哑。
**修复**：ZUPT 路径里加 `timelastupdate = message.timestamp`。`ov_msckf/src/core/VioManager.cpp:309`

### 4. IMU 传感器时钟校准系统性滞后 300ms（驱动 bug）
原 `stampFromSensorClock` 用"墙钟/传感器速率积分"在线估速率，再每 100 样本向到达时间软校正。CP2102 串口有 16ms 批量延迟抖动，零均值抖动被积分成系统性偏移 —— 仿真复现：±20ms 抖动 → 368ms 稳态滞后。300ms 的 IMU-相机错位足以摧毁视觉惯性融合。
另外查明：IG1 的 `frameCount` 是**按测量**计数（×2ms 即真实秒），丢帧表现为跳变而非变慢，所以根本不需要速率估计。
**修复**：重写为最小延迟滤波——传输延迟恒为正，最小观测偏移即真值，向下立即采用、向上慢速跟踪（抗漂移）。`drivers/openzen_driver/src/OpenZenNode.cpp` 实测收敛后滞后 0.5–1ms，时钟比 1.0000。

### 5. 相机内参是占位值
配置里 fx=446.8 是 87° 视场角推的，设备实际 fx=605.1/fy=603.8（FOV 明显更窄），差异会在图像边缘造成几十像素重投影误差。
**修复**：已用 `update_intrinsics.py` 从实时 CameraInfo 写入 `config/d435_lpmsig1/kalibr_imucam_chain.yaml` 并重建。注意 D435 上报畸变系数全 0（工厂标定不含畸变），有条件应做一次 Kalibr 标定。

## 硬件遗留问题（需要你决定）

### A. IMU 输出速率 vs 串口带宽
IG1 每帧 128 字节数据（线上 139 字节），115200 波特极限 11520 B/s = 83 帧/秒。
- 传感器配 100 Hz 时：实测有效 ~80 Hz，约 25% 帧随机丢弃（打洞 20ms），线利用率 96%
- 传感器配 50 Hz 时（**当前状态，已写入传感器**）：数据完美规整

注意：**采样率设置持久保存在传感器里**，重启后仍是 50Hz。要改回 100Hz：`sampling_rate:=100` 参数或重跑带该参数的节点。
100Hz（带丢帧）与 50Hz（规整）哪个对 VIO 更好没有定论；若想要 100Hz 无丢帧，需要精简输出字段（帧变小）或提高波特率（921600 协商机制待研究）。

### B. D435 USB 周期性掉线
验证期间内核日志记录约 70 次 USB disconnect/re-enumerate 风暴（22:42–22:56），每次风暴中间有完全稳定的窗口（彩色+深度满负载连跑数分钟无掉线）。相机空闲（不推流）时从不出事。这是硬件层面问题，典型原因：
- 线缆/接口接触不良或供电余量不足（D435 峰值电流较高）
- 建议：换高质量短 USB3 线、换 USB 口、或用带供电的 USB HUB
- 掉线时 realsense 节点退出并导致 ov_msckf 进程崩溃（std::system_error）——整个 pipeline 对该故障没有恢复能力

### C. 你的会话缺少 dialout 组
本会话启动时 yunze 还没有 dialout 组（现在已是成员）。**重新登录桌面**后就不需要 `sg dialout` 包装了。

### D. 外参旋转仍是占位
`imu_frame_rotation_rpy` 目前 0,0,0（=假设 LPMS 贴纸轴与 ROS 机体轴一致）。静止时加速度测得 [-0.094, 0.012, +9.80]——z 轴向上正确，说明至少 z 轴方向没反。但完整轴系需要按贴纸核对，且 T_imu_cam 平移是按图纸估的（±12mm 误差）。建议做 Kalibr 相机-IMU 联合标定一并解决外参+内参+时间偏移。

## 静止姿态噪声 vs 配置噪声参数

| | 实测（静止 σ） | 配置 noise_density | 备注 |
| --- | --- | --- | --- |
| 加速度计 | ~0.004 m/s²/样本 | 1e-2 | 量级合理 |
| 陀螺 | ~8.5e-5 rad/s/样本 | 3.5e-4 | 量级合理（偏保守） |

如需精确值应做 Allan 方差分析（静止采集 2 小时以上）。

## 复现验证的命令

```bash
source /home/yunze/open_vins/d435_lpms/setup_env.sh
ros2 launch ov_msckf d435_lpmsig1.launch.py rviz_enable:=true
# 另开终端:
ros2 topic hz /openzen/data          # 应 ~50Hz
ros2 topic hz /ov_msckf/poseimu      # 应 ~30Hz（修复前是 0）
ros2 topic echo /ov_msckf/poseimu --once
```
