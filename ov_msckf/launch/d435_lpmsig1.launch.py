"""
Launch file for an Intel RealSense D435 (colour + aligned depth) + LPMS-IG1 rig
running the OpenVINS estimator.

It starts three things:
  1. the RealSense D435 driver (colour stream + depth stream aligned to colour)
  2. the LPMS-IG1 driver (openzen_driver) in the /openzen namespace
  3. the OpenVINS estimator (ov_msckf)

Example:
  ros2 launch ov_msckf d435_lpmsig1.launch.py
  ros2 launch ov_msckf d435_lpmsig1.launch.py rviz_enable:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():

    # ==================================================================
    # Arguments
    # ==================================================================

    launch_args = [
        DeclareLaunchArgument(
            name="config",
            default_value="d435_lpmsig1",
            description="estimator config folder (in ov_msckf/config)",
        ),
        DeclareLaunchArgument(
            name="verbosity",
            default_value="INFO",
            description="ALL, DEBUG, INFO, WARNING, ERROR, SILENT",
        ),
        DeclareLaunchArgument(
            name="rviz_enable",
            default_value="false",
            description="start rviz2 with the OpenVINS visualisation",
        ),
        DeclareLaunchArgument(
            name="sensor_name",
            default_value="",
            description="serial name of the LPMS sensor, empty = first one found",
        ),
        DeclareLaunchArgument(
            name="baudrate",
            default_value="115200",
            description="baud rate of the LPMS serial link; 115200 matches the IG1's persistent streaming output. "
                        "Left at 0 OpenZen negotiates at the sensor default (921600) and the connection times out.",
        ),
        DeclareLaunchArgument(
            name="imu_frame_rotation_rpy",
            default_value="0.0,0.0,-90.0",
            description="rotation (roll, pitch, yaw in deg) bringing the LPMS axes (+x right, +y fwd, +z up on bracket) into ROS body (+x fwd, +y left, +z up)",
        ),
        DeclareLaunchArgument(
            name="use_sensor_timestamp",
            default_value="true",
            description="stamp the IMU with the sensor clock instead of the arrival time",
        ),
        DeclareLaunchArgument(
            name="use_gyro1",
            default_value="true",
            description="use the high precision gyro I instead of the general purpose gyro II",
        ),
        DeclareLaunchArgument(
            name="sampling_rate",
            default_value="0",
            description="IMU streaming rate in Hz (0 = keep the unit's stored config; IG1 supports 5/10/50/100/250/500)",
        ),
        DeclareLaunchArgument(
            name="color_width",
            default_value="848",
            description="width of the colour stream",
        ),
        DeclareLaunchArgument(
            name="color_height",
            default_value="480",
            description="height of the colour stream",
        ),
        DeclareLaunchArgument(
            name="color_fps",
            default_value="30",
            description="frame rate of the colour stream",
        ),
        DeclareLaunchArgument(
            name="enable_map_loc",
            default_value="true",
            description="run 6-DoF prior-map localization against map_dir",
        ),
        DeclareLaunchArgument(
            name="map_dir",
            default_value="/home/yunze/open_vins/d435_lpms/maps/co7-1008",
            description="directory containing the prior .pcd and .yaml/.pgm map",
        ),
        DeclareLaunchArgument(
            name="enable_loop_closure",
            default_value="true",
            description="run visual+RGB-D loop closure and 4-DoF pose-graph optimization",
        ),
    ]

    # ==================================================================
    # The RealSense D435
    # ==================================================================

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py"
            )
        ),
        launch_arguments=[
            # Topic prefix is /<camera_namespace>/<camera_name>/. The estimator yaml
            # subscribes to /camera/camera/color/image_raw and
            # /camera/camera/aligned_depth_to_color/image_raw, so these stay "camera".
            ("camera_namespace", "camera"),
            ("camera_name", "camera"),
            ("enable_color", "true"),
            # RGB8 from the colour imager. OpenVINS converts it to mono8 for tracking.
            ("rgb_camera.color_format", "RGB8"),
            # Keep a strict 30 Hz frame rate in indoor light instead of letting auto-exposure
            # throttle the stream down to 3-11 Hz (which causes motion blur and KLT track loss).
            ("rgb_camera.auto_exposure_priority", "false"),
            # A list of substitutions, not str.format: LaunchConfiguration does not
            # resolve inside a Python format string (it would pass the object repr).
            ("rgb_camera.color_profile", [
                LaunchConfiguration("color_width"), ",",
                LaunchConfiguration("color_height"), ",",
                LaunchConfiguration("color_fps"),
            ]),
            ("enable_depth", "true"),
            ("depth_module.depth_profile", [
                LaunchConfiguration("color_width"), ",",
                LaunchConfiguration("color_height"), ",",
                LaunchConfiguration("color_fps"),
            ]),
            # The depth image is registered into the colour frame, which is what
            # the estimator expects (it looks up the depth at the colour pixel).
            ("align_depth.enable", "true"),
            # We do not use the IMU of the D435, the LPMS-IG1 is our inertial sensor
            ("enable_gyro", "false"),
            ("enable_accel", "false"),
            ("enable_motion", "false"),
            # No point cloud, we only need the raw images
            ("pointcloud.enable", "false"),
            ("enable_sync", "true"),
            ("publish_tf", "true"),
            ("initial_reset", "true"),
            ("reconnect_timeout", "2.0"),
        ],
    )

    # ==================================================================
    # The LPMS-IG1
    # ==================================================================

    lpms = Node(
        package="openzen_driver",
        executable="openzen_node",
        name="lpms_node",
        namespace="openzen",
        output="screen",
        parameters=[
            {"sensor_name": LaunchConfiguration("sensor_name")},
            {"baudrate": LaunchConfiguration("baudrate")},
            # Stamp the IMU messages with the sensor clock. This removes the
            # USB/transport latency jitter from the measurement time.
            {"use_sensor_timestamp": LaunchConfiguration("use_sensor_timestamp")},
            # The high precision gyro I is better suited for VIO than gyro II.
            {"use_gyro1": LaunchConfiguration("use_gyro1")},
            # Target streaming rate (Hz); 0 keeps the unit's stored configuration.
            {"sampling_rate": LaunchConfiguration("sampling_rate")},
            # Rotation bringing the LPMS axes into the ROS body frame (x fwd, y left, z up).
            # The LPMS axis convention is defined by a sticker on the enclosure and
            # differs between units - determine it once and put it here.
            # The node declares a double_array, so the comma-separated string must be
            # wrapped in brackets for launch to yaml-parse it into a float list; a bare
            # "0.0,0.0,0.0" arrives as a string and the node dies on the type mismatch.
            {"imu_frame_rotation_rpy": ["[", LaunchConfiguration("imu_frame_rotation_rpy"), "]"]},
        ],
    )

    # ==================================================================
    # OpenVINS
    # ==================================================================

    ov_msckf = Node(
        package="ov_msckf",
        executable="run_subscribe_msckf",
        name="ov_msckf",
        namespace="ov_msckf",
        output="screen",
        parameters=[
            {"verbosity": LaunchConfiguration("verbosity")},
            {"config_path": PathJoinSubstitution([
                get_package_share_directory("ov_msckf"),
                "config",
                LaunchConfiguration("config"),
                "estimator_config.yaml",
            ])},
        ],
    )

    map_localizer = Node(
        package="ov_msckf",
        executable="map_localizer.py",
        name="map_localizer",
        namespace="ov_msckf",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_map_loc")),
        parameters=[
            {"map_dir": LaunchConfiguration("map_dir")},
            {"imucam_config_path": PathJoinSubstitution([
                get_package_share_directory("ov_msckf"),
                "config",
                LaunchConfiguration("config"),
                "kalibr_imucam_chain.yaml",
            ])},
        ],
    )

    loop_closer = Node(
        package="ov_msckf",
        executable="loop_closer.py",
        name="loop_closer",
        namespace="ov_msckf",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_loop_closure")),
        parameters=[
            # Own TF map->global automatically when running without a prior map (enable_map_loc:=false)
            {"publish_map_tf": PythonExpression([
                "'", LaunchConfiguration("enable_map_loc"), "'.lower() != 'true'"
            ])},
            {"imucam_config_path": PathJoinSubstitution([
                get_package_share_directory("ov_msckf"),
                "config",
                LaunchConfiguration("config"),
                "kalibr_imucam_chain.yaml",
            ])},
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz_enable")),
        arguments=[
            "-d",
            os.path.join(
                get_package_share_directory("ov_msckf"), "launch", "display_map_ros2.rviz"
            ),
            "--ros-args",
            "--log-level",
            "warn",
        ],
    )

    return LaunchDescription(
        launch_args
        + [
            LogInfo(msg="Starting the D435 + LPMS-IG1 OpenVINS + Localization & Loop-Closure rig"),
            realsense,
            lpms,
            ov_msckf,
            map_localizer,
            loop_closer,
            rviz,
        ]
    )
