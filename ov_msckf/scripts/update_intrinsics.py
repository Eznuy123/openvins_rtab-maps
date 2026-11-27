#!/usr/bin/env python3
"""
Read the intrinsics of a live camera from its CameraInfo topic and write them
into an OpenVINS kalibr camera chain yaml.

This removes the guesswork from the "intrinsics:" and "distortion_coeffs:"
entries of the config folder, which are otherwise only filled with the values
derived from the nominal field of view.

Example:
  ros2 run ov_msckf update_intrinsics.py --ros-args \
      -p config_path:=/home/yunze/open_vins/config/d435_lpmsig1/kalibr_imucam_chain.yaml \
      -p camera_info_topic:=/camera/camera/color/camera_info
"""

import os
import re
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo

# The lines we are going to replace inside the camera node
RE_INTRINSICS = re.compile(r"^(\s*)intrinsics:\s*\[.*\]\s*(#.*)?$", re.MULTILINE)
RE_DISTORTION = re.compile(r"^(\s*)distortion_coeffs:\s*\[.*\]\s*(#.*)?$", re.MULTILINE)
RE_RESOLUTION = re.compile(r"^(\s*)resolution:\s*\[.*\]\s*(#.*)?$", re.MULTILINE)


class CameraInfoUpdater(Node):

    def __init__(self):
        super().__init__("update_intrinsics")
        self.declare_parameter("config_path", "")
        self.declare_parameter("camera_id", 0)
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("dry_run", False)
        self.config_path = self.get_parameter("config_path").value
        self.camera_id = int(self.get_parameter("camera_id").value)
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.sub = self.create_subscription(CameraInfo, self.camera_info_topic, self.cb, 10)
        self.get_logger().info("waiting for %s ..." % self.camera_info_topic)

    def cb(self, msg):
        # Get the intrinsics out of the K matrix
        fx, fy = msg.k[0], msg.k[4]
        cx, cy = msg.k[2], msg.k[5]
        # The D vector of the plumb_bob model is (k1, k2, t1, t2, k3). OpenVINS
        # pinhole+radtan takes the first 4 coefficients (k1, k2, p1, p2).
        d = list(msg.d) + [0.0] * 4
        k1, k2, p1, p2 = d[0], d[1], d[2], d[3]
        if len(msg.d) > 4 and abs(msg.d[4]) > 1e-6:
            self.get_logger().warn(
                "camera distortion has a nonzero k3 (%.6f); OpenVINS radtan takes 4 coefficients so k3 is "
                "dropped - verify this is acceptable for your lens" % msg.d[4]
            )
        w, h = msg.width, msg.height

        self.get_logger().info(
            "got camera info: %dx%d fx=%.4f fy=%.4f cx=%.4f cy=%.4f dist=[%.6f %.6f %.6f %.6f]"
            % (w, h, fx, fy, cx, cy, k1, k2, p1, p2)
        )

        if not self.config_path:
            self.get_logger().error("no config_path given, nothing to do")
            rclpy.shutdown()
            return

        try:
            with open(self.config_path, "r") as f:
                text = f.read()
        except OSError as e:
            self.get_logger().error("could not read %s: %s" % (self.config_path, e))
            rclpy.shutdown()
            return

        # Only touch the requested camera node
        lines = text.split("\n")
        out = []
        in_cam = False
        cam_id = self.camera_id
        n_intrinsics = n_distortion = n_resolution = 0
        for line in lines:
            m = re.match(r"^cam(\d+):\s*$", line)
            if m:
                in_cam = (int(m.group(1)) == cam_id)
            if in_cam:
                line, n = RE_INTRINSICS.subn(
                    lambda mm: "%sintrinsics: [ %.4f, %.4f, %.4f, %.4f ]%s"
                    % (mm.group(1), fx, fy, cx, cy, ("  " + mm.group(2)) if mm.group(2) else ""),
                    line,
                )
                n_intrinsics += n
                line, n = RE_DISTORTION.subn(
                    lambda mm: "%sdistortion_coeffs: [ %.8f, %.8f, %.8f, %.8f ]%s"
                    % (mm.group(1), k1, k2, p1, p2, ("  " + mm.group(2)) if mm.group(2) else ""),
                    line,
                )
                n_distortion += n
                line, n = RE_RESOLUTION.subn(
                    lambda mm: "%sresolution: [ %d, %d ]%s"
                    % (mm.group(1), w, h, ("  " + mm.group(2)) if mm.group(2) else ""),
                    line,
                )
                n_resolution += n
            out.append(line)
        new_text = "\n".join(out)

        if self.dry_run:
            self.get_logger().info("dry run, not writing the file")
            for line in new_text.split("\n"):
                if re.search(r"intrinsics|distortion_coeffs|resolution", line):
                    self.get_logger().info("would be: %s" % line.strip())
        else:
            # Fail loudly if nothing matched: a silent no-op would leave the
            # placeholder intrinsics in place while appearing to succeed.
            missing = [
                name
                for name, count in (("intrinsics", n_intrinsics), ("distortion_coeffs", n_distortion), ("resolution", n_resolution))
                if count == 0
            ]
            if missing:
                self.get_logger().error(
                    "no substitution happened for: %s - not writing %s (wrong file or camera_id?)"
                    % (", ".join(missing), self.config_path)
                )
                rclpy.shutdown()
                raise SystemExit(1)
            # Atomic write: this file is the only copy of the calibration, a
            # half-written config would be worse than an old one.
            tmp_path = self.config_path + ".tmp"
            with open(tmp_path, "w") as f:
                f.write(new_text)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp_path, self.config_path)
            self.get_logger().info("updated %s" % self.config_path)

        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = CameraInfoUpdater()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
