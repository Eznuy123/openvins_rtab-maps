#!/usr/bin/env python3
"""Record the LPMS-IG1 IMU stream to CSV for Allan-variance analysis.

Writes: t_recv, stamp_sec, wx, wy, wz [rad/s], ax, ay, az [m/s^2]
Run the rig PERFECTLY STILL for the whole duration.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

OUT = '/home/yunze/open_vins/d435_lpms/allan_imu_record.csv'
DURATION_S = float(sys.argv[1]) if len(sys.argv) > 1 else 2700.0

rclpy.init()
node = Node('allan_recorder')
f = open(OUT, 'w')
f.write('t_recv,stamp,wx,wy,wz,ax,ay,az\n')
f.flush()
count = 0
t_start = time.time()

def cb(m):
    global count
    t = time.time()
    st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    f.write('%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n' % (
        t, st, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
    count += 1
    if count % 500 == 0:
        f.flush()

node.create_subscription(Imu, '/openzen/data', cb, 100)

while time.time() - t_start < DURATION_S and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.2)

f.flush()
f.close()
elapsed = time.time() - t_start
print('DONE: %d samples in %.1f s (%.2f Hz) -> %s' % (count, elapsed, count / elapsed, OUT))
