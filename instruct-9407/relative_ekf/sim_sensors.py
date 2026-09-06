#!/usr/bin/env python3
"""无真机：假相机距离/方位、UWB、D435i IMU。本车可带一点偏航，目标缓缓远离。"""
from __future__ import annotations

import math

import rospy
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32


def main() -> None:
    rospy.init_node("relative_ekf_sim_sensors")
    tx0 = float(rospy.get_param("~target_x", 5.0))
    ty = float(rospy.get_param("~target_y", 1.0))
    v = float(rospy.get_param("~speed", 0.2))
    yaw_rate = float(rospy.get_param("~yaw_rate", 0.0))
    rate_hz = float(rospy.get_param("~rate", 50.0))

    pub_imu = rospy.Publisher("/camera/imu", Imu, queue_size=10)
    pub_gyro = rospy.Publisher("/camera/gyro/sample", Imu, queue_size=10)
    pub_dist = rospy.Publisher("/yolo_detect/robot/distance", Float32, queue_size=5)
    pub_bear = rospy.Publisher("/yolo_detect/robot/bearing", Float32, queue_size=5)
    pub_point = rospy.Publisher("/yolo_detect/robot/point", PointStamped, queue_size=5)
    pub_uwb = rospy.Publisher("/uwb/distance", Float32, queue_size=5)

    traveled = 0.0
    yaw = 0.0
    t0 = rospy.Time.now()
    n = 0
    r = rospy.Rate(rate_hz)
    rospy.loginfo("sim_sensors: 目标(%.1f, %.1f) IMU yaw_rate=%.2f", tx0, ty, yaw_rate)
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        dt = (now - t0).to_sec()
        t0 = now
        dt = max(0.0, min(dt, 0.2))
        traveled += v * dt
        yaw += yaw_rate * dt
        # 目标在世界系，本车原地转：相对位置随 yaw 变
        wx, wy = tx0 + traveled, ty
        c, s = math.cos(yaw), math.sin(yaw)
        px = c * wx + s * wy
        py = -s * wx + c * wy
        depth = max(px, 0.05)
        bear = math.atan2(py, depth)
        slant = math.hypot(px, py)

        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = "camera_imu_optical_frame"
        # 光学系：偏航(上) = -gy → gy = -yaw_rate
        imu.angular_velocity.y = -yaw_rate
        imu.linear_acceleration.y = 9.81
        pub_imu.publish(imu)
        pub_gyro.publish(imu)

        n += 1
        if n % 10 == 0:
            pub_dist.publish(Float32(data=depth))
            pub_bear.publish(Float32(data=bear))
            pt = PointStamped()
            pt.header.stamp = now
            pt.header.frame_id = "camera_color_optical_frame"
            pt.point.x = py
            pt.point.z = depth
            pub_point.publish(pt)
            pub_uwb.publish(Float32(data=slant))
        r.sleep()


if __name__ == "__main__":
    main()
