#!/bin/bash
# 在 cotek 工控机上从零安装 nooploop_ws（无需事先存在工作空间）
#
# 用法（在 cotek 上执行）:
#   bash install_uwb_on_linux.sh
#
# 可选环境变量:
#   UWB_WS=/path/to/nooploop_ws   （默认：本脚本所在目录）
#   NLINK_REPO=https://github.com/nooploop-dev/nlink_parser.git

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${UWB_WS:-$SCRIPT_DIR}"
NLINK_REPO="${NLINK_REPO:-https://github.com/nooploop-dev/nlink_parser.git}"
PKG="$WS/src/uwb_distance"

echo "=== Install UWB ROS workspace ==="
echo "Target: $WS"

set +u
source /opt/ros/noetic/setup.bash 2>/dev/null || source /opt/ros/melodic/setup.bash
set -u

mkdir -p "$WS/src"
cd "$WS/src"

if [ ! -d "$WS/src/nlink_parser" ]; then
  echo "[1/4] Cloning nlink_parser (含子模块，首次较慢)..."
  git clone --depth 1 "$NLINK_REPO" nlink_parser
  cd nlink_parser
  git submodule update --init --recursive
  cd "$WS/src"
else
  echo "[1/4] nlink_parser 已存在，跳过 clone"
fi

echo "[2/4] 创建 uwb_distance 包..."
mkdir -p "$PKG/msg" "$PKG/launch" "$PKG/scripts"

cat > "$PKG/package.xml" <<'EOF'
<?xml version="1.0"?>
<package format="2">
  <name>uwb_distance</name>
  <version>0.2.0</version>
  <description>ROS UWB data publisher: ranges and pose from Nooploop nlink_parser</description>
  <maintainer email="user@todo.todo">user</maintainer>
  <license>MIT</license>
  <buildtool_depend>catkin</buildtool_depend>
  <build_depend>message_generation</build_depend>
  <build_depend>roscpp</build_depend>
  <build_depend>rospy</build_depend>
  <build_depend>std_msgs</build_depend>
  <build_depend>nlink_parser</build_depend>
  <exec_depend>message_runtime</exec_depend>
  <exec_depend>roscpp</exec_depend>
  <exec_depend>rospy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>nlink_parser</exec_depend>
  <export/>
</package>
EOF

cat > "$PKG/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 2.8.3)
project(uwb_distance)
find_package(catkin REQUIRED COMPONENTS message_generation roscpp rospy std_msgs nlink_parser)
add_message_files(FILES UwbRange.msg UwbRangeArray.msg UwbPose.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs nlink_parser)
include_directories(${catkin_INCLUDE_DIRS})
catkin_install_python(PROGRAMS scripts/uwb_distance_node.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
EOF

cat > "$PKG/msg/UwbRange.msg" <<'EOF'
uint8 tag_id
uint8 remote_role
uint32 remote_id
float32 distance
float32 fp_rssi
float32 rx_rssi
EOF

cat > "$PKG/msg/UwbRangeArray.msg" <<'EOF'
Header header
uint8 local_role
uint32 local_id
float32 voltage
UwbRange[] ranges
EOF

cat > "$PKG/msg/UwbPose.msg" <<'EOF'
Header header
uint8 local_role
uint8 local_id
float32 voltage
float32[3] pos_3d
float32[3] eop_3d
float32[3] vel_3d
float32[3] angle_3d
float32[4] quaternion
EOF

cat > "$PKG/launch/uwb_distance.launch" <<'EOF'
<launch>
  <arg name="port_name" default="/dev/ttyUSB0"/>
  <arg name="baud_rate" default="921600"/>
  <arg name="frame_topic" default=""/>
  <arg name="publish_pose" default="true"/>
  <arg name="range_topic" default="uwb/ranges"/>
  <arg name="pose_topic" default="uwb/pose"/>
  <node pkg="nlink_parser" type="linktrack" name="linktrack_parser" output="screen">
    <param name="port_name" value="$(arg port_name)"/>
    <param name="baud_rate" value="$(arg baud_rate)"/>
  </node>
  <node pkg="uwb_distance" type="uwb_distance_node.py" name="uwb_distance_node" output="screen">
    <param name="frame_topic" value="$(arg frame_topic)"/>
    <param name="publish_pose" value="$(arg publish_pose)"/>
    <param name="range_topic" value="$(arg range_topic)"/>
    <param name="pose_topic" value="$(arg pose_topic)"/>
  </node>
</launch>
EOF

cat > "$PKG/launch/uwb_distance_only.launch" <<'EOF'
<launch>
  <arg name="frame_topic" default=""/>
  <arg name="publish_pose" default="true"/>
  <arg name="range_topic" default="uwb/ranges"/>
  <arg name="pose_topic" default="uwb/pose"/>
  <node pkg="uwb_distance" type="uwb_distance_node.py" name="uwb_distance_node" output="screen">
    <param name="frame_topic" value="$(arg frame_topic)"/>
    <param name="publish_pose" value="$(arg publish_pose)"/>
    <param name="range_topic" value="$(arg range_topic)"/>
    <param name="pose_topic" value="$(arg pose_topic)"/>
  </node>
</launch>
EOF

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NODE_SRC=""
for candidate in \
  "$SCRIPT_DIR/src/uwb_distance/scripts/uwb_distance_node.py" \
  "$SCRIPT_DIR/uwb_distance_node.py" \
  "$SCRIPT_DIR/scripts/uwb_distance_node.py"; do
  if [ -f "$candidate" ]; then
    NODE_SRC="$candidate"
    break
  fi
done

if [ -n "$NODE_SRC" ]; then
  cp "$NODE_SRC" "$PKG/scripts/uwb_distance_node.py"
else
  cat > "$PKG/scripts/uwb_distance_node.py" <<'PYEOF'
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from std_msgs.msg import Header
from nlink_parser.msg import (
    LinktrackNodeframe2,
    LinktrackNodeframe3,
    LinktrackNodeframe4,
    LinktrackNodeframe5,
)
from uwb_distance.msg import UwbRange, UwbRangeArray, UwbPose


class UwbDistanceNode(object):
    FRAME_TOPIC_MAP = {
        "nlink_linktrack_nodeframe2": LinktrackNodeframe2,
        "nlink_linktrack_nodeframe3": LinktrackNodeframe3,
        "nlink_linktrack_nodeframe4": LinktrackNodeframe4,
        "nlink_linktrack_nodeframe5": LinktrackNodeframe5,
    }

    def __init__(self):
        self.frame_topic = rospy.get_param("~frame_topic", "")
        self.publish_pose = rospy.get_param("~publish_pose", True)
        self.range_topic = rospy.get_param("~range_topic", "uwb/ranges")
        self.pose_topic = rospy.get_param("~pose_topic", "uwb/pose")
        self.pub_ranges = rospy.Publisher(self.range_topic, UwbRangeArray, queue_size=50)
        self.pub_pose = None
        if self.publish_pose:
            self.pub_pose = rospy.Publisher(self.pose_topic, UwbPose, queue_size=50)
        if self.frame_topic:
            self._subscribe_single(self.frame_topic)
        else:
            for topic, msg_type in self.FRAME_TOPIC_MAP.items():
                rospy.Subscriber(topic, msg_type, self._dispatch_cb, callback_args=topic, queue_size=50)
        rospy.loginfo("uwb_distance_node started: ranges=%s, pose=%s", self.range_topic, self.pose_topic if self.publish_pose else "disabled")

    def _subscribe_single(self, topic):
        if topic not in self.FRAME_TOPIC_MAP:
            rospy.logfatal("Unsupported frame_topic '%s'", topic)
            rospy.signal_shutdown("invalid frame_topic")
            return
        msg_type = self.FRAME_TOPIC_MAP[topic]
        rospy.Subscriber(topic, msg_type, self._dispatch_cb, callback_args=topic, queue_size=50)

    def _dispatch_cb(self, frame, topic):
        if topic == "nlink_linktrack_nodeframe2":
            self._nodeframe2_cb(frame)
        elif topic == "nlink_linktrack_nodeframe3":
            self._nodeframe3_cb(frame)
        elif topic == "nlink_linktrack_nodeframe4":
            self._nodeframe4_cb(frame)
        elif topic == "nlink_linktrack_nodeframe5":
            self._nodeframe5_cb(frame)

    @staticmethod
    def _make_range(remote_role, remote_id, distance, fp_rssi=0.0, rx_rssi=0.0, tag_id=0):
        item = UwbRange()
        item.tag_id = tag_id
        item.remote_role = remote_role
        item.remote_id = remote_id
        item.distance = distance
        item.fp_rssi = fp_rssi
        item.rx_rssi = rx_rssi
        return item

    def _publish_ranges(self, local_role, local_id, voltage, ranges):
        if not ranges:
            return
        msg = UwbRangeArray()
        msg.header = Header(stamp=rospy.Time.now())
        msg.local_role = local_role
        msg.local_id = local_id
        msg.voltage = voltage
        msg.ranges = ranges
        self.pub_ranges.publish(msg)

    def _publish_pose(self, frame):
        if self.pub_pose is None:
            return
        msg = UwbPose()
        msg.header = Header(stamp=rospy.Time.now())
        msg.local_role = frame.role
        msg.local_id = frame.id
        msg.voltage = frame.voltage
        msg.pos_3d = list(frame.pos_3d)
        msg.eop_3d = list(frame.eop_3d)
        msg.vel_3d = list(frame.vel_3d)
        msg.angle_3d = list(frame.angle_3d)
        msg.quaternion = list(frame.quaternion)
        self.pub_pose.publish(msg)

    def _nodeframe2_cb(self, frame):
        ranges = [self._make_range(n.role, n.id, n.dis, n.fp_rssi, n.rx_rssi) for n in frame.nodes]
        self._publish_ranges(frame.role, frame.id, frame.voltage, ranges)
        self._publish_pose(frame)

    def _nodeframe3_cb(self, frame):
        ranges = [self._make_range(n.role, n.id, n.dis, n.fp_rssi, n.rx_rssi) for n in frame.nodes]
        self._publish_ranges(frame.role, frame.id, frame.voltage, ranges)

    def _nodeframe5_cb(self, frame):
        ranges = [self._make_range(n.role, n.id, n.dis, n.fp_rssi, n.rx_rssi) for n in frame.nodes]
        self._publish_ranges(frame.role, frame.id, frame.voltage, ranges)

    def _nodeframe4_cb(self, frame):
        ranges = []
        for tag in frame.tags:
            for anchor in tag.anchors:
                ranges.append(self._make_range(0, anchor.id, anchor.dis, tag_id=tag.id))
        self._publish_ranges(frame.role, frame.id, frame.voltage, ranges)


def main():
    rospy.init_node("uwb_distance_node")
    UwbDistanceNode()
    rospy.spin()


if __name__ == "__main__":
    main()
PYEOF
fi
chmod +x "$PKG/scripts/uwb_distance_node.py"

echo "[3/4] catkin_make ..."
cd "$WS"
catkin_make -DCMAKE_BUILD_TYPE=Release

if [ ! -f "$WS/devel/setup.bash" ]; then
  echo "Error: build failed, $WS/devel/setup.bash not found"
  exit 1
fi

echo "[4/4] 完成"
echo ""
echo "以后每次使用前:"
echo "  source $WS/devel/setup.bash"
echo ""
echo "启动 UWB:"
echo "  roslaunch uwb_distance uwb_distance.launch port_name:=/dev/ttyUSB0 baud_rate:=921600"
echo ""
echo "查看数据:"
echo "  rostopic echo /uwb/ranges"
echo "  rostopic echo /uwb/pose"
