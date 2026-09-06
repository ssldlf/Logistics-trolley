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
