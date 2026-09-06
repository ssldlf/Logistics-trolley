#!/usr/bin/env python3
"""工控机 ROS 检测节点：订阅 RealSense 彩色图，发布 /detections。"""
from __future__ import annotations

import json
import os
import time

import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String


def _det_to_dict(box, names: dict) -> dict:
    cid = int(box.cls.item())
    xyxy = box.xyxy[0].tolist()
    return {
        "class_id": cid,
        "class_name": names.get(cid, str(cid)),
        "score": float(box.conf.item()),
        "xyxy": [int(v) for v in xyxy],
    }


class YoloDetectNode:
    def __init__(self) -> None:
        model_path = rospy.get_param("~model_path", os.path.expanduser("~/instruct-9407/best.pt"))
        self.conf = float(rospy.get_param("~conf", 0.55))
        self.iou = float(rospy.get_param("~iou", 0.45))
        self.imgsz = int(rospy.get_param("~imgsz", 640))
        self.device = str(rospy.get_param("~device", "cpu"))
        self.image_topic = str(rospy.get_param("~image_topic", "/camera/color/image_raw"))
        self.every_n = max(1, int(rospy.get_param("~every_n", 1)))

        if not os.path.isfile(model_path):
            raise FileNotFoundError(f"模型不存在: {model_path}")

        from ultralytics import YOLO

        rospy.loginfo("加载 YOLO: %s", model_path)
        self.model = YOLO(model_path)
        self.names = self.model.names or {}
        self.bridge = CvBridge()
        self.pub = rospy.Publisher("/detections", String, queue_size=1)
        self.pub_vis = rospy.Publisher("/detections/image", Image, queue_size=1)
        self._n = 0
        self._last_ms = 0.0
        self.sub = rospy.Subscriber(self.image_topic, Image, self.callback, queue_size=1, buff_size=2**24)
        rospy.loginfo(
            "订阅 %s  conf=%.2f iou=%.2f device=%s",
            self.image_topic,
            self.conf,
            self.iou,
            self.device,
        )

    def callback(self, msg: Image) -> None:
        self._n += 1
        if self._n % self.every_n != 0:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "cv_bridge 失败: %s", exc)
            return

        t0 = time.perf_counter()
        results = self.model.predict(
            source=frame,
            imgsz=self.imgsz,
            conf=self.conf,
            iou=self.iou,
            device=self.device,
            verbose=False,
        )
        self._last_ms = (time.perf_counter() - t0) * 1000.0
        r0 = results[0]
        dets = [_det_to_dict(b, self.names) for b in (r0.boxes or [])]

        payload = {
            "stamp": msg.header.stamp.to_sec(),
            "frame_id": msg.header.frame_id,
            "inference_ms": round(self._last_ms, 2),
            "detections": dets,
        }
        self.pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

        if self.pub_vis.get_num_connections() > 0:
            vis = r0.plot()
            vis_msg = self.bridge.cv2_to_imgmsg(vis, encoding="bgr8")
            vis_msg.header = msg.header
            self.pub_vis.publish(vis_msg)

        if self._n % 30 == 0:
            rospy.loginfo("推理 %.1f ms, %d 框", self._last_ms, len(dets))


def main() -> None:
    rospy.init_node("yolo_detect")
    YoloDetectNode()
    rospy.spin()


if __name__ == "__main__":
    main()
