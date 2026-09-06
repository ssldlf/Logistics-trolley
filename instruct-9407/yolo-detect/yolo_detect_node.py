#!/usr/bin/env python3
"""YOLO + RealSense：检测 robot/shelf，跟踪补帧 + 尺寸门控，发布距离方位与 valid。"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32, String

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from geometry import (  # noqa: E402
    depth_image_to_meters,
    parse_camera_k,
    range_bearing_from_box,
    size_gate_ok,
)
from tracker import MultiClassTracker  # noqa: E402


def _name_to_id(names: dict, target: str) -> int | None:
    target = target.lower()
    for k, v in names.items():
        if str(v).lower() == target:
            return int(k)
    return None


def _bgr_to_imgmsg(bgr: np.ndarray, header) -> Image:
    img = np.ascontiguousarray(bgr)
    if img.dtype != np.uint8:
        img = img.astype(np.uint8, copy=False)
    if img.ndim == 2:
        img = np.repeat(img[:, :, None], 3, axis=2)
    elif img.shape[2] == 4:
        img = img[:, :, :3]
    msg = Image()
    msg.header = header
    msg.height = int(img.shape[0])
    msg.width = int(img.shape[1])
    msg.encoding = "bgr8"
    msg.is_bigendian = False
    msg.step = msg.width * 3
    msg.data = img.tobytes()
    return msg


class ClassPubs:
    def __init__(self, prefix: str) -> None:
        self.pub_dist = rospy.Publisher(f"{prefix}/distance", Float32, queue_size=1)
        self.pub_bear = rospy.Publisher(f"{prefix}/bearing", Float32, queue_size=1)
        self.pub_bear_deg = rospy.Publisher(f"{prefix}/bearing_deg", Float32, queue_size=1)
        self.pub_point = rospy.Publisher(f"{prefix}/point", PointStamped, queue_size=1)
        self.pub_valid = rospy.Publisher(f"{prefix}/valid", Bool, queue_size=1)
        self.pub_source = rospy.Publisher(f"{prefix}/source", String, queue_size=1)

    def publish(
        self,
        header,
        distance_m: float,
        bearing_rad: float,
        x_cam_m: float,
        valid: bool,
        source: str,
    ) -> None:
        self.pub_valid.publish(Bool(data=bool(valid)))
        self.pub_source.publish(String(data=source))
        if not valid:
            return
        self.pub_dist.publish(Float32(data=float(distance_m)))
        self.pub_bear.publish(Float32(data=float(bearing_rad)))
        self.pub_bear_deg.publish(Float32(data=math.degrees(bearing_rad)))
        pt = PointStamped()
        pt.header = header
        pt.point.x = float(x_cam_m)
        pt.point.y = 0.0
        pt.point.z = float(distance_m)
        self.pub_point.publish(pt)


class YoloRangeNode:
    def __init__(self) -> None:
        root = os.path.expanduser(rospy.get_param("~root", "~/instruct-9407/yolo-detect"))
        model_path = rospy.get_param("~model_path", os.path.join(root, "best.pt"))
        self.target_class = str(rospy.get_param("~target_class", "robot")).lower()
        classes_param = str(rospy.get_param("~publish_classes", "robot,shelf"))
        self.publish_classes = [c.strip().lower() for c in classes_param.split(",") if c.strip()]
        if self.target_class not in self.publish_classes:
            self.publish_classes.insert(0, self.target_class)

        self.conf = float(rospy.get_param("~conf", 0.55))
        self.iou = float(rospy.get_param("~iou", 0.45))
        self.imgsz = int(rospy.get_param("~imgsz", 640))
        self.device = str(rospy.get_param("~device", "cpu"))
        self.enable_track = bool(rospy.get_param("~enable_track", True))
        self.max_miss = int(rospy.get_param("~track_max_miss", 12))
        self.size_tol = float(rospy.get_param("~size_tol_ratio", 0.55))
        # 期望目标宽度（米）；<=0 关闭尺寸门控
        self.expect_w = {
            "robot": float(rospy.get_param("~robot_width_m", 0.25)),
            "shelf": float(rospy.get_param("~shelf_width_m", 1.20)),
        }
        self.rgb_topic = str(rospy.get_param("~rgb_topic", "/camera/color/image_raw"))
        self.depth_topic = str(
            rospy.get_param("~depth_topic", "/camera/aligned_depth_to_color/image_raw")
        )
        self.info_topic = str(rospy.get_param("~info_topic", "/camera/color/camera_info"))

        if not os.path.isfile(model_path):
            raise FileNotFoundError(f"模型不存在: {model_path}")

        from ultralytics import YOLO

        rospy.loginfo("加载模型: %s", model_path)
        self.model = YOLO(model_path)
        self.names = self.model.names or {}
        self.target_id = _name_to_id(self.names, self.target_class)
        if self.target_id is None and self.names:
            rospy.logwarn("未找到类别 %s，将使用 class_id=0", self.target_class)
            self.target_id = 0

        self.bridge = CvBridge()
        self.fx = self.fy = self.cx = self.cy = None
        self._info_sub = rospy.Subscriber(self.info_topic, CameraInfo, self._info_cb, queue_size=1)

        self.tracker = MultiClassTracker(iou_thresh=0.25, max_miss=self.max_miss)
        self.class_pubs = {
            c: ClassPubs(f"/yolo_detect/{c}") for c in self.publish_classes
        }

        self.pub_det = rospy.Publisher("/yolo_detect/detections", String, queue_size=1)
        self.pub_vis = rospy.Publisher("/yolo_detect/debug_image", Image, queue_size=1)
        # 兼容旧话题：指向 target_class
        self._legacy = self.class_pubs.get(self.target_class)

        rgb_sub = Subscriber(self.rgb_topic, Image)
        depth_sub = Subscriber(self.depth_topic, Image)
        self.sync = ApproximateTimeSynchronizer([rgb_sub, depth_sub], queue_size=5, slop=0.08)
        self.sync.registerCallback(self._cb)

        rospy.loginfo(
            "yolo_detect 就绪 classes=%s track=%s rgb=%s",
            self.publish_classes,
            self.enable_track,
            self.rgb_topic,
        )

    def _info_cb(self, msg: CameraInfo) -> None:
        self.fx, self.fy, self.cx, self.cy = parse_camera_k(msg)

    def _gate_det(self, item: dict) -> bool:
        dist = item.get("distance_m")
        if dist is None or self.fx is None:
            return False
        cname = str(item.get("class_name") or "").lower()
        exp = self.expect_w.get(cname, 0.0)
        if exp <= 0.05:
            return True
        return size_gate_ok(item["xyxy"], float(dist), self.fx, exp, self.size_tol)

    def _publish_track(self, header, cname: str, track) -> None:
        pubs = self.class_pubs.get(cname)
        if pubs is None or track is None:
            if pubs is not None:
                pubs.pub_valid.publish(Bool(data=False))
            return
        if track.distance_m is None or track.bearing_rad is None:
            pubs.pub_valid.publish(Bool(data=False))
            return
        item = {
            "xyxy": track.xyxy,
            "distance_m": track.distance_m,
            "class_name": cname,
        }
        gate_ok = self._gate_det(item)
        is_detect = track.source == "detect"
        valid = bool(gate_ok and is_detect)
        x_cam = float(track.x_cam_m) if track.x_cam_m is not None else 0.0
        # 仅 detect + 尺寸门控通过才发 distance（给 EKF）
        pubs.pub_valid.publish(Bool(data=valid))
        pubs.pub_source.publish(String(data=track.source if gate_ok else "size_reject"))
        if not valid:
            return
        pubs.pub_dist.publish(Float32(data=float(track.distance_m)))
        pubs.pub_bear.publish(Float32(data=float(track.bearing_rad)))
        pubs.pub_bear_deg.publish(Float32(data=math.degrees(float(track.bearing_rad))))
        pt = PointStamped()
        pt.header = header
        pt.point.x = x_cam
        pt.point.y = 0.0
        pt.point.z = float(track.distance_m)
        pubs.pub_point.publish(pt)

    def _cb(self, rgb_msg: Image, depth_msg: Image) -> None:
        if self.fx is None:
            return
        try:
            bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth_m = depth_image_to_meters(depth_msg, self.bridge)
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "图像转换失败: %s", exc)
            return

        t0 = time.perf_counter()
        results = self.model.predict(
            source=bgr,
            imgsz=self.imgsz,
            conf=self.conf,
            iou=self.iou,
            device=self.device,
            verbose=False,
        )
        infer_ms = (time.perf_counter() - t0) * 1000.0
        r0 = results[0]
        boxes = r0.boxes
        dets = []

        if boxes is not None:
            for b in boxes:
                cid = int(b.cls.item())
                score = float(b.conf.item())
                xyxy = [int(v) for v in b.xyxy[0].tolist()]
                cname = str(self.names.get(cid, str(cid))).lower()
                dist, bear, x_cam = range_bearing_from_box(
                    xyxy, depth_m, self.fx, self.fy, self.cx, self.cy
                )
                item = {
                    "class_id": cid,
                    "class_name": cname,
                    "score": score,
                    "xyxy": xyxy,
                    "distance_m": dist,
                    "bearing_rad": bear,
                    "bearing_deg": math.degrees(bear) if bear is not None else None,
                    "x_cam_m": x_cam,
                    "size_ok": None,
                }
                if dist is not None:
                    item["size_ok"] = self._gate_det(item)
                dets.append(item)

        tracks_out = {}
        for cname in self.publish_classes:
            if self.enable_track:
                # 仅用过尺寸门控的检测更新轨迹，减少误检粘住
                gated = [
                    d
                    for d in dets
                    if str(d.get("class_name")).lower() == cname
                    and d.get("distance_m") is not None
                    and d.get("size_ok", True)
                ]
                tr = self.tracker.update(cname, gated if gated else [])
            else:
                tr = None
                best = None
                for d in dets:
                    if str(d.get("class_name")).lower() != cname:
                        continue
                    if d.get("distance_m") is None or not d.get("size_ok", True):
                        continue
                    if best is None or float(d["score"]) > float(best["score"]):
                        best = d
                if best is not None:
                    from tracker import Track

                    tr = Track(
                        track_id=0,
                        class_name=cname,
                        xyxy=best["xyxy"],
                        score=float(best["score"]),
                        distance_m=float(best["distance_m"]),
                        bearing_rad=best.get("bearing_rad"),
                        bearing_deg=best.get("bearing_deg"),
                        x_cam_m=best.get("x_cam_m"),
                        source="detect",
                    )
            tracks_out[cname] = tr
            self._publish_track(rgb_msg.header, cname, tr)

        payload = {
            "stamp": rgb_msg.header.stamp.to_sec(),
            "frame_id": rgb_msg.header.frame_id,
            "inference_ms": round(infer_ms, 2),
            "target_class": self.target_class,
            "publish_classes": self.publish_classes,
            "detections": dets,
            "tracks": {
                c: None
                if t is None
                else {
                    "track_id": t.track_id,
                    "source": t.source,
                    "score": t.score,
                    "xyxy": t.xyxy,
                    "distance_m": t.distance_m,
                    "bearing_rad": t.bearing_rad,
                    "bearing_deg": t.bearing_deg,
                    "miss": t.miss,
                }
                for c, t in tracks_out.items()
            },
        }
        self.pub_det.publish(String(data=json.dumps(payload, ensure_ascii=False)))

        if self.pub_vis.get_num_connections() > 0:
            try:
                import cv2

                # 用原图自绘：只画过跟踪/门控的目标 + track_id（避免 r0.plot 把误检全画上）
                vis = bgr.copy()
                for d in dets:
                    if d.get("size_ok") is False:
                        x1, y1, x2, y2 = d["xyxy"]
                        cv2.rectangle(vis, (x1, y1), (x2, y2), (80, 80, 80), 1)
                        cv2.putText(
                            vis,
                            f"{d['class_name']}? {d['score']:.2f}",
                            (x1, max(16, y1 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.45,
                            (80, 80, 80),
                            1,
                        )
                y0 = 28
                for cname, tr in tracks_out.items():
                    if tr is None:
                        continue
                    x1, y1, x2, y2 = tr.xyxy
                    color = (0, 255, 0) if tr.source == "detect" else (0, 200, 255)
                    cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
                    label = f"id={tr.track_id} {cname} {tr.score:.2f}"
                    if tr.distance_m is not None:
                        label += f" d={tr.distance_m:.2f}m a={tr.bearing_deg or 0:.1f}deg"
                    label += f" [{tr.source}]"
                    cv2.putText(vis, label, (x1, max(16, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
                    cv2.putText(vis, label, (8, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
                    y0 += 22
                self.pub_vis.publish(_bgr_to_imgmsg(vis, rgb_msg.header))
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "debug_image 发布失败: %s", exc)


def main() -> None:
    rospy.init_node("yolo_detect")
    YoloRangeNode()
    rospy.spin()


if __name__ == "__main__":
    main()
