"""检测框短时跟踪：IoU 关联 + 丢检保持，缓解检测不连续。"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Sequence, Tuple


def iou_xyxy(a: Sequence[float], b: Sequence[float]) -> float:
    ax1, ay1, ax2, ay2 = [float(v) for v in a]
    bx1, by1, bx2, by2 = [float(v) for v in b]
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 1e-9 else 0.0


@dataclass
class Track:
    track_id: int
    class_name: str
    xyxy: List[int]
    score: float
    distance_m: Optional[float] = None
    bearing_rad: Optional[float] = None
    bearing_deg: Optional[float] = None
    x_cam_m: Optional[float] = None
    miss: int = 0
    hits: int = 1
    source: str = "detect"  # detect | track


@dataclass
class MultiClassTracker:
    """按类别独立维护一条「最佳目标」轨迹（头从跟随够用）。"""

    iou_thresh: float = 0.25
    max_miss: int = 12
    _next_id: int = 1
    _tracks: dict = field(default_factory=dict)
#  没有运动预测，对「推框显示」有局限,不更新距离、角度，不影响相对定位，主要用于「跟踪显示」和「丢检保持」。   
    def update(
        self,
        class_name: str,
        detections: Iterable[dict],
    ) -> Optional[Track]:
        """输入同类别检测列表，返回当前跟踪目标（可为跟踪保持帧）。"""
        cname = class_name.lower()
        dets = [d for d in detections if str(d.get("class_name", "")).lower() == cname]
        prev: Optional[Track] = self._tracks.get(cname)

        best = None
        best_score = -1.0
        for d in dets:
            if d.get("distance_m") is None:
                continue
            sc = float(d.get("score") or 0.0)
            if sc > best_score:
                best_score = sc
                best = d

        if best is not None:
            xyxy = [int(v) for v in best["xyxy"]]
            if prev is not None and iou_xyxy(prev.xyxy, xyxy) >= self.iou_thresh:
                prev.xyxy = xyxy
                prev.score = float(best["score"])
                prev.distance_m = float(best["distance_m"])
                prev.bearing_rad = best.get("bearing_rad")
                prev.bearing_deg = best.get("bearing_deg")
                prev.x_cam_m = best.get("x_cam_m")
                prev.miss = 0
                prev.hits += 1
                prev.source = "detect"
                self._tracks[cname] = prev
                return prev
            tr = Track(
                track_id=prev.track_id if prev is not None else self._alloc_id(),
                class_name=cname,
                xyxy=xyxy,
                score=float(best["score"]),
                distance_m=float(best["distance_m"]),
                bearing_rad=best.get("bearing_rad"),
                bearing_deg=best.get("bearing_deg"),
                x_cam_m=best.get("x_cam_m"),
                miss=0,
                hits=(prev.hits + 1) if prev is not None else 1,
                source="detect",
            )
            self._tracks[cname] = tr
            return tr

        if prev is None:
            return None
        prev.miss += 1
        if prev.miss > self.max_miss:
            self._tracks.pop(cname, None)
            return None
        prev.source = "track"
        prev.score = max(0.05, float(prev.score) * 0.92)
        self._tracks[cname] = prev
        return prev

    def _alloc_id(self) -> int:
        tid = self._next_id
        self._next_id += 1
        return tid
