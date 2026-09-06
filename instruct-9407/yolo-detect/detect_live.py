#!/usr/bin/env python3
"""本机实时检测：RealSense D435i / 普通摄像头 / 视频文件。"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = Path.home() / "instruct-9407" / "best.pt"
if not DEFAULT_MODEL.is_file():
    DEFAULT_MODEL = ROOT.parent / "runs" / "detect" / "train-2" / "weights" / "best.pt"


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="YOLO 实时检测")
    p.add_argument(
        "--model",
        type=Path,
        default=DEFAULT_MODEL,
        help="训练权重 best.pt 路径",
    )
    p.add_argument(
        "--source",
        default="realsense",
        help="realsense | 摄像头序号(0) | 视频/图片路径",
    )
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--conf", type=float, default=0.35, help="置信度阈值")
    p.add_argument("--iou", type=float, default=0.45, help="NMS IoU")
    p.add_argument("--headless", action="store_true", help="无窗口（SSH/工控机无桌面时用）")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--device", default="", help="cuda / cpu，默认自动")
    return p.parse_args()


def open_realsense(width: int, height: int, fps: int):
    import pyrealsense2 as rs

    ctx = rs.context()
    devices = list(ctx.devices)
    if not devices:
        raise RuntimeError("未检测到 RealSense，请检查 USB3 连接")
    dev = devices[0]
    sn = dev.get_info(rs.camera_info.serial_number)
    print(f"RealSense: {dev.get_info(rs.camera_info.name)}  S/N={sn}")

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(sn)
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    profile = pipeline.start(config)
    actual = profile.get_stream(rs.stream.color).as_video_stream_profile()
    print(f"开流: {actual.width()}x{actual.height()}@{int(actual.fps())}")

    def read():
        frames = pipeline.wait_for_frames(timeout_ms=5000)
        color = frames.get_color_frame()
        if not color:
            return None
        return np.asanyarray(color.get_data())

    def close():
        pipeline.stop()
        cv2.destroyAllWindows()

    return read, close


def open_webcam(index: int):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(f"无法打开摄像头 {index}")
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"摄像头 {index}: {w}x{h}")

    def read():
        ok, frame = cap.read()
        return frame if ok else None

    def close():
        cap.release()
        cv2.destroyAllWindows()

    return read, close


def open_video(path: Path):
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise RuntimeError(f"无法打开: {path}")

    def read():
        ok, frame = cap.read()
        return frame if ok else None

    def close():
        cap.release()
        cv2.destroyAllWindows()

    return read, close


def main() -> int:
    args = parse_args()
    model_path = args.model.resolve()
    if not model_path.is_file():
        print(f"找不到模型: {model_path}", file=sys.stderr)
        print("示例: --model ..\\runs\\detect\\train-2\\weights\\best.pt", file=sys.stderr)
        return 1

    try:
        from ultralytics import YOLO
    except ImportError:
        print("请安装 ultralytics: pip install ultralytics", file=sys.stderr)
        return 1

    print(f"加载模型: {model_path}")
    model = YOLO(str(model_path))
    names = model.names or {}
    print(f"类别: {names}")

    source = args.source.strip().lower()
    use_gui = not args.headless
    if source == "realsense":
        read_frame, close = open_realsense(args.width, args.height, args.fps)
        window = "YOLO Live (RealSense) q=退出"
    elif source.isdigit():
        read_frame, close = open_webcam(int(source))
        window = f"YOLO Live (cam {source}) q=退出"
    else:
        path = Path(args.source)
        if not path.is_file():
            print(f"找不到文件: {path}", file=sys.stderr)
            return 1
        read_frame, close = open_video(path)
        window = f"YOLO {path.name} q=退出"

    print(f"conf={args.conf}  iou={args.iou}  imgsz={args.imgsz}")
    if use_gui:
        print("按 q 或 Esc 退出")
    else:
        print("headless 模式，Ctrl+C 退出")

    n_inf = 0
    t0 = time.perf_counter()
    try:
        while True:
            frame = read_frame()
            if frame is None:
                continue

            t_inf = time.perf_counter()
            results = model.predict(
                source=frame,
                imgsz=args.imgsz,
                conf=args.conf,
                iou=args.iou,
                device=args.device or None,
                verbose=False,
            )
            infer_ms = (time.perf_counter() - t_inf) * 1000
            n_inf += 1

            vis = results[0].plot()
            elapsed = time.perf_counter() - t0
            fps = n_inf / elapsed if elapsed > 0 else 0.0
            if use_gui:
                cv2.putText(
                    vis,
                    f"{infer_ms:.0f}ms  {fps:.1f} FPS  conf>={args.conf}",
                    (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow(window, vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
            elif n_inf % 30 == 0:
                print(f"#{n_inf} {infer_ms:.0f}ms {fps:.1f}FPS dets={len(results[0].boxes or [])}")
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        close()

    print(f"共推理 {n_inf} 帧")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
