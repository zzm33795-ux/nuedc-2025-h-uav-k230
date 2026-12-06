#!/usr/bin/env python3
"""Persistent GPU/ONNX YOLO26n inference worker (invoked by vision_k230.py from ROS 2 Python 3.14).

Redirects Ultralytics stdout chatter to stderr so protocol messages on stdout remain strictly
prefixed with `YOLOJSON:` and never collide with library banners or download logs.
"""

from __future__ import annotations

import argparse
import contextlib
import json
from pathlib import Path
import struct
import sys

import numpy as np

PROTO_PREFIX = "YOLOJSON:"


def _send_proto(proto_out, payload: dict) -> None:
    proto_out.write(PROTO_PREFIX + json.dumps(payload) + "\n")
    proto_out.flush()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--conf", type=float, default=0.50)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--device", default="0")
    args = parser.parse_args()

    proto_out = sys.stdout
    # Route all Ultralytics / PyTorch prints to stderr so proto_out stays pure protocol JSON
    with contextlib.redirect_stdout(sys.stderr):
        from ultralytics import YOLO

        model = YOLO(str(args.model))
        dummy = np.zeros((480, 640, 3), dtype=np.uint8)
        model.predict(dummy, imgsz=args.imgsz, conf=args.conf, device=args.device, verbose=False)
        names = model.names

    _send_proto(proto_out, {"ready": True, "names": names})

    stdin_buf = sys.stdin.buffer
    while True:
        hdr = stdin_buf.read(12)
        if len(hdr) < 12:
            break
        h, w, nbytes = struct.unpack("<III", hdr)
        raw = stdin_buf.read(nbytes)
        if len(raw) < nbytes:
            break
        frame = np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 3))
        with contextlib.redirect_stdout(sys.stderr):
            res_list = model.predict(frame, imgsz=args.imgsz, conf=args.conf, device=args.device, verbose=False)
        dets = []
        if res_list and res_list[0].boxes is not None:
            boxes = res_list[0].boxes
            xyxy = boxes.xyxy.cpu().numpy()
            confs = boxes.conf.cpu().numpy()
            clss = boxes.cls.cpu().numpy()
            for (x1, y1, x2, y2), sc, cid in zip(xyxy, confs, clss):
                cx = float((x1 + x2) * 0.5)
                cy = float((y1 + y2) * 0.5)
                bw = max(1, int(round(float(x2 - x1))))
                bh = max(1, int(round(float(y2 - y1))))
                dets.append({
                    "species": str(names[int(cid)]).lower(),
                    "variant": "yolo26n",
                    "score": round(float(sc), 4),
                    "cx": round(cx, 1),
                    "cy": round(cy, 1),
                    "w": bw,
                    "h": bh,
                    "du_px": round(cx - w * 0.5, 1),
                    "dv_px": round(cy - h * 0.5, 1),
                    "angle_deg": 0,
                })
        _send_proto(proto_out, {"animals": dets})


if __name__ == "__main__":
    main()
