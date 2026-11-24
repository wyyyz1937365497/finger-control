#!/usr/bin/env python3
"""Quick USB camera probe: prints format and works without ROS."""
import sys

import cv2


def main():
    device = sys.argv[1] if len(sys.argv) > 1 else "/dev/video0"
    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not capture.isOpened():
        raise SystemExit(f"cannot open {device}")
    ok, frame = capture.read()
    print({"ok": bool(ok), "shape": None if frame is None else list(frame.shape)})
    capture.release()


if __name__ == "__main__":
    main()
