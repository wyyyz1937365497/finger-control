"""Show a repeatedly rewritten preview image; Q/Esc or closing the window exits."""
import sys
import time

import cv2

path = sys.argv[1]
title = sys.argv[2] if len(sys.argv) > 2 else "Finger camera"
cv2.namedWindow(title, cv2.WINDOW_NORMAL)
cv2.resizeWindow(title, 1100, 830)
last = None
while True:
    image = cv2.imread(path)
    if image is not None:
        last = image
    if last is not None:
        cv2.imshow(title, last)
    key = cv2.waitKey(100) & 255
    if key in (ord("q"), 27):
        break
    try:
        if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
            break
    except cv2.error:
        break
    time.sleep(0.05)
cv2.destroyAllWindows()
