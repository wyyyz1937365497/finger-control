"""Native OpenCV window lifecycle; no camera or desktop input injection."""
import os
from pathlib import Path
import subprocess
import unittest


class WindowLifecycleTest(unittest.TestCase):
    @unittest.skipUnless(os.environ.get("DISPLAY"), "requires an X11/XWayland display")
    def test_closed_qt_window_finishes_normally(self):
        root = Path(__file__).resolve().parents[1]
        python = root / ".venv/bin/python"
        if not python.is_file() or not (root / "models/accelerated_features/modules/xfeat.py").is_file():
            self.skipTest("install the isolated vision environment and model sources first")
        code = """
import cv2
import numpy as np
from live import _window_is_open
name = 'Finger Vision window lifecycle regression'
try:
    cv2.namedWindow(name, cv2.WINDOW_NORMAL)
    cv2.imshow(name, np.zeros((64, 96, 3), dtype=np.uint8))
    cv2.waitKey(1)
    assert _window_is_open(name), 'new window must be visible'
    cv2.destroyWindow(name)
    cv2.waitKey(1)
    assert not _window_is_open(name), 'closed window must end the preview loop normally'
finally:
    cv2.destroyAllWindows()
"""
        result = subprocess.run([str(python), "-c", code], cwd=root,
                                env=os.environ.copy(), capture_output=True,
                                text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
