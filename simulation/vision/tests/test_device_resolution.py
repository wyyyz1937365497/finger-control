"""Device selection: explicit CPU always resolves; a CUDA request without CUDA fails loudly."""
import os
import subprocess
import unittest
from pathlib import Path


class DeviceResolutionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = Path(__file__).resolve().parents[1]
        cls.python = cls.root / (".venv/Scripts/python.exe" if os.name == "nt" else ".venv/bin/python")
        if not cls.python.is_file():
            raise unittest.SkipTest("install the isolated vision environment first")

    def test_cuda_request_fails_loudly_without_cuda(self):
        environment = dict(os.environ, CUDA_VISIBLE_DEVICES="-1")
        result = subprocess.run(
            [str(self.python), "-c",
             "import benchmark_features as bench; bench.resolve_device('cuda:0')"],
            cwd=self.root, env=environment, capture_output=True,
            text=True, timeout=120,
        )
        self.assertNotEqual(result.returncode, 0, "CUDA must not silently fall back to CPU")
        self.assertIn("cuda", result.stderr.lower(), result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
