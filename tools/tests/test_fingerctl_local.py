#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""local-build 产物状态的窄回归测试（不执行真实 pio 构建）。

覆盖真实用户可见的回归：
  * 构建成功后产物目录必须与 flash 校验完全兼容（四镜像 + sha256 manifest + 最后写的成功标记）。
  * 缺镜像 / 空镜像 / 复制失败时绝不留下可烧录的成功标记。
  * 重新构建前旧成功标记必须被失效。
  * --motor-power-off 的裸旗标 / 显式 YES / 其他值 语义。
  * local-build 子命令真实可用（不再出现历史 invalid choice 退出 2），缺 pio 时给出安装提示。

运行: python tools/tests/test_fingerctl_local.py
"""

from __future__ import annotations

import hashlib
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_DIR))

import fingerctl  # noqa: E402


def write_images(bdir: Path) -> dict:
    """生成四个非空镜像文件，返回 路径字典（与 cmd_local_build 的 images 同构）。"""
    bdir.mkdir(parents=True, exist_ok=True)
    images = {}
    for name in (n for _, n in fingerctl.FLASH_LAYOUT):
        p = bdir / name
        p.write_bytes(name.encode("ascii") * 8)
        images[name] = p
    return images


class FinalizeArtifactTests(unittest.TestCase):
    def test_finalize_writes_flash_compatible_manifest_and_last_stamp(self):
        with tempfile.TemporaryDirectory() as td:
            src, out = Path(td) / "src", Path(td) / "artifacts"
            images = write_images(src)
            fingerctl.finalize_local_artifacts(out, images, fingerctl.ENV_ESP32)
            # flash 的最低要求: 四镜像非空 + manifest sha256 与实际内容一致
            manifest = {}
            for line in (out / fingerctl.MANIFEST_NAME).read_text(encoding="utf-8").splitlines():
                digest, name = line.split(None, 1)
                manifest[name.strip()] = digest
            stamp_m = (out / fingerctl.STAMP_NAME).stat().st_mtime
            for _, name in fingerctl.FLASH_LAYOUT:
                p = out / name
                self.assertTrue(p.is_file() and p.stat().st_size > 0, p)
                self.assertEqual(
                    hashlib.sha256(p.read_bytes()).hexdigest(), manifest[name],
                    f"{name} 的 manifest sha256 必须与实际文件一致",
                )
                # 成功标记必须最后写: 不早于任何镜像（陈旧产物检测依赖此语义）
                self.assertLessEqual(p.stat().st_mtime, stamp_m + 1, name)
            ts = (out / fingerctl.STAMP_NAME).read_text(encoding="utf-8").splitlines()[0]
            self.assertRegex(ts, r"^\d{4}-\d{2}-\d{2}T")

    def test_finalize_refuses_incomplete_or_empty_images_without_stamp(self):
        with tempfile.TemporaryDirectory() as td:
            src, out = Path(td) / "src", Path(td) / "artifacts"
            images = write_images(src)
            images["firmware.bin"].unlink()     # 构建目录缺少镜像
            with self.assertRaises(SystemExit):
                fingerctl.finalize_local_artifacts(out, images, fingerctl.ENV_ESP32)
            self.assertFalse((out / fingerctl.STAMP_NAME).exists())
            self.assertFalse((out / fingerctl.MANIFEST_NAME).exists())
            images = write_images(src)
            (src / "firmware.bin").write_bytes(b"")   # 空镜像
            with self.assertRaises(SystemExit):
                fingerctl.finalize_local_artifacts(out, images, fingerctl.ENV_ESP32)
            self.assertFalse((out / fingerctl.STAMP_NAME).exists())

    def test_copy_failure_leaves_no_stamp(self):
        with tempfile.TemporaryDirectory() as td:
            src, out = Path(td) / "src", Path(td) / "artifacts"
            images = write_images(src)
            out.mkdir(parents=True)
            (out / "bootloader.bin").mkdir()    # 同名目录占位 → copyfile 失败
            with self.assertRaises(SystemExit):
                fingerctl.finalize_local_artifacts(out, images, fingerctl.ENV_ESP32)
            self.assertFalse((out / fingerctl.STAMP_NAME).exists())

    def test_rebuild_invalidates_stale_stamp(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "artifacts"
            out.mkdir(parents=True)
            stamp = out / fingerctl.STAMP_NAME
            stamp.write_text("2020-01-01T00:00:00Z\nesp32s3_n16r8\n", encoding="utf-8")
            fingerctl.invalidate_local_stamp(out)
            self.assertFalse(stamp.exists())
            fingerctl.invalidate_local_stamp(out)   # 幂等（失败后重试路径）


class MotorPowerOffTests(unittest.TestCase):
    def parse(self, extra):
        return fingerctl.build_parser().parse_args(
            ["flash", "--port", "COM5", *extra])

    def test_bare_flag_and_explicit_yes_both_mean_yes(self):
        self.assertEqual(self.parse(["--motor-power-off"]).motor_power_off, "YES")
        self.assertEqual(self.parse(["--motor-power-off", "YES"]).motor_power_off, "YES")

    def test_other_value_rejected_and_missing_flag_blocks_flash(self):
        with self.assertRaises(SystemExit):
            self.parse(["--motor-power-off", "yes"])
        args = self.parse([])
        self.assertIsNone(args.motor_power_off)
        with self.assertRaises(SystemExit):
            fingerctl.cmd_flash(args)   # 未确认断电必须在触碰任何产物前退出


class LocalBuildCliTests(unittest.TestCase):
    def test_missing_pio_reports_hint_and_keeps_artifacts_untouched(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "artifacts"
            r = subprocess.run(
                [sys.executable, str(TOOLS_DIR / "fingerctl.py"), "local-build",
                 "--pio", str(Path(td) / "no_such_pio"), "--artifacts-dir", str(out)],
                capture_output=True, text=True, cwd=td,
            )
            self.assertNotEqual(r.returncode, 0)
            self.assertIn("requirements-build", r.stderr, "必须给出安装提示")
            self.assertNotIn("invalid choice", r.stderr, "不应再出现历史 argparse 报错")
            self.assertFalse(out.exists(), "失败路径不得创建/改动产物目录")


if __name__ == "__main__":
    unittest.main()
