"""Download only inference sources and weights, not XFeat datasets/demo media."""
from __future__ import annotations

import argparse
import hashlib
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parent
MODELS = ROOT / "models"
XFEAT_REV = "e92685f57f8318b18725c5c8c0bd28c7fe188d9a"
XFEAT_FILES = ("modules/__init__.py", "modules/model.py", "modules/interpolator.py",
               "modules/xfeat.py", "weights/xfeat.pt", "LICENSE")
YOLO_URL = "https://github.com/ultralytics/assets/releases/download/v8.4.0/yoloe-26n-seg.pt"


def download(item):
    url, path = item
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.is_file():
        with urlopen(url, timeout=90) as response:
            data = response.read()
        if not data:
            raise RuntimeError(f"empty download: {url}")
        path.write_bytes(data)
    return {"path": str(path.relative_to(ROOT)), "url": url,
            "bytes": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xfeat-only", action="store_true")
    args = parser.parse_args()
    items = [(f"https://raw.githubusercontent.com/verlab/accelerated_features/{XFEAT_REV}/{name}",
              MODELS / "accelerated_features" / name) for name in XFEAT_FILES]
    if not args.xfeat_only:
        items.append((YOLO_URL, MODELS / "yoloe-26n-seg.pt"))
    with ThreadPoolExecutor(max_workers=4) as pool:
        records = list(pool.map(download, items))
    manifest = {"xfeat_revision": XFEAT_REV, "files": records}
    (MODELS / "downloads.json").write_text(json.dumps(manifest, indent=2) + "\n")
    for record in records:
        print(f"{record['path']}: {record['bytes']} B SHA256={record['sha256']}", flush=True)


if __name__ == "__main__":
    main()
