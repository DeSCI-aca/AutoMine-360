"""Make a synthetic fixture or a local-only odometry excerpt and smoke prediction."""

import argparse
import csv
import hashlib
import json
from itertools import takewhile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from automine import Scene
from odometry import FIELDS, SECOND


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--root", type=Path)
    parser.add_argument("--scene", default="scene_0")
    args = parser.parse_args()
    output = args.output.resolve()
    if args.root and output.is_relative_to(args.root.resolve()):
        parser.error("Keep generated files outside the raw data root")
    if args.root:
        stream = Scene(args.root, args.scene).odometry()
        first = next(stream)
        rows = [first, *takewhile(lambda row: row["timestamp_ns"] <= first["timestamp_ns"] + 20 * SECOND,
                                  stream)]
    else:
        rows = [{"timestamp_ns": index * SECOND // 10,
                 "position": [index / 10, (index / 100)**2, 0],
                 "quaternion_xyzw": [0, 0, 0, 1]}
                for index in range(201)]
    transform = Rotation.from_euler("z", 25, degrees=True)
    output.mkdir()
    manifest = {"source": args.scene if args.root else "synthetic",
                "local_only": bool(args.root), "poses": len(rows), "sha256": {}}
    for name in ("reference.csv", "prediction.csv"):
        path = output / name
        with path.open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(FIELDS)
            for row in rows:
                position, quat = row["position"], row["quaternion_xyzw"]
                if name == "prediction.csv":
                    position = transform.apply(position) + np.array([3, -4, 2])
                    quat = (transform * Rotation.from_quat(quat)).as_quat()
                writer.writerow([row["timestamp_ns"], *position, *quat])
        manifest["sha256"][name] = hashlib.sha256(path.read_bytes()).hexdigest()
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
