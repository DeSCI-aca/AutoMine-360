"""Read-only helpers for the inspected AutoMine-360 local export."""

import argparse
import base64
import csv
import json
import re
from dataclasses import dataclass
from pathlib import Path


def timestamp_ns(stamp):
    if not re.fullmatch(r"[0-9]+\.[0-9]{9}", stamp):
        raise ValueError(f"Expected decimal seconds with nine fractional digits: {stamp}")
    return int(stamp.replace(".", ""))


@dataclass(frozen=True)
class Frame:
    timestamp_ns: int
    images: tuple[Path, ...]


@dataclass(frozen=True)
class LidarScan:
    timestamp_ns: int
    path: Path

    def load_xyz(self):
        import numpy as np

        cloud = np.load(self.path, mmap_mode="r", allow_pickle=False)
        if cloud.ndim != 2 or cloud.shape[1] < 3:
            raise ValueError(f"Expected LiDAR array shaped N x >=3, got {cloud.shape}")
        return cloud[:, :3]


class Scene:
    def __init__(self, root, name):
        sequence = re.fullmatch(r"M0S([0-9]+)", name)
        if sequence:
            directory = Path(root).resolve()
            self.path = directory / name
            if not self.path.is_dir():
                self.path = directory / f"scene_{sequence[1]}"
        elif re.fullmatch(r"scene_[0-9]+", name):
            self.path = Path(root).resolve() / name
        else:
            raise ValueError(f"Expected a valid sequence ID, got {name}")
        if not self.path.is_dir():
            raise FileNotFoundError(self.path)

    def frames(self):
        for instant, filename in self._camera_entries():
            paths = tuple(self.path / f"mav0/cam{camera}/data" / filename for camera in range(6))
            if all(path.is_file() for path in paths):
                yield Frame(instant, paths)

    def _camera_entries(self):
        index_path = self.path / "mav0/rgb.txt"
        if not index_path.is_file():
            yield from sorted((timestamp_ns(path.stem), path.name)
                              for path in (self.path / "mav0/cam0/data").glob("*.png"))
            return
        with index_path.open(encoding="utf-8") as index:
            for line in index:
                if line.strip() and not line.lstrip().startswith("#"):
                    stamp, filename = line.split()
                    if filename != f"{stamp}.png":
                        raise ValueError(f"Unexpected camera filename: {filename}")
                    yield timestamp_ns(stamp), filename

    def lidar_scans(self):
        scans = (LidarScan(timestamp_ns(path.stem), path)
                 for path in (self.path / "LiDAR").glob("*.npy"))
        return iter(sorted(scans, key=lambda scan: scan.timestamp_ns))

    def nearest_lidar(self, instant_ns, max_gap_ns):
        if max_gap_ns < 0:
            raise ValueError("Time tolerance must be nonnegative")
        scan = min(self.lidar_scans(),
                   key=lambda item: abs(item.timestamp_ns - instant_ns), default=None)
        if scan is None or abs(scan.timestamp_ns - instant_ns) > max_gap_ns:
            return None
        return scan

    def front_calibration(self):
        import yaml

        extrinsics = yaml.safe_load((self.path / "calib/multi_calib_result.txt").read_text())
        intrinsics = yaml.safe_load((self.path / "calib/Intrinsic/front-camchain.yaml").read_text())["cam0"]
        return extrinsics, intrinsics

    def odometry(self):
        with (self.path / "gnss_odom.csv").open(encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                yield {
                    "timestamp_ns": int(row["timestamp_ns"]),
                    "position": [float(row[key]) for key in ("x", "y", "z")],
                    "quaternion_xyzw": [float(row[key]) for key in ("qx", "qy", "qz", "qw")],
                    "frame_id": row["frame_id"],
                    "child_frame_id": row["child_frame_id"],
                }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("inventory")
    preview = commands.add_parser("preview")
    preview.add_argument("scene")
    preview.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        root = args.root.resolve(strict=True)
        if not root.is_dir():
            raise ValueError(f"Not a dataset directory: {root}")
        if args.command == "inventory":
            entries = (path for path in sorted(root.iterdir())
                       if re.fullmatch(r"(?:M0S|scene_)[0-9]+", path.name) and path.is_dir())
            inventory = {path.name.replace("scene_", "M0S"): [item.name for item in sorted(path.iterdir())]
                         for path in entries}
            if not inventory:
                raise ValueError("No sequence directories found")
            print(json.dumps(inventory, indent=2))
            return

        destination = args.output.resolve()
        if destination.is_relative_to(root) or destination.suffix != ".html":
            raise ValueError("Choose a new .html output outside the data root")
        frame = next(Scene(root, args.scene).frames(), None)
        if frame is None:
            raise ValueError("No complete six-camera frame found")
        panels = []
        for camera, path in enumerate(frame.images):
            encoded = base64.b64encode(path.read_bytes()).decode("ascii")
            panels.append(f'<figure>cam{camera}<img alt="cam{camera}" src="data:image/png;base64,{encoded}"></figure>')
        with destination.open("x", encoding="utf-8") as stream:
            stream.write(
                '<!doctype html><meta charset="utf-8"><title>AutoMine-360 preview</title>'
                '<style>main{display:grid;grid-template-columns:repeat(3,1fr);gap:12px}figure{margin:0}img{width:100%}</style>'
                f'<h1>{args.scene} — {frame.timestamp_ns} ns</h1><main>{"".join(panels)}</main>'
            )
        print(destination)
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
