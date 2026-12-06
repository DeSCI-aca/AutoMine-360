"""Stage a read-only, time-bounded local export with per-file checksums."""

import argparse
import csv
import hashlib
import json
import shutil
from pathlib import Path

from automine import Scene


def checksum(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--plan", action="store_true")
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    if output.is_relative_to(root):
        parser.error("Keep the sample outside the raw data root")
    scene = Scene(root, "scene_0")
    frames = scene.frames()
    first = next(frames, None)
    if first is None:
        parser.error("No complete six-camera frame")
    start = first.timestamp_ns
    end = start + 120_000_000_000
    selected = [first]
    for frame in frames:
        if start <= frame.timestamp_ns < end:
            selected.append(frame)
    selected.sort(key=lambda frame: frame.timestamp_ns)
    scans = [scan for scan in scene.lidar_scans() if start <= scan.timestamp_ns < end]
    calibration = [scene.path / "calib/multi_calib_result.txt",
                   *sorted((scene.path / "calib/Intrinsic").glob("*-camchain.yaml"))]
    source_files = [*(image for frame in selected for image in frame.images),
                    *(scan.path for scan in scans), *calibration]
    summary = {"local_scene": "scene_0", "paper_sequence": "M0S0", "start_ns": start,
               "end_ns_exclusive": end, "camera_groups": len(selected), "lidar_scans": len(scans),
               "source_bytes": sum(path.stat().st_size for path in source_files)}
    print(json.dumps(summary, indent=2), flush=True)
    if not scans or len(calibration) != 7:
        parser.error("Missing LiDAR scans or calibration")
    if args.plan:
        return
    output.mkdir()
    target = output / scene.path.name
    for source in source_files:
        destination = target / source.relative_to(scene.path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, destination)
    (target / "mav0/rgb.txt").write_text(
        "".join(f"{frame.images[0].stem} {frame.images[0].name}\n" for frame in selected),
        encoding="utf-8")
    poses = 0
    with (scene.path / "gnss_odom.csv").open(newline="", encoding="utf-8") as source:
        reader = csv.DictReader(source)
        with (target / "gnss_odom.csv").open("x", newline="", encoding="utf-8") as destination:
            fields = ("timestamp_ns", "x", "y", "z", "qx", "qy", "qz", "qw", "frame_id", "child_frame_id")
            writer = csv.DictWriter(destination, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            for row in reader:
                if start <= int(row["timestamp_ns"]) < end:
                    writer.writerow(row)
                    poses += 1
    summary["reference_poses"] = poses
    if not poses:
        parser.error("No reference poses in the selected window")
    summary["sha256"] = {path.relative_to(output).as_posix(): checksum(path)
                         for path in sorted(target.rglob("*")) if path.is_file()}
    (output / "manifest.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
