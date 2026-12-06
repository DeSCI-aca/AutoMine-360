"""Score timestamped poses with rigid alignment and one-second relative errors."""

import argparse
import csv
import json
from decimal import Decimal, InvalidOperation
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

FIELDS = ("timestamp_ns", "x", "y", "z", "qx", "qy", "qz", "qw")
SECOND = 1_000_000_000


def read_poses(path):
    with path.open(newline="", encoding="utf-8") as stream:
        if path.suffix.lower() == ".tum":
            rows = []
            for number, line in enumerate(stream, 1):
                values = line.partition("#")[0].split()
                if not values:
                    continue
                if len(values) != len(FIELDS):
                    raise ValueError(f"{path}:{number}: expected eight TUM columns")
                try:
                    stamp = Decimal(values[0]) * SECOND
                    if not stamp.is_finite() or stamp != stamp.to_integral_value():
                        raise ValueError
                    values[0] = int(stamp)
                except (InvalidOperation, ValueError) as error:
                    raise ValueError(f"{path}:{number}: invalid nanosecond-resolution timestamp") from error
                rows.append(dict(zip(FIELDS, values)))
        else:
            rows = list(csv.DictReader(stream))
    rows.sort(key=lambda row: int(row["timestamp_ns"]))
    times = np.array([int(row["timestamp_ns"]) for row in rows], dtype=np.int64)
    poses = np.array([[float(row[key]) for key in FIELDS[1:]] for row in rows])
    if len(times) < 3 or np.any(np.diff(times) <= 0) or not np.isfinite(poses).all():
        raise ValueError(f"{path}: need at least three finite poses with unique timestamps")
    return times, poses[:, :3], Rotation.from_quat(poses[:, 3:])


def interpolate(trajectory, query, gap):
    times, positions, rotations = trajectory
    right = np.searchsorted(times, query).clip(1, len(times) - 1)
    left = right - 1
    valid = (query == times[left]) | (query == times[right])
    valid |= (query > times[left]) & (query < times[right]) & (times[right] - times[left] <= gap)
    seconds = (times - times[0]) / SECOND
    targets = (query[valid] - times[0]) / SECOND
    points = np.column_stack([np.interp(targets, seconds, axis) for axis in positions.T])
    return valid, points, Slerp(seconds, rotations)(targets) if len(targets) else None


def score(reference, estimate, gap, camera_from_body=None):
    ref_times = reference[0]
    est_times, est_positions, _ = estimate
    grid = np.arange(ref_times[0], ref_times[-1] + 1, SECOND, dtype=np.int64)
    ref_valid, ref_xyz, ref_rot = interpolate(reference, grid, gap)
    est_valid, est_xyz, est_rot = interpolate(estimate, grid, gap)
    paired = ref_valid & est_valid
    continuous = paired[:-1] & paired[1:]
    for times in (reference[0], estimate[0]):
        breaks = np.flatnonzero(np.diff(times) > gap)
        for index in breaks:
            continuous &= ~((grid[:-1] < times[index + 1]) & (grid[1:] > times[index]))
    adjacent = np.flatnonzero(continuous)
    if not len(adjacent):
        raise ValueError("No consecutive matched poses on the one-second grid")

    def endpoints(valid):
        indexes = np.cumsum(valid) - 1
        return indexes[adjacent], indexes[adjacent + 1]

    if camera_from_body is not None:
        ref_start, ref_end = endpoints(ref_valid)
        est_start, est_end = endpoints(est_valid)
        ref_delta = ref_rot[ref_start].inv() * ref_rot[ref_end]
        est_delta = camera_from_body.inv() * (est_rot[est_start].inv() * est_rot[est_end]) * camera_from_body
        angles = np.rad2deg((ref_delta.inv() * est_delta).magnitude())
        return {"rotation_rpe_1s_rmse_deg": float(np.sqrt(np.mean(angles**2))),
                "rpe_pairs": len(adjacent), "grid_coverage": float(paired.sum() / ref_valid.sum())}

    matches, target, _ = interpolate(reference, est_times, gap)
    source = est_positions[matches]
    if len(source) < 3:
        raise ValueError("Fewer than three matched poses")
    covariance = (source - source.mean(0)).T @ (target - target.mean(0))
    left, singular, right = np.linalg.svd(covariance)
    if singular[1] <= singular[0] * 1e-12:
        raise ValueError("Matched positions do not constrain rigid alignment")
    correction = np.eye(3)
    correction[-1, -1] = np.linalg.det(right.T @ left.T)
    rotation = right.T @ correction @ left.T
    translation = target.mean(0) - rotation @ source.mean(0)
    residual = source @ rotation.T + translation - target

    def relative_translation(valid, xyz, orientations):
        start, end = endpoints(valid)
        return orientations[start].inv().apply(xyz[end] - xyz[start])

    relative_error = (relative_translation(est_valid, est_xyz, est_rot)
                      - relative_translation(ref_valid, ref_xyz, ref_rot))
    return {
        "ape_rmse_m": float(np.sqrt(np.mean(np.sum(residual**2, axis=1)))),
        "rpe_1s_rmse_m": float(np.sqrt(np.mean(np.sum(relative_error**2, axis=1)))),
        "ape_matches": int(matches.sum()),
        "rpe_pairs": len(adjacent),
        "grid_coverage": float(paired.sum() / ref_valid.sum()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("estimate", type=Path)
    parser.add_argument("--max-gap-ms", type=int, default=250)
    parser.add_argument("--camera-extrinsics", type=Path,
                        help="Report rotation only, using Rcl to convert camera rotations to body rotations")
    args = parser.parse_args()
    if args.max_gap_ms <= 0:
        parser.error("Interpolation tolerance must be positive")
    try:
        camera_from_body = None
        if args.camera_extrinsics:
            import yaml

            calibration = yaml.safe_load(args.camera_extrinsics.read_text())
            camera_from_body = Rotation.from_matrix(np.asarray(calibration["Rcl"]).reshape(3, 3))
        print(json.dumps(score(read_poses(args.reference), read_poses(args.estimate),
                               args.max_gap_ms * 1_000_000, camera_from_body), indent=2))
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
