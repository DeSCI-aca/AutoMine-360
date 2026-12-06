"""Run independent LiDAR ICP or front-camera monocular visual odometry."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from automine import Scene
from odometry import FIELDS, SECOND


def cloud_xyz(scan):
    xyz = scan.load_xyz()
    distance = np.linalg.norm(xyz, axis=1)
    xyz = xyz[np.isfinite(distance) & (distance > 2) & (distance < 70)]
    _, indexes = np.unique(np.floor(xyz / 0.4), axis=0, return_index=True)
    return np.asarray(xyz[indexes], dtype=float)


def icp(source, target, initial):
    tree = cKDTree(target)
    transform = initial.copy()
    for _ in range(15):
        transformed = source @ transform[:3, :3].T + transform[:3, 3]
        distances, indexes = tree.query(transformed)
        valid = distances < 1.5
        if valid.sum() < max(50, len(source) * 0.2):
            return None
        previous, matched = transformed[valid], target[indexes[valid]]
        left, _, right = np.linalg.svd((previous - previous.mean(0)).T @ (matched - matched.mean(0)))
        signs = np.diag([1, 1, np.linalg.det(right.T @ left.T)])
        delta = np.eye(4)
        delta[:3, :3] = right.T @ signs @ left.T
        delta[:3, 3] = matched.mean(0) - delta[:3, :3] @ previous.mean(0)
        transform = delta @ transform
        if np.linalg.norm(delta - np.eye(4)) < 1e-3:
            break
    return transform


def visual_tracker(scene):
    import cv2

    cv2.setRNGSeed(0)
    cv2.setNumThreads(1)
    _, calibration = scene.front_calibration()
    focal_x, focal_y, center_x, center_y = calibration["intrinsics"]
    matrix = np.array([[focal_x, 0, center_x], [0, focal_y, center_y], [0, 0, 1.]])
    distortion = np.array(calibration["distortion_coeffs"])
    detector = cv2.ORB_create(2500)
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

    def read(path):
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None or image.shape[::-1] != tuple(calibration["resolution"]):
            raise ValueError(f"Invalid image or calibration resolution: {path}")
        return detector.detectAndCompute(image, None)

    def relative(current, previous):
        old_points, old_desc = previous
        new_points, new_desc = current
        if old_desc is None or new_desc is None:
            return None
        matches = [pair[0] for pair in matcher.knnMatch(old_desc, new_desc, k=2)
                   if len(pair) == 2 and pair[0].distance < 0.75 * pair[1].distance]
        if len(matches) < 20:
            return None
        points = [np.array([keypoints[getattr(match, field)].pt for match in matches], dtype=float)
                  for keypoints, field in ((old_points, "queryIdx"), (new_points, "trainIdx"))]
        old, new = [cv2.undistortPoints(item, matrix, distortion).reshape(-1, 2) for item in points]
        essential, mask = cv2.findEssentialMat(old, new, np.eye(3), method=cv2.RANSAC,
                                                prob=0.999, threshold=1.0 / focal_x)
        if essential is None or essential.shape != (3, 3):
            return None
        count, rotation, direction, _ = cv2.recoverPose(essential, old, new, np.eye(3), mask=mask)
        if count < 20:
            return None
        delta = np.eye(4)
        delta[:3, :3] = rotation.T
        delta[:3, 3] = -(rotation.T @ direction).ravel()
        return delta

    return read, relative


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--method", choices=("lidar", "vision"), required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    if args.output.resolve().is_relative_to(root):
        parser.error("Write predictions outside the input data root")
    scene = Scene(root, "scene_0")
    frames = list(scene.frames())
    start = frames[0].timestamp_ns
    end = start + 120 * SECOND
    if args.method == "lidar":
        inputs = ((scan.timestamp_ns, scan) for scan in scene.lidar_scans())
        read = cloud_xyz
    else:
        inputs = ((frame.timestamp_ns, frame.images[0]) for frame in frames)
        read, relative = visual_tracker(scene)
    trajectory = []
    previous = None
    motion = pose = np.eye(4)
    attempted = 0
    for stamp, item in inputs:
        if not start <= stamp < end:
            continue
        attempted += 1
        current = read(item)
        if previous is not None:
            delta = icp(current, previous, motion) if args.method == "lidar" else relative(current, previous)
            if delta is None:
                continue
            motion = delta
            pose = pose @ motion
        previous = current
        trajectory.append((stamp, *pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_quat()))
    if not trajectory:
        parser.error("No input frames in the sample window")
    with args.output.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        writer.writerows(trajectory)
    print(json.dumps({"method": args.method, "attempted": attempted, "poses": len(trajectory),
                      "metric_scale": args.method == "lidar"}))


if __name__ == "__main__":
    main()
