"""Render a nearest-time LiDAR scan on cam0 for the local export."""

import argparse
import json
from bisect import bisect_left
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

from automine import Scene


def project(points, rotation, translation, calibration):
    if (calibration["camera_model"], calibration["distortion_model"]) != ("pinhole", "radtan"):
        raise ValueError("Expected pinhole/radtan calibration")
    camera = points[np.isfinite(points).all(axis=1)] @ rotation.T + translation
    camera = camera[camera[:, 2] > 0.5]
    x_coord, y_coord = (camera[:, :2] / camera[:, 2:3]).T
    radius = x_coord**2 + y_coord**2
    radial_first, radial_second, tangent_first, tangent_second = calibration["distortion_coeffs"]
    radial = 1 + radial_first * radius + radial_second * radius**2
    focal_x, focal_y, center_x, center_y = calibration["intrinsics"]
    pixel_x = focal_x * (x_coord * radial + 2 * tangent_first * x_coord * y_coord
                         + tangent_second * (radius + 2 * x_coord**2)) + center_x
    pixel_y = focal_y * (y_coord * radial + tangent_first * (radius + 2 * y_coord**2)
                         + 2 * tangent_second * x_coord * y_coord) + center_y
    width, height = calibration["resolution"]
    inside = (pixel_x >= 0) & (pixel_x < width) & (pixel_y >= 0) & (pixel_y < height)
    return np.column_stack((pixel_x[inside], pixel_y[inside], camera[inside, 2]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--scene", default="scene_0")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--max-gap-ms", type=int, default=60)
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    if output.is_relative_to(root) or output.suffix != ".png" or args.max_gap_ms < 0:
        parser.error("Choose a new PNG outside the data root and a nonnegative time tolerance")
    try:
        scene = Scene(root, args.scene)
        scans = list(scene.lidar_scans())
        timestamps = [item.timestamp_ns for item in scans]
        for frame in scene.frames():
            index = bisect_left(timestamps, frame.timestamp_ns)
            scan = min(scans[max(0, index - 1):index + 1],
                       key=lambda item: abs(item.timestamp_ns - frame.timestamp_ns), default=None)
            if scan is not None and abs(scan.timestamp_ns - frame.timestamp_ns) <= args.max_gap_ms * 1_000_000:
                break
        else:
            raise ValueError("No complete camera frame with a LiDAR scan within the configured tolerance")
        extrinsics, intrinsics = scene.front_calibration()
        cloud = scan.load_xyz()
        pixels = project(cloud, np.asarray(extrinsics["Rcl"]).reshape(3, 3),
                         np.asarray(extrinsics["Pcl"]), intrinsics)
        if not len(pixels):
            raise ValueError("No points project into the camera image")
        with Image.open(frame.images[0]) as source:
            image = source.convert("RGB")
        if image.size != tuple(intrinsics["resolution"]):
            raise ValueError("Image resolution does not match calibration")
        draw = ImageDraw.Draw(image)
        for pixel_x, pixel_y, depth in pixels[np.argsort(-pixels[:, 2])]:
            shade = int(np.clip(depth / 60, 0, 1) * 255)
            draw.ellipse((pixel_x - 1, pixel_y - 1, pixel_x + 1, pixel_y + 1),
                         fill=(255 - shade, 255, shade))
        with output.open("xb") as stream:
            image.save(stream, format="PNG")
        print(json.dumps({"camera_ns": frame.timestamp_ns, "lidar_ns": scan.timestamp_ns,
                          "lidar_minus_camera_ns": scan.timestamp_ns - frame.timestamp_ns,
                          "scan_points": len(cloud), "projected_points": len(pixels)}))
    except (OSError, ValueError, KeyError, yaml.YAMLError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
