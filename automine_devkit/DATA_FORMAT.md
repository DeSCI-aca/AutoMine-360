# M0S0 sample format

- `manifest.json`: source sequence, file counts, SHA-256 hashes, and inclusive start/exclusive end timestamps in integer nanoseconds.
- `scene_0/mav0/cam0/data/` through `cam5/data/`: timestamped PNG images. `cam0` is front, followed by right-front, right-back, rear, left-back and left-front. The loader reads `mav0/rgb.txt`, or uses filenames sorted by timestamp if that index is missing. Incomplete image groups are skipped.
- `scene_0/LiDAR/`: timestamped NumPy arrays. The first three columns are XYZ in meters, in the vehicle base frame. Additional columns are not interpreted by this devkit. Matching uses integer nanoseconds and a caller-supplied maximum gap; ties select the earlier scan.
- `scene_0/calib/`: six camera intrinsics in `Intrinsic/` and the front-camera transform in `multi_calib_result.txt`. `X_cam0 = Rcl @ X_lidar + Pcl`, with translation in meters. The overlay applies pinhole projection and radtan distortion on the original image.
- `scene_0/gnss_odom.csv`: reference trajectory in meters, with `timestamp_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id`. Quaternion order is XYZW; poses describe `base_link` in `map`. Prediction CSVs use the same first eight fields. TUM inputs use decimal seconds and the same pose order.

Local `scene_0` through `scene_6` correspond to M0S0 through M0S6. This reference describes the curated sample; it does not assume the full download has the same layout.

## Calibration conventions

![M0S0 sensor frame graph](../docs/images/m0s0-frame-relationships.svg)

Use column vectors and write `T_destination_from_source`: `X_dst = T_dst_from_src @ X_src` in homogeneous coordinates.

- **LiDAR → front camera:** LiDAR points are already expressed in `base_link`. In `multi_calib_result.txt`, use `Rcl` and `Pcl` as `X_cam0 = Rcl @ X_base + Pcl`.
- **Other cameras → front camera:** The source calibration's `calib/cameras.py` defines `X_cam0 = R_i0 @ X_cami + t_i0`. Those inter-camera matrices are not included in the curated two-minute sample. Where available, compose `T_cami_from_base = inverse(T_cam0_from_cami) @ T_cam0_from_base`.
- **Vehicle base → map:** `gnss_odom.csv` supplies `T_map_from_base(t)`; it changes with time and is not a rigid mounting transform. The sample does not document standalone GNSS antenna, IMU, or infrared mounting transforms. Do not substitute identity transforms for missing calibration.
