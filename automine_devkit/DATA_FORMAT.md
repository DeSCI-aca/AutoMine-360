# M0S0 sample format

- `manifest.json`: source sequence, file counts, SHA-256 hashes, and inclusive start/exclusive end timestamps in integer nanoseconds.
- `mav0/cam0/data/` through `cam5/data/`: timestamped PNG images under the sequence directory. Camera order is front, right-front, right-rear, rear, left-rear, left-front. Incomplete groups are skipped.
- `LiDAR/`: timestamped NumPy arrays; the first three columns are XYZ in meters in the LiDAR frame.
- `calib/`: six camera intrinsics and the LiDAR-to-front-camera transform in `multi_calib_result.txt`.
- `gnss_odom.csv`: reference trajectory in meters, with `timestamp_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id`. XYZW quaternions describe the GNSS frame in `map`; CSV frame labels alone do not imply a LiDAR-frame pose.

Use public sequence IDs `M0S0`–`M0S6`. This reference describes the curated sample, not the full download layout.

## Supplementary sequences

ZFS0 and WBS0 follow the same data format as the MXSX series. ZFS0 contains two non-surround camera groups (infrared and ZED 2i stereo); do not use the six-camera preview to interpret these streams. WBS0 is collected with a wide-body mining truck and includes camera and LiDAR observations. See the [visual examples](../README.md#supplementary-sequences).

## Calibration conventions

![M0S0 sensor frame graph](../docs/images/m0s0-frame-relationships.svg)

Use column vectors and write `T_destination_from_source`: `X_dst = T_dst_from_src @ X_src` in homogeneous coordinates.

- **Available:** `X_cam0 = Rcl @ X_lidar + Pcl`. The source inter-camera calibration gives `T_cam0_from_cami` for cameras 1–5, but those matrices are not packaged with the sample.
- **Pending:** GNSS–LiDAR, IMU–LiDAR, ZED 2i–LiDAR, and infrared–ZED 2i. Infrared connects to LiDAR through ZED 2i once both transforms are available.
- **GNSS odometry:** `T_map_from_gnss(t)` is time-varying. GNSS is mounted approximately 0.30 m below LiDAR; this is not a calibrated translation or rotation. Once calibrated, use `T_map_from_lidar(t) = T_map_from_gnss(t) @ T_gnss_from_lidar`. Do not substitute the mounting estimate or identity for a missing transform.
