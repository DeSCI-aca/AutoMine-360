# M0S0 sample format

- `manifest.json`: source sequence, file counts, SHA-256 hashes, and inclusive start/exclusive end timestamps in integer nanoseconds.
- `scene_0/mav0/cam0/data/` through `cam5/data/`: timestamped PNG images. `cam0` is front, followed by right-front, right-back, rear, left-back and left-front. The loader reads `mav0/rgb.txt`, or uses filenames sorted by timestamp if that index is missing. Incomplete image groups are skipped.
- `scene_0/LiDAR/`: timestamped NumPy arrays. The first three columns are XYZ in meters, in the vehicle base frame. Additional columns are not interpreted by this devkit. Matching uses integer nanoseconds and a caller-supplied maximum gap; ties select the earlier scan.
- `scene_0/calib/`: six camera intrinsics in `Intrinsic/` and the front-camera transform in `multi_calib_result.txt`. `X_cam0 = Rcl @ X_lidar + Pcl`, with translation in meters. The overlay applies pinhole projection and radtan distortion on the original image.
- `scene_0/gnss_odom.csv`: reference trajectory in meters, with `timestamp_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id`. Quaternion order is XYZW; poses describe `base_link` in `map`. Prediction CSVs use the same first eight fields. TUM inputs use decimal seconds and the same pose order.

Local `scene_0` through `scene_6` correspond to M0S0 through M0S6. This reference describes the curated sample; it does not assume the full download has the same layout.
