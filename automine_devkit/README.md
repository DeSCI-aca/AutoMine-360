# AutoMine-360 Devkit

Load six-camera sequences, preview synchronized image groups, project LiDAR into the front camera, and score odometry. The supported benchmark is odometry, with LiDAR-only ICP and front-camera monocular VO baselines.

## Install and test

From this directory, use Python 3.9 or newer:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest -v
```

## Data

The full dataset is available via [Baidu Netdisk](https://pan.baidu.com/s/18EnSM1mAWwitODEINag98g) (access code `u6x5`). The separately packaged **M0S0** sample is a 120-second excerpt, approximately 13.03 GB. Its download is not yet listed. See [data license](DATA_LICENSE.md) and [format reference](DATA_FORMAT.md).

Once the sample has been obtained, set `SAMPLE` to the directory containing `manifest.json` and `scene_0/`:

```bash
SAMPLE=/path/to/scene_0_sample
mkdir -p outputs
python verify_sample.py "$SAMPLE"
python automine.py --root "$SAMPLE" preview scene_0 --output outputs/preview.html
python project_front.py --root "$SAMPLE" --scene scene_0 --output outputs/projection.png
```

The manifest covers 4,005 files. Open the HTML for a six-camera preview. The PNG shows a nearest-time front-camera LiDAR overlay, without scan deskew or ego-motion compensation.

## Score the supplied predictions

```bash
REF="$SAMPLE/scene_0/gnss_odom.csv"
python odometry.py "$REF" baselines/lidar.csv
python odometry.py "$REF" baselines/vision.csv --max-gap-ms 400 \
  --camera-extrinsics "$SAMPLE/scene_0/calib/multi_calib_result.txt"
```

See `baselines/lidar_metrics.json` and `baselines/vision_metrics.json` for expected results. LiDAR translation is metric; monocular VO has no metric scale and is evaluated using relative rotation only. These are reference odometry implementations without loop closure, not results from the paper's SLAM table.

To regenerate predictions:

```bash
python run_baseline.py --root "$SAMPLE" --method lidar --output outputs/lidar.csv
python -m pip install opencv-python-headless
python run_baseline.py --root "$SAMPLE" --method vision --output outputs/vision.csv
```

The published vision trajectory was generated with OpenCV 5.0.0; regenerated results may vary by build. To test scoring without any dataset download:

```bash
mkdir -p outputs
python make_odometry_sample.py outputs/odom_smoke
python odometry.py outputs/odom_smoke/reference.csv outputs/odom_smoke/prediction.csv
```

Expected: 201 APE matches, 20 RPE pairs, full coverage, and both RMSE values below `1e-9` m.
