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

The full dataset and the standalone 120-second **M0S0** sample (`M0S0-sample.zip`) use the same [Baidu Netdisk share](https://pan.baidu.com/s/18EnSM1mAWwitODEINag98g) (access code `u6x5`). See the [project homepage](../README.md#data) for verification, extraction, and the GitHub Release mirror status. See also the [data license](DATA_LICENSE.md) and [format reference](DATA_FORMAT.md).

Once the sample has been obtained, set `SAMPLE` to the directory containing `manifest.json`. The loader resolves `M0S0` for both archive layouts:

```bash
SAMPLE=/path/to/extracted-sample
mkdir -p outputs
python verify_sample.py "$SAMPLE"
python automine.py --root "$SAMPLE" preview M0S0 --output outputs/preview.html
python project_front.py --root "$SAMPLE" --scene M0S0 --output outputs/projection.png
```

The manifest covers 4,005 files. Open the HTML for a six-camera preview. The PNG shows a nearest-time front-camera LiDAR overlay, without scan deskew or ego-motion compensation.

## Odometry baselines

The supplied predictions describe LiDAR and front-camera motion, respectively. GNSS odometry describes the GNSS frame. Do not compare these predictions directly against GNSS odometry until the GNSS–LiDAR calibration is available and the poses have been converted to the same tracked frame. The older metric JSONs are retained only as diagnostic records from an unverified frame assumption, not benchmark scores. LiDAR translation is metric; monocular VO has no metric scale. Neither baseline includes loop closure.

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
