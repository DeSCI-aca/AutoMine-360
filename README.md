# AutoMine-360

AutoMine-360 is a long-term multimodal dataset for surround-view perception and map updating in open-pit mines. The devkit provides six-camera previews, LiDAR-to-camera projection, and an odometry benchmark.

## Data

- **Full dataset:** [Baidu Netdisk](https://pan.baidu.com/s/18EnSM1mAWwitODEINag98g), access code `u6x5`.
- **M0S0 sample:** A 120-second excerpt (approximately 13.03 GB). Once the sample appears under [Releases](https://github.com/DeSCI-aca/AutoMine-360/releases), download all seven `M0S0-sample.tar.part-*` files and `SHA256SUMS` into one directory. Run `sha256sum -c SHA256SUMS`, then `cat M0S0-sample.tar.part-* | tar -xf -`.
- **Data license:** [CC BY-NC 4.0](automine_devkit/DATA_LICENSE.md).

## M0S0 examples

![Six synchronized camera views from M0S0](docs/images/m0s0-surround.jpg)

*A synchronized six-camera frame from the M0S0 sample.*

![Front camera image overlaid with projected LiDAR points](docs/images/m0s0-projection.jpg)

*Nearest-time LiDAR scan projected onto the original front-camera image. Point color encodes depth.*

### Sensor frames and extrinsics

![M0S0 frame graph: surround cameras and LiDAR into cam0; time-varying base_link pose into map](docs/images/m0s0-frame-relationships.svg)

Arrows indicate coordinate-transform direction, not physical placement. See the [calibration conventions](automine_devkit/DATA_FORMAT.md#calibration-conventions) for transform composition and which parameters are included in the sample.

## Quickstart

```bash
git clone https://github.com/DeSCI-aca/AutoMine-360.git
cd AutoMine-360/automine_devkit
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest -v
```

Set `SAMPLE` to the extracted directory containing `manifest.json` and `scene_0/`:

```bash
SAMPLE=/path/to/scene_0_sample
mkdir -p outputs
python verify_sample.py "$SAMPLE"
python automine.py --root "$SAMPLE" preview scene_0 --output outputs/preview.html
python project_front.py --root "$SAMPLE" --scene scene_0 --output outputs/projection.png
python odometry.py "$SAMPLE/scene_0/gnss_odom.csv" baselines/lidar.csv
python odometry.py "$SAMPLE/scene_0/gnss_odom.csv" baselines/vision.csv --max-gap-ms 400 \
  --camera-extrinsics "$SAMPLE/scene_0/calib/multi_calib_result.txt"
```

Without the dataset, try the synthetic scoring example:

```bash
mkdir -p outputs
python make_odometry_sample.py outputs/odom_smoke
python odometry.py outputs/odom_smoke/reference.csv outputs/odom_smoke/prediction.csv
```

## Devkit

See the [devkit guide](automine_devkit/README.md) for baseline regeneration and expected metrics, and the [data format reference](automine_devkit/DATA_FORMAT.md) for timestamps, frames, and calibration.
