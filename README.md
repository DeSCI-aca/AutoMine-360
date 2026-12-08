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

![M0S0 LiDAR-centered calibration graph with documented and pending transforms](docs/images/m0s0-frame-relationships.svg)

LiDAR is the primary sensor. The odometry poses refer to GNSS, not LiDAR. GNSS is mounted approximately 30 cm below LiDAR; this is an installation estimate, not a calibrated transform. See the [calibration conventions](automine_devkit/DATA_FORMAT.md#calibration-conventions) for the pending sensor pairs.

## Quickstart

```bash
git clone https://github.com/DeSCI-aca/AutoMine-360.git
cd AutoMine-360/automine_devkit
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest -v
```

Set `SAMPLE` to the extracted directory containing `manifest.json`. The loader accepts the public sequence ID `M0S0` for both archive layouts.

```bash
SAMPLE=/path/to/extracted-sample
mkdir -p outputs
python verify_sample.py "$SAMPLE"
python automine.py --root "$SAMPLE" preview M0S0 --output outputs/preview.html
python project_front.py --root "$SAMPLE" --scene M0S0 --output outputs/projection.png
```

Without the dataset, try the synthetic scoring example:

```bash
mkdir -p outputs
python make_odometry_sample.py outputs/odom_smoke
python odometry.py outputs/odom_smoke/reference.csv outputs/odom_smoke/prediction.csv
```

## Devkit

See the [devkit guide](automine_devkit/README.md) for baseline regeneration and expected metrics, and the [data format reference](automine_devkit/DATA_FORMAT.md) for timestamps, frames, and calibration.
