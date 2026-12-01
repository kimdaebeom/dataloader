# AutoDataloader

Convert autonomous-driving datasets into one timestamped layout, then use the same Python API and ROS player across datasets.

> Conversion, validation, and reading are ROS-independent. ROS is required only for playback.

## Highlights

| Capability | Included |
| --- | --- |
| Unified data | `manifest.yaml`, `timeline.csv`, `sensors/`, and `poses/` |
| Dataset adapters | [MulRan](https://sites.google.com/view/mulran-pr), [HeLiPR](https://sites.google.com/view/heliprdataset), [SemanticKITTI](https://www.semantic-kitti.org/), and ROS 2 MCAP |
| Python tools | Converter, batch conversion, reader, validator, and summary CLI |
| LiDAR readers | Ouster, Velodyne, Livox Avia, and Aeva |
| ROS playback | ROS 1 catkin and ROS 2 colcon, with time, topics, and pose transforms |

## Quick start

<details open>
<summary><strong>Install</strong></summary>

<br>

#### Python

Install the public package from PyPI:

```bash
python3 -m pip install autodataloader
```

The distribution is named `autodataloader`; import it as `dataloader`. The PyPI command-line tools provide ROS-independent conversion, reading, validation, and inspection. Optional playback modules require ROS; build the ROS package from a source checkout as described below.

#### ROS 1

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/kimdaebeom/dataloader.git
cd ..
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

#### ROS 2

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/kimdaebeom/dataloader.git
cd ..
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select dataloader
source install/setup.bash
```

</details>

<details>
<summary><strong>Convert</strong></summary>

<br>

#### Python CLI

```bash
dataloader-convert \
  --dataset mulran \
  --source /data/raw/mulran/KAIST01 \
  --output /data/converted
```

#### Python API

```python
from dataloader import Dataset, convert_dataset

result = convert_dataset(
    dataset="mulran",
    source="/data/raw/mulran/KAIST01",
    output_root="/data/converted",
)
dataset = Dataset(result["sequence_dir"])
points = dataset.lidar(frame=0).numpy()  # float32 [N, 4]
```

#### ROS 1

```bash
rosrun dataloader dataloader_convert.py \
  --dataset mulran \
  --source /data/raw/mulran/KAIST01 \
  --output /data/converted
```

#### ROS 2

```bash
ros2 run dataloader dataloader_convert \
  --dataset mulran \
  --source /data/raw/mulran/KAIST01 \
  --output /data/converted
```

</details>

<details>
<summary><strong>Playback</strong></summary>

<br>

Choose a config from `config/` and set its dataset root and sequence.
The desktop player opens before playback so you can choose the source folder
and control play/pause, stop, live speed, loop, progress, and elapsed time in
one window.

#### Config-based playback

```bash
# ROS 1
roslaunch dataloader player.launch \
  config:=$(rospack find dataloader)/config/mulran.yaml

# ROS 2
ros2 launch dataloader player.launch.py \
  config:=$(ros2 pkg prefix dataloader)/share/dataloader/config/mulran.yaml
```

#### Folder-based MCAP playback

```bash
# ROS 1: converted MCAP sequences
roslaunch dataloader mcap_player.launch

# ROS 2: converted sequences or original ROS 2 bags
ros2 launch dataloader mcap_player.launch.py
```

Select **Choose folder** in the dashboard. Converted sequences contain
`manifest.yaml`; original ROS 2 bags contain `metadata.yaml`.

For Livox playback, use a ROS source checkout. The bundled installer downloads
version-pinned dependencies into the current workspace:

```bash
cd ~/ros2_ws/src/dataloader
source /opt/ros/jazzy/setup.bash
./scripts/install_livox_ros_dependencies.sh
source ../../install/setup.bash
ros2 launch dataloader mcap_player.launch.py
```

</details>

## Documentation

- [Installation](https://github.com/kimdaebeom/dataloader/blob/master/docs/installation.md) — Python, ROS 1, and ROS 2
- [Usage](https://github.com/kimdaebeom/dataloader/blob/master/docs/usage.md) — CLI and Python API
- [Dataset layouts](https://github.com/kimdaebeom/dataloader/blob/master/docs/datasets.md) — expected raw input structures
- [Converted format](https://github.com/kimdaebeom/dataloader/blob/master/docs/format.md) — manifest, timeline, poses, and storage modes
- [ROS playback](https://github.com/kimdaebeom/dataloader/blob/master/docs/ros-playback.md) — configuration, topics, and transforms
- [Development](https://github.com/kimdaebeom/dataloader/blob/master/docs/development.md) · [Release checklist](https://github.com/kimdaebeom/dataloader/blob/master/docs/releasing.md)

<details>
<summary><strong>Supported datasets</strong></summary>

<br>

| Dataset | Converter | LiDAR formats |
| --- | --- | --- |
| [MulRan](https://sites.google.com/view/mulran-pr) | Yes | Ouster |
| [HeLiPR](https://sites.google.com/view/heliprdataset) | Yes | Ouster, Velodyne, Livox Avia, Aeva |
| [SemanticKITTI](https://www.semantic-kitti.org/) | Yes | Velodyne |
| ROS 2 MCAP | Yes | Livox CustomMsg, IMU, NavSatFix |

SemanticKITTI currently expects the preprocessed `pcd/` plus `odom_tum.txt` layout described in [Dataset layouts](https://github.com/kimdaebeom/dataloader/blob/master/docs/datasets.md#semantickitti). Native KITTI/KITTI Odometry input is not yet supported.

</details>

Released under the [MIT License](https://github.com/kimdaebeom/dataloader/blob/master/LICENSE).


For timestamp preservation, invalid-data handling, completion reports, and full
payload checks, see [playback and validation](docs/ros-playback.md#timestamp-fidelity-and-invalid-data).
The [release candidate notes](docs/playback-release-notes.md) distinguish verified
behavior from storage, middleware and target-machine checks that remain open.
