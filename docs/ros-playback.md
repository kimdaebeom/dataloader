# ROS playback

ROS 1 and ROS 2 use the same converted data and YAML config. Only the launch command differs.

<a id="launch"></a>
<details open>
<summary><strong>Launch</strong></summary>

<br>

```bash
# ROS 1
roslaunch dataloader player.launch \
  config:=$(rospack find dataloader)/config/mulran.yaml

# ROS 2
ros2 launch dataloader player.launch.py \
  config:=$(ros2 pkg prefix dataloader)/share/dataloader/config/mulran.yaml
```

Copy a config before editing it when you need reproducible experiment settings.

</details>

<a id="mcap-folder-picker"></a>
<details open>
<summary><strong>ROS 2 MCAP folder picker</strong></summary>

<br>

Launch the player without editing a sequence path:

```bash
# ROS 1: converted ROS 2 MCAP sequences only
roslaunch dataloader mcap_player.launch

# ROS 2: converted ROS 2 MCAP sequences or original ROS 2 bags
ros2 launch dataloader mcap_player.launch.py
```

The desktop dashboard opens first. Select **Choose folder** in its Source card,
then choose one of these folders:

- A converted `ros2_mcap` sequence containing `manifest.yaml`. The unified
  player publishes the configured Livox, IMU, and GNSS topics.
- An original ROS 2 bag containing `metadata.yaml`. On ROS 2, the launcher
  delegates playback to `ros2 bag play` using the configured rate, loop, and
  raw-bag pause settings. Original bags start immediately by default; set
  `raw_bag_start_paused: true` if a paused start is preferred.

Selecting a parent folder is also supported. If several playable folders are
found within three directory levels, a second dialog lists them for selection.
The same dashboard provides play/pause, stop, live speed, loop, progress,
elapsed time, event counts, and the active source path.

For non-interactive use, disable `select_folder` and set `input_path` in the
MCAP config. `DATALOADER_PLAYBACK_PATH` can also preselect a path for scripted
or remote sessions.

The graphical picker uses Python Tk, with Zenity as a fallback. Install Livox
playback dependencies from their official version-pinned sources with:

```bash
./scripts/install_livox_ros_dependencies.sh
```

The installer is independent of other workspaces on the computer. See
[Installation](installation.md#livox-playback-dependencies) for details.

</details>

<a id="required-selection"></a>
<details>
<summary><strong>Required selection</strong></summary>

<br>

```yaml
data_root: /data/converted
dataset: mulran
sequence: KAIST01

primary_lidar: ouster
start_lidar_frame: 0
end_lidar_frame: -1
```

The player selects the time interval from the primary LiDAR frame indices, then publishes enabled sensor events that fall inside it. `-1` selects the final frame.

</details>

<a id="playback-controls"></a>
<details>
<summary><strong>Playback controls</strong></summary>

<br>

```yaml
play_rate: 1.0
loop: false
control_ui: true
keyboard_control: true
start_paused: true
```

With `control_ui: true`, use the dashboard to:

- Play, pause, stop, and replay from the beginning.
- Change playback speed between `0.25x` and `4x` while playing.
- Enable looping and monitor progress, elapsed time, and event count.

`Space` toggles play/pause and `Esc` stops while the dashboard is focused.
Closing the window stops playback cleanly. For original ROS 2 bags, pause,
resume, and live rate changes use the rosbag2 player services; stop before
changing the loop setting.

If no graphical display is available, the player falls back to terminal
controls. Press `Space` to play or pause and `Q` to quit. Disable
`keyboard_control` for non-interactive launches and set `start_paused: false`
if playback should begin immediately.

</details>

<a id="sensors-topics-and-frames"></a>
<details>
<summary><strong>Sensors, topics, and frames</strong></summary>

<br>

Enable only the streams you need:

```yaml
publish:
  ouster: true
  radar: false
  gps: true
  imu: true
  imu_mag: false
  clock: true
```

Override defaults from the manifest when necessary:

```yaml
topics:
  ouster: /points_raw
  imu: /imu/data

frame_ids:
  ouster: lidar
  imu: imu_link
```

`/clock` is published by default. Set `use_sim_time` in downstream ROS nodes when they should follow dataset time.

</details>

<a id="pose-based-point-transforms"></a>
<details>
<summary><strong>Pose-based point transforms</strong></summary>

<br>

Leave transforms disabled when an algorithm expects scans in their original sensor frame:

```yaml
transform:
  enabled: false
```

Use a pose track recorded in the manifest:

```yaml
transform:
  enabled: true
  pose_source: gt
  output_frame_id: map
  apply_to_pointcloud: true
  publish_pose: true
  pose_topic: /dataloader/pose
  pose_timestamp_tolerance_ns: 50000000
```

Or provide an external TUM pose file and an optional 4-by-4 static transform:

```yaml
transform:
  enabled: true
  pose_source: custom
  pose_file: /data/poses/slam.txt
  pose_format: tum
  static_matrix_file: /data/poses/submap_transform.txt
  static_transform_order: after_pose
  output_frame_id: map
```

`after_pose` computes `T_static @ T_pose`; `before_pose` computes `T_pose @ T_static`. A scan is published in its raw frame when no pose is found within the configured tolerance.

</details>

<a id="optional-helipr-message-packages"></a>
<details>
<summary><strong>Optional HeLiPR message packages</strong></summary>

<br>

`livox_avia` requires a Livox `CustomMsg` package. The bundled dependency
installer provides `livox_ros_driver2` for both ROS 1 and ROS 2 without using
another local workspace. `inspva` requires `novatel_gps_msgs`. These
dependencies are checked only when the corresponding stream is enabled.

</details>
