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

The default range (`start_lidar_frame: 0`, `end_lidar_frame: -1`) replays
**all recorded events of the enabled sensors**, including events before the first
and after the last primary LiDAR header. Full playback does not require a primary
LiDAR stream, so IMU-only recordings can also be played.

A positive `start_lidar_frame` sets an inclusive lower timestamp boundary.
A nonnegative `end_lidar_frame` sets an inclusive upper timestamp boundary.
These explicit boundaries apply to every other enabled sensor; primary LiDAR
frames are selected by index. Invalid or out-of-range indices are rejected.
`-1` leaves the end open through the final enabled event, not merely the last
LiDAR header. The displayed duration and `/clock` follow the selected events.

No guessed scan duration, IMU tail, interpolation, or timestamp repair is applied.
When trimming a recording, include enough recorded data for downstream algorithms
that need measurements beyond a scan's header timestamp. Missing source data
cannot be reconstructed by playback.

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
read_ahead_queue_size: 100  # ROS 2 default; ROS 1 defaults to 0
read_ahead_worker: process
read_ahead_workers: 1       # Increase only when conversion throughput needs it.
```

Converted playback uses monotonic wall-clock deadlines relative to the first
selected event. File loading and publishing time count toward the next deadline;
when an event is late it is published without an extra interval wait. Events are
not dropped to catch up, and message timestamps, point times, and recorded units
are preserved. Pause/resume and rate changes update the time reference without
counting paused time. Looping retains the existing restart-at-original-time behavior.

On ROS 2, one preparation process loads and converts upcoming events into a
bounded FIFO queue by default. `read_ahead_workers` selects the number of process
workers. Tasks are submitted ahead up to the queue capacity and their results are
consumed in recording order, even when workers finish out of order. They serialize messages before the publishing
thread reaches their deadlines. This follows the read-ahead approach used by
[rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_transport/src/rosbag2_transport/player.cpp); a separate process prevents Python point conversion from holding the
publishing thread's interpreter lock. Only the parent process publishes ROS
messages. The worker uses `spawn`, without inheriting an initialized DDS runtime.

ROS 1 keeps synchronous preparation by default (`read_ahead_queue_size: 0`).
Passing large Python ROS 1 message objects between processes can cost more than
it saves. Read-ahead is opt-in there and should be measured on the target workload.
ROS 2 can pass serialized bytes through its public publishing API instead.

CSV cache rows are immutable tuples. A garbage-collection pass before starting
the dataset clock lets Python exclude these read-only rows from later cyclic
collections, reducing long pauses when caches are large. Automatic garbage
collection remains enabled with its existing policy.

`read_ahead_queue_size` bounds the total submitted process tasks and completed
results (not bytes). The thread alternative allows one additional in-flight event. The queue fills before dataset time starts, including at
each loop restart, so starting playback has an additional buffering delay. Large
clouds, images, and copied CSV/pose caches increase memory usage. Reduce the queue
size on memory-constrained systems. Each additional process also has its own
decoding caches; more workers do not guarantee higher throughput. `read_ahead_worker: thread` avoids the extra
process but can reintroduce Python scheduling stalls. Set
`read_ahead_queue_size: 0` to use synchronous preparation. Applications embedding
the player must guard their entry point with `if __name__ == "__main__":` when
using the process worker, as the supplied launch scripts do.

If preparation cannot keep up, the queue empties and playback warns; events are
still retained. Playback also warns when publication is more than 100 ms behind
its schedule, including repeated short preparation stalls. This is only a warning
threshold, not an inserted delay or a correction to the data. Lower the playback
rate if the workload exceeds the available throughput, or increase
`read_ahead_workers` when CPU conversion is the bottleneck. Stop waits for already-submitted bounded preparation work to finish; no more
events are published after stop. Stalled
storage can delay shutdown. CPU or I/O overload, DDS backpressure, and downstream
message conversion or callbacks can still delay delivery. This is not a hard
real-time guarantee and does not validate sensor units or clock alignment.

Unsupported enabled sensor formats are rejected before playback starts.
Unreadable or incomplete samples produce warnings and cannot be published. Duplicate CSV timestamps retain the existing
last-row lookup behavior and produce a warning. Treat these warnings as incomplete
playback, not successful delivery of every selected event. Known CSV formats such
as `ros_imu` can also use a descriptive manifest kind such as `imu`.

Recorded `ros_imu` covariance is preserved. The `xsens_imu` CSV format has no
covariance fields, so its messages use the ROS convention of all zeros for unknown
covariance. Orientation-only rows mark unavailable angular velocity and linear
acceleration with covariance element zero set to `-1`. No units or sensor clock
offsets are guessed. See the [sensor_msgs/Imu definition](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg).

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

<a id="dds-large-messages"></a>
<details>
<summary><strong>ROS 2: transport and throughput</strong></summary>

<br>

The player uses the selected ROS middleware and its configuration. It does not
set DDS heartbeat intervals, change host socket buffers, or switch DDS vendors.
Read-ahead reduces preparation stalls; it cannot prevent transport retransmissions
or guarantee deadlines under CPU, storage, or network overload.

For transport-specific issues, consult the
[official ROS 2 DDS tuning guide](https://github.com/ros2/ros2_documentation/blob/jazzy/source/How-To-Guides/DDS-tuning.rst).
Large nested messages such as Livox `CustomPoint[]` also require conversion work
in Python subscribers. Measure the intended subscribers and network, and reduce
playback speed when the full pipeline cannot keep up. Higher playback rates are
requests, not guaranteed throughput.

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

See [playback release notes](playback-release-notes.md) for behavior changes and validation limits.


## Recorded PointCloud2 payloads

The player supports `kind: pointcloud2`, `format: native_ros_pointcloud2_payload`.
A sensor specifies `frame_metadata` (CSV keyed by `relative_path`) and
`schema_file` (JSON with a `cloud_schemas` mapping). Each metadata row identifies
its `schema_id`, recorded `header_timestamp_ns`, and `frame_id`. Existing
`tpt_bench` recordings use their recorded `tpt_extension.json` as the schema file.

The player restores the original fields, datatypes, offsets, byte order, organized
shape, row padding, and payload bytes. It checks strides, fields, and payload size.
The timeline schedules publication; the recorded header remains the message's
header. There is no conversion of point time units. Optional spatial transforms
modify only x/y/z and support nonstandard offsets, row strides, and byte order.

## Subscriber QoS during recorded-data playback

The ROS 2 converted-data player publishes with reliable QoS. A best-effort
subscriber can match it, but does not request recovery of missing samples.
For recorded-data processing that requires every measurement, configure the
subscriber as reliable too. Use the subscriber's standard ROS QoS override support
where provided; reliability is not a timestamp correction and can introduce
retransmission latency under packet loss. Choose history/depth for the workload.

The companion C++ SE3-LIO subscriber now enables the standard rclcpp QoS override
API, while retaining best-effort defaults for live sensors. For example, with
player topics `/dataloader_bench/livox` and `/dataloader_bench/imu`:

```bash
ros2 run se3_lio lio_node --ros-args \
  --params-file /path/to/se3_lio/ros/ros2/config/params.yaml \
  -p use_sim_time:=true \
  -p lidar_topic:=/dataloader_bench/livox \
  -p imu_topic:=/dataloader_bench/imu \
  -p qos_overrides./dataloader_bench/livox.subscription.reliability:=reliable \
  -p qos_overrides./dataloader_bench/imu.subscription.reliability:=reliable
```

Override keys use the fully resolved topic names. Both ends must support reliable
communication; a reliable subscriber cannot receive from a best-effort publisher.
This receiver change belongs to SE3-LIO and must be built/distributed separately
from dataloader. Other consumers must configure their own subscriptions.
See [rclcpp QoS overrides](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/qos_overriding_options.hpp).


## Timestamp fidelity and invalid data

`timeline.csv` schedules events in integer nanoseconds. The recorded message
`header.stamp` and Livox `timebase` are separate values: when metadata records
both, the player restores both, even when either is zero or differs from the
scheduled timestamp. Per-point offsets remain in their recorded units. Playback
rate changes only wall-clock scheduling, never these sensor values. The player
does not infer clock offsets, fill IMU samples, or hide acquisition gaps.

Named `frame_metadata` CSVs use `timestamp_ns` and optionally `sensor` and
`payload_path` (or `relative_path`) as their lookup key. They may record
`header_timestamp_ns`, `frame_id`, `timebase_ns`, `lidar_id`, `point_count`, and
`reserved` (three bytes as JSON or hexadecimal). Legacy four-column Livox files
remain readable. New ROS 2 MCAP conversions write `metadata/messages.csv`,
including the original header, log and publish timestamps. Existing converted
files lacking these fields cannot recover information that was never saved;
reconvert from the original recording when exact reconstruction requires it.

The default `error_policy: stop` stops on an unreadable or incomplete sample and
returns a nonzero terminal exit status. Non-finite IMU values are invalid. Missing
CSV files, ambiguous duplicate CSV timestamps and invalid timeline order fail
validation/startup; they are not repaired by replacing timestamps. Equal LiDAR
timestamps with distinct payload paths remain valid.

Set `error_policy: skip` only for deliberate partial replay. It logs failures,
counts omitted events and finishes as `incomplete`, with terminal exit status 2.
The dashboard displays the incomplete/error state. Normal user cancellation is
reported as stopped. These policies apply to converted datasets; raw bags use
the ROS bag player's own behavior.

## Completion reports and DDS acknowledgment

Optional converted-player parameters:

```yaml
error_policy: stop
playback_report_path: /tmp/playback-result.json
wait_acked_timeout_sec: -1.0
```

The JSON report records final state, expected events per pass, completed passes,
published counts, failed events and the first failure. It is written atomically
when an initialized replay finishes or stops. Startup failures are reported by
the CLI before a playback report is available. Published counts are **not**
subscriber receipt or algorithm completion counts.

For ROS 2, `wait_acked_timeout_sec` optionally waits at the end of each pass for
the standard middleware acknowledgment API. `-1` disables waiting (the default),
`0` checks immediately, and a positive value bounds the total wait in seconds.
A timeout is an error; stop remains responsive. This is a completion timeout,
not an added sensor timestamp offset or guessed tail of IMU samples.

Acknowledgment covers matched reliable DDS readers only. It does not require
that any reader exists, does not apply to best-effort readers, and does not
confirm that a SLAM callback finished processing. Start required subscribers
before playback and verify their own input/output counts when that matters.
ROS 1 rejects this DDS-only option. The approach uses the public
[rclpy publisher API](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/publisher.py)
and the optional acknowledgment wait used by
[rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_transport/include/rosbag2_transport/play_options.hpp).

## Validate before playback

```bash
dataloader-validate /data/converted/sequence --check-payloads --json
```

The validator checks timeline order, referenced files, CSV rows, duplicate or
missing IMU timestamps, non-finite measurements, metadata and native cloud
schemas. `--check-payloads` reads every supported LiDAR payload and verifies
SHA-256 where the recording supplies it. It reports exact gaps without guessing
which gap is a sensor fault. It cannot establish physical sensor synchronization.

The ROS-independent `Dataset` API also exposes `header_timestamp_ns` and
`timebase_ns` separately from `timestamp_ns`. Unknown metadata is `None`.
`Dataset.lidar().structured()` preserves native PointCloud2 fields, including
organized row padding and big-endian data. Time queries require integer
nanoseconds rather than rounded floating-point epoch values.
