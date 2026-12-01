# Playback release candidate — 2026-12-01

The player preserves recorded sensor timing without guessing clock corrections,
units, scan duration, or missing IMU samples. The eighth real-data sequence was
verified from a temporary internal-disk copy after external USB read failures.
Package version 0.2.0 is unchanged; this update does not publish a PyPI release.

## Changes

- Full playback (`start_lidar_frame: 0`, `end_lidar_frame: -1`) includes all enabled
  sensor events, including recorded pre/post-roll. Explicit frame bounds remain
  inclusive timestamp cuts; invalid bounds fail instead of being clamped.
- Removed the experimental IMU tail, Cyclone tuning profiles, and automatic
  five-times-median gap heuristic. No replacement timing offset is applied.
- Xsens CSV covariance follows the ROS unknown/unavailable conventions rather
  than invented values. Recorded `ros_imu` values and covariance are preserved.
- Monotonic scheduling includes preparation/publication time in deadlines.
  Late events are retained. Pause, rate changes, looping, and stop preserve order.
- ROS 2 prepares and serializes messages ahead using a bounded executor queue.
  `read_ahead_workers` can provide parallel conversion; completed results are
  published in recording order. Default remains one worker. ROS 1 remains
  synchronous by default. See [configuration](ros-playback.md#playback-controls).
- Stop drains only already-submitted bounded work, then shuts down the executor.
  It does not publish those remaining results. This avoids the individual-future
  cancellation deadlock reproduced on Noetic's Python 3.8
  ([CPython issue 94440](https://github.com/python/cpython/issues/94440)).
- Native PointCloud2 payloads now use their recorded schemas and frame metadata.
  Fields, byte order, row padding, header, and payload are preserved. Optional
  spatial transforms respect arbitrary x/y/z offsets and organized row strides.
- Unsupported formats, ambiguous CSV timestamps and invalid timeline order fail
  explicitly. Unreadable/incomplete samples stop by default; deliberate skip
  mode reports incomplete playback, failure counts and a nonzero CLI exit code.
- Named metadata preserves message header time separately from the scheduling
  timestamp and Livox timebase, including zero values. Recorded lidar_id and
  reserved bytes are restored. The MCAP converter now saves these fields.
- Optional atomic JSON reports and standard ROS 2 acknowledgment waiting make
  completion auditable. DDS acknowledgment is not algorithm completion.
- The ROS-independent reader handles native PointCloud2 and exposes separate
  recorded times. Deep validation checks every payload and recorded checksum.
- Message construction is separate from publishers and playback controls.
  Spawned workers receive an explicitly initialized `MessagePreparer`, containing
  decoding inputs only. Reader, validator and player share native-cloud schema
  validation; both named and legacy metadata remain supported.
- Source distribution and wheel include the same optional player modules. CI
  checks their contents against source and verifies consistent package versions.

The 100 ms lateness threshold is diagnostic only. It never sleeps or changes
sensor timestamps. Queue capacities limit resources, not sensor timing. Startup
collects immutable CSV caches without disabling normal garbage collection.

## Verification

After refactoring, **70 tests pass in each of Noetic, Humble, Jazzy, Kilted and
Lyrical**. Fresh catkin/colcon builds and installed terminal error handling pass
on Noetic and Jazzy. A clean Python wheel installation runs the same suite with
five ROS-only tests skipped; all five ROS-free CLI commands work. The 26 Python
modules match between source, wheel and sdist.

Post-refactor Jazzy checks use real data from temporary internal-disk copies:
301 Livox clouds, 6,036 IMU samples and all 301 LIO outputs match in each DDS.
Both DDS implementations also preserve all fields, payloads and timestamps in a
31-frame native Ouster section. The Livox test retains the original recording's
post-roll: a cropped test ending 1.79 ms before the last scan finished delivered
every message, but correctly left that scan waiting for missing IMU coverage.
The player does not manufacture this missing data or extend explicit boundaries.

The full-sequence measurements below were collected before this structural
refactor; the post-refactor checks use the representative sections above.

| Real-data check | Result |
| --- | --- |
| Full source-to-player-to-DDS comparisons | 8 complete sequences; 608,115 LiDAR/IMU events match in order, fields and timestamps |
| Deep validation | 8 complete sequences; 34,407 LiDAR payloads read, all IMU tables checked, recorded checksums verified |
| ROS 2 transport matrix | Humble/Jazzy/Kilted/Lyrical × Fast DDS/Cyclone × Livox+IMU/native Ouster: all 16 representative runs pass |
| Installed terminal error handling | Both Noetic and Jazzy: normal completion 0; invalid IMU stops with 1; explicit skip returns incomplete with 2 |
| Dashboard, isolated virtual display | Play, pause, rate, resume, loop and stop pass with the actual player |
| Actual RViz, isolated virtual display | Subscribed to Ouster; 21 clouds published and acknowledged, process stayed alive; visual rendering was not asserted |

The eighth sequence (`tpt_bench/0007`) was verified from internal storage after
USB/UAS errors interrupted direct external-disk playback. Both DDS implementations
received all 3,136 native clouds with matching content at 4x. Temporary test copies
were hash-verified and removed; originals and host settings were unchanged.

Full transport comparisons used Jazzy/Fast DDS with two preparation workers,
queue capacity 100 for Livox/IMU and 8 for the large native clouds. They compare
every supported field and payload, with extra source hashing in the test harness;
these are correctness runs, **not throughput/latency benchmarks**. Other ROS/DDS
combinations use representative 31-cloud sections. Current real data cover
Livox/Avia, native Ouster, `ros_imu`, and `xsens_imu`; other sensor formats retain
synthetic coverage only. Message serialization alignment bytes are not compared.
The last empty-frame preservation fix is covered by regression tests; metadata
inspection confirmed all these real streams have nonempty recorded frame IDs.

### Full-sequence LIO on internal storage

The installed CLI and actual C++ SE3-LIO ran the full 154.78-second sequence at 1x
on Jazzy. Standard reliable subscriptions were selected for recorded-data
processing. Both observers received every LiDAR, IMU and clock message with exact
timestamps; LIO produced an output for every scan.

| DDS, default transport configuration | LiDAR / IMU received | LIO outputs | Maximum relative LiDAR arrival lateness | UDP receive-buffer drops |
| --- | --- | ---: | ---: | ---: |
| Fast DDS | 1,547 / 30,945 | 1,547 | 1.08 ms | 0 |
| Cyclone DDS | 1,547 / 30,945 | 1,547 | 2.77 ms | 0 |

Arrival lateness is relative to the minimum IMU arrival offset, excluding startup;
it is not absolute end-to-end latency. Each row is one run on one computer.
An earlier Cyclone run reached 201.14 ms with 23 UDP receive-buffer drops.
The spike did not recur in this internal-storage run, but this does not establish
that the earlier issue is permanently resolved or was caused by USB storage.
No experimental DDS XML or host tuning is shipped. Do not claim hard real-time
playback or a universal delivery deadline.

SE3-LIO's standard rclcpp QoS override support is a small change in the **separate
SE3-LIO repository**. It must be built/distributed separately; dataloader cannot
force a consumer's QoS. Its live-sensor default stays best-effort. Controlled
packet-loss testing showed that reliable subscriptions recovered all inputs,
where best-effort did not. Loss recovery does not guarantee low latency.

## Additional deployment checks

- Run the actual research subscriber and RViz on each target PC and network.
  Test cross-machine transport, long recordings, and required timing budgets.
  Fast DDS is the lower-latency tested path here; this is not universal.
- Select reliable subscriber QoS where every recorded measurement is needed.
  History depth and sustained consumer throughput still matter.
- Check physical clock alignment, calibration, units, and true acquisition gaps
  using source metadata. Playback preserves these; it cannot infer corrections.
- Full LIO comparisons used Jazzy. Other ROS versions passed regression tests,
  not the entire end-to-end LIO matrix. Connext and other licensed DDS, all sensor
  models, physical desktop/GPU behavior, and trajectory accuracy require further verification.

## References

- [rosbag2 player/read-ahead](https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_transport/src/rosbag2_transport/player.cpp)
- [rclcpp standard QoS overrides](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/qos_overriding_options.hpp)
- [ROS QoS compatibility](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)
- [ROS IMU conventions](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg)
