# Multi-LiDAR and camera bag association

This ROS 2 package copies every record from an input bag without changing its topic,
serialized payload, receive timestamp, send timestamp, or ROS header stamp. It adds
one `/multi_lidar_cam_association/groups` record for every configured top-LiDAR scan.

The first configured topic is the temporal reference. For each associated sensor,
the selected message minimizes:

```text
abs(sensor_header_stamp - (reference_header_stamp + timestamp_offset_ms))
```

The default configuration uses `/sensor/lidar/top/points` as the reference and uses
header-stamp offsets of `-27`, `-14`, and `11` milliseconds for the front, left, and
right LiDARs, respectively. It preserves the existing offsets for all eight cameras.
Original sensors and FAST-LIO topics are not retimestamped.

## Build

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash

rosdep install \
  --from-paths src/multi_lidar_cam_association \
  --ignore-src \
  --rosdistro jazzy \
  -r -y

colcon build \
  --packages-select multi_lidar_cam_association \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

source install/setup.bash
```

Source `/opt/ros/jazzy/setup.bash` and `~/ros2_ws/install/setup.bash` in every new
terminal before using the package.

## Create an associated bag

The output directory must not already exist.

```bash
ros2 run multi_lidar_cam_association associate_bag \
  --input ~/data/2026_02_25-12_32_53_dean_village-st_andrew_sq_82_fastlio \
  --output ~/data/2026_02_25-12_32_53_dean_village-st_andrew_sq_82_fastlio_associated
```

Use another configuration when required:

```bash
ros2 run multi_lidar_cam_association associate_bag \
  --input /absolute/path/to/input_bag \
  --output /absolute/path/to/output_bag_associated \
  --config /absolute/path/to/association_config.yaml
```

The transformer automatically validates its completed output record by record. To
repeat validation without rewriting the output:

```bash
ros2 run multi_lidar_cam_association associate_bag \
  --validate-only \
  --input ~/data/2026_02_25-12_32_53_dean_village-st_andrew_sq_82_fastlio \
  --output ~/data/2026_02_25-12_32_53_dean_village-st_andrew_sq_82_fastlio_associated
```

Inspect the resulting topic and message counts with:

```bash
ros2 bag info \
  ~/data/2026_02_25-12_32_53_dean_village-st_andrew_sq_82_fastlio_associated
```

An `association_summary.yaml` file is also written inside the output bag directory.

## RViz visualization

The toy RViz configuration displays:

- Top, front, left, and right LiDAR point clouds.
- Six camera directions: forward (`fsp_l`), left-front (`lspf_r`), left-rear
  (`lspr_l`), rear (`rsp_l`), right-rear (`rspr_r`), and right-front (`rspf_l`).

`fsp_r` and `rsp_r` remain in every association group but are omitted from RViz because
they are the second members of the forward and rear stereo pairs.

Launch RViz and play the associated bag together:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch multi_lidar_cam_association view_sensors.launch.py \
  bag_path:=~/data/2026_02_25-12_32_53_dean_village-st_andrew_sq_82_fastlio_associated
```

The launch file waits two seconds for RViz, publishes `/clock`, applies the recorded
sensor-compatible QoS overrides, and plays only the four LiDARs, six compressed camera
streams, `/tf`, and `/tf_static`. The defaults are:

```text
rate:=1.0
delay:=2.0
loop:=false
use_sim_time:=auto
```

For slower looping playback:

```bash
ros2 launch multi_lidar_cam_association view_sensors.launch.py \
  bag_path:=~/data/2026_02_25-12_32_53_dean_village-st_andrew_sq_82_fastlio_associated \
  rate:=0.5 \
  loop:=true
```

To launch RViz without starting bag playback, for example for live topics:

```bash
ros2 launch multi_lidar_cam_association view_sensors.launch.py \
  use_sim_time:=false
```

The LiDAR displays request best-effort, volatile, keep-last depth 10. Bag playback
offers the LiDARs as reliable so both best-effort and reliable RViz subscriptions are
compatible. The compressed camera displays and playback publishers use reliable,
volatile, keep-last depth 10. The fixed frame is `lidar_top`.

RViz displays the original sensor messages. It does not consume the association-group
topic and therefore does not visually retimestamp or republish the selected matches.
Consumers that need exact groups must read
`/multi_lidar_cam_association/groups` directly.
