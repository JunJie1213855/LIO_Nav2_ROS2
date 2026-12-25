# cartographer_bag_tools

Input/config helpers for the RF2O bag, Cartographer bag and Gazebo Cartographer
2D mapping pipelines.

## Cartographer configuration files

All workspace-owned Cartographer Lua configs live in this package's `config/`
directory (versioned here, installed to
`share/cartographer_bag_tools/config`):

| File | Purpose |
|---|---|
| `config/cartographer_2d.lua` | 2D single-line LiDAR: LaserScan + IMU + odometry |
| `config/cartographer_mapping.lua` | Legacy 2D mapping: LaserScan + IMU + FAST-LIO `/odom` |
| `config/cartographer_simple.lua` | Legacy 2D mapping without external odometry |
| `config/cartographer_localization.lua` | Pure localization from `map.pbstream` |
| `config/cartographer_sim_2d.lua` | Gazebo 2D `diff_robot_2d_laser_odom` simulation |
| `config/cartographer_mid360_full.lua` | MID360 3D→2D `PointCloud2` + FAST-LIO odom prior |
| `config/cartographer_mid360_single.lua` | MID360 3D→2D `PointCloud2`, no external odometry (config retained; matching manual script was removed) |

The legacy launch files stay under
`nav2_planner_bringup/launch/cartographer_{2d,localization,mapping,simple}_launch.py`,
but resolve `-configuration_directory` from
`get_package_share_directory('cartographer_bag_tools')/config`. The official
upstream `backpack_2d.lua` remains provided by `cartographer_ros` and is not copied.

## Script naming and sensor convention

All workflow scripts under `scripts/` are grouped by purpose and include the
sensor category in the filename as `<domain>_<method>_<sensor>_<mode>.sh`:

| Directory | Contents |
|---|---|
| `scripts/2dslam/` | 2D mapping, localization, navigation and exploration workflows (including MID360 slice-projected-to-2D variants). |
| `scripts/3dslam/` | Integrated `mapping_mid360_sim.sh` (MID360 driver/Gazebo → FAST-LIO → TARE → FAR → SCAN-Planner) plus 3D SCAN-Planner / GroundSeg workflows. |
| `scripts/roboairy/` | RoboSense Airy dataset / rosbag workflows. |
| `scripts/helper/` | `kill_all.sh`, bag play/save helpers, map/point-cloud/TF utilities. |
| `scripts/build/` | Build scripts. |

Generic utilities (`build*`, `kill_all.sh`, `save_*`, `show_tf_tree.sh`,
`pgm_to_image.py`, `view_pcd.py`) keep their short utility names inside their
category directory.

| Token | Sensor / input | Cartographer path |
|---|---|---|
| `2dlidar` | 2D single-line LiDAR, native `LaserScan` / `MultiEchoLaserScan` | **Direct 2D mapping**. No 3D point cloud and no height-slice projection. |
| `mid360` | MID360 3D LiDAR, 3D `PointCloud2` | **3D-to-2D mapping**: `pointcloud_to_cloud2d` keeps the `[0.3, 2.0] m` height slice, flattens `z=0`, and sends `/cloud_2d (PointCloud2)` to Cartographer (`num_point_clouds=1`, `points2`). |
| `airy` | RoboSense Airy 3D LiDAR, rosbag datasets | Dataset playback workflows such as `roboairy/robo_mapping_carto_airy_bag.sh` and `roboairy/exploration_tare_airy_bag.sh`. |

`2dslam/mapping_carto_mid360_sim.sh` uses FAST-LIO-derived `/odom` as the Cartographer
odometry prior (`use_odometry=true`).
The pre-rename bare names are retired; always include the sensor token.

See `scripts/README.md` (in the workspace `scripts/` directory) for the full
function, usage, options, and Mermaid flowcharts of every simulation script.

* `scripts/multi_echo_to_laser_scan.py` — `sensor_msgs/MultiEchoLaserScan`
  → `sensor_msgs/LaserScan`. Keeps header/frame/angles/range limits, selects
  `echo_index` (default 0), and replaces missing/non-finite/out-of-range beams
  (including the SICK `range_max == 60.0 m` no-return sentinel) with `0.0`.
  RF2O treats only `0` as missing, so emitting `+inf` here would corrupt its
  range-flow estimate.
* `launch/bag_laser_input.launch.py` — starts the adapter and publishes the
  static `base_footprint -> horizontal_laser_link` TF. The laser is mounted at
  `(0, 0, 0.26)` in the simulated robot; the planar x/y offset is zero.
* `rviz/cartographer_bag.rviz` — Map + LaserScan + TF view without a robot
  model, used by the RF2O bag script.
* `rviz/cartographer_bag_carto.rviz` — Map + `/scan_matched_points2` +
  RobotModel + TF view, used when Cartographer itself consumes the bag through
  the installed official `cartographer_ros/backpack_2d.launch.py` and
  `backpack_2d.urdf`.
* `config/cartographer_sim_2d.lua` and `launch/cartographer_sim_launch.py` —
  pure-Cartographer 2D config/launch for the `get_urdf` Gazebo
  `diff_robot_2d_laser_odom` simulation: native `/scan_raw` LaserScan + `/imu`,
  `/odom_sim` prior, Cartographer-owned `map->odom->base_footprint`, plus
  `tf_to_odom.py` bridging Cartographer TF to `/odom` for Nav2.
* `scripts/occupancy_grid_threshold.py` — publishes `/map_hgvd` from raw `/map`
  for HGVD only. HGVD treats only exact value 0 as free, while Cartographer's
  raw OccupancyGrid has probability values such as 33 for free cells and -1 for
  unknown. The adapter maps `<65` to 0, `>=65` to 100, `<0` stays -1. Nav2/RViz
  keep using raw `/map`; HGVD source is unchanged.
* `scripts/pointcloud_to_cloud2d.py` — MID360 3D `PointCloud2` → compressed 2D
  `PointCloud2` (`/cloud_2d`): height slice `[0.3, 2.0] m` in `livox_frame`,
  keeps points in range, flattens `z=0`, preserves stamp/frame and intensity.
  `config/cartographer_mid360_full.lua` + `launch/cartographer_mid360_full_launch.py`
  and `config/cartographer_mid360_single.lua` +
  `launch/cartographer_mid360_single_launch.py` set `num_point_clouds=1`,
  `num_laser_scans=0` and remap Cartographer's `points2` to `/cloud_2d`.

Build only this package from the workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select cartographer_bag_tools
source install/setup.bash
```

Four orchestration scripts share this package:

* `scripts/2dslam/mapping_rf2o_2dlidar_bag.sh` — RF2O + ScanTF + slam_toolbox; see
  `docs/cartographer_bag_mapping.md`.
* `scripts/2dslam/mapping_carto_2dlidar_bag.sh` — Cartographer 2D using its official
  `backpack_2d.lua` (native multi-echo + IMU) and `backpack_2d.launch.py`;
  see `docs/cartographer_carto_bag.md`.
* `scripts/2dslam/mapping_carto_2dlidar_sim.sh` — Gazebo simulation with Cartographer 2D,
  optional Nav2/HGVD exploration and RViz; see `docs/cartographer_carto_sim.md`.
* `scripts/2dslam/mapping_carto_mid360_sim.sh` —
  MID360 Gazebo pipeline; Cartographer consumes compressed 2D **PointCloud2**
  `/cloud_2d`, not `/scan` LaserScan; see `docs/cartographer_mid360_cloud2d.md`.
