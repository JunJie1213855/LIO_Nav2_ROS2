# cartographer_bag_tools

Input/config helpers for the RF2O bag, Cartographer bag and Gazebo Cartographer
2D mapping pipelines.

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

Build only this package from the workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select cartographer_bag_tools
source install/setup.bash
```

Three orchestration scripts share this package:

* `scripts/mapping_rf2o_bag.sh` — RF2O + ScanTF + slam_toolbox; see
  `docs/cartographer_bag_mapping.md`.
* `scripts/mapping_carto_bag.sh` — Cartographer 2D using its official
  `backpack_2d.lua` (native multi-echo + IMU) and `backpack_2d.launch.py`;
  see `docs/cartographer_carto_bag.md`.
* `scripts/mapping_carto_sim.sh` — Gazebo simulation with Cartographer 2D,
  optional Nav2/HGVD exploration and RViz; see `docs/cartographer_carto_sim.md`.
