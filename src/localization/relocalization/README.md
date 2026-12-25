# relocalization

KISS-Matcher performs global initialization, small_gicp VGICP refines the result, and small_gicp GICP tracks against the prior map. Consecutive tracking failures trigger global recovery. The node consumes `/registered_scan` in `odom`, accepts `/initialpose`, and publishes `map -> odom`.

```text
relocalization/
├── third_party/
│   ├── kiss-matcher/     # C++ registration core and original license
│   └── small_gicp/       # C++ headers and original license
├── include/relocalization/
├── src/
│   ├── registration.cc
│   └── global_relocalization_node.cc
├── config/
├── launch/
├── CMakeLists.txt
└── package.xml
```

The third-party libraries are compiled directly through `add_subdirectory`. Prepare local Eigen, TBB, FLANN, LZ4, OpenMP, PCL and MIT-SPARK ROBIN dependencies. ROBIN remains a local CMake dependency. CMake performs dependency discovery and compilation locally.

From the workspace root, build and launch as follows.

```bash
source /opt/ros/humble/setup.bash
./scripts/build/build.sh --packages-up-to relocalization
source install/setup.bash
ros2 launch relocalization global_kiss_matcher_relocalization_launch.py
```

The simulation entry loads `nav2_planner_bringup/pcd/test.pcd`. RoboSense playback uses `global_kiss_matcher_relocalization_launch_robo.py` and `pcd/robo_map.pcd`. Both entries currently use simulation time. Edit the PCD path, sensor frames and thresholds in the YAML profile under config before running with your data.

The navigation scripts `scripts/2dslam/nav2_mid360_sim.sh` and `scripts/roboairy/robo_nav2_airy_bag.sh` start this package. Runtime executable is `global_relocalization_node`.

small_gicp headers originate from [koide3/small_gicp at a8f2a42](https://github.com/koide3/small_gicp/tree/a8f2a42d4e022d5afd0b815ee2e2acb7dd479519). Their original MIT license is in `third_party/small_gicp/LICENSE`. KISS-Matcher's license is in `third_party/kiss-matcher/LICENSE`.


## Configuration

The simulation entry loads `config/relocalization.yaml`. RoboSense playback loads
`config/relocalization_robo.yaml`. Both launch files accept an absolute `params_file`.

```bash
ros2 launch relocalization global_kiss_matcher_relocalization_launch.py params_file:=/absolute/path/to/relocalization.yaml
```

Parameters are read when the node starts. Restart it after changing the configuration.

| Parameter group | Controls |
| --- | --- |
| `kiss_matcher` | Voxel size, feature radii, ROBIN mode, QUATRO, correspondence limit, final inlier count and ratio |
| `small_gicp.refinement` | GICP/VGICP choice, iterations, correspondence distance, inlier count and ratio, convergence and error thresholds |
| `small_gicp.tracking` | GICP/VGICP choice, tracking acceptance thresholds, iterations and convergence tolerances |
| Top-level parameters | Map and frames, initialization, recovery conditions and timer periods |

All inlier ratios use the range 0 to 1. KISS's ratio divides final translation
inliers by post-ROBIN correspondence count. Refinement and tracking divide matched
source points by downsampled source point count. Refinement requires a ratio strictly
greater than the threshold. Tracking uses greater than or equal.

`max_correspondence_distance` is measured in meters. `max_mean_error` is the
small_gicp Mahalanobis objective divided by the inlier count, and is distinct from
Euclidean distance or RMSE. A value of -1 disables this error gate. Zero minimum
inliers or ratio disables the corresponding additional gate.

The default refinement is VGICP, tracking is GICP, and KISS uses max_core ROBIN
with full 3D rotation. Refinement keeps overlap-based acceptance by default
(`require_convergence: false`). Its configured iteration limit now takes effect.
Tracking always requires convergence. Set thresholds using results from the
target scene.

Existing `loop.*`, `num_threads`, `num_neighbors`, `max_dist_sq`,
`global_leaf_size`, `registered_leaf_size` and `voxel_resolution` parameters remain
fallback values for old parameter files. The grouped parameters take precedence
when supplied.
