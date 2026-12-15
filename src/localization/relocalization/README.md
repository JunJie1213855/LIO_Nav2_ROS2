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
├── launch/
├── CMakeLists.txt
└── package.xml
```

The third-party libraries are compiled directly through `add_subdirectory`. Prepare local Eigen, TBB, FLANN, LZ4, OpenMP, PCL and MIT-SPARK ROBIN dependencies. ROBIN remains a local CMake dependency. CMake performs dependency discovery and compilation locally.

From the workspace root, build and launch as follows.

```bash
source /opt/ros/humble/setup.bash
./scripts/build.sh --packages-up-to relocalization
source install/setup.bash
ros2 launch relocalization global_kiss_matcher_relocalization_launch.py
```

The simulation entry loads `nav2_planner_bringup/pcd/test.pcd`. RoboSense playback uses `global_kiss_matcher_relocalization_launch_robo.py` and `pcd/robo_map.pcd`. Both entries currently use simulation time. Set the PCD path and sensor frames in the selected launch file before running with your data.

The navigation scripts `scripts/nav2_sim.sh` and `scripts/robo_nav2.sh` start this package. Runtime executable is `global_relocalization_node`.

small_gicp headers originate from [koide3/small_gicp at a8f2a42](https://github.com/koide3/small_gicp/tree/a8f2a42d4e022d5afd0b815ee2e2acb7dd479519). Their original MIT license is in `third_party/small_gicp/LICENSE`. KISS-Matcher's license is in `third_party/kiss-matcher/LICENSE`.
