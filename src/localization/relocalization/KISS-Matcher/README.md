# KISS-Matcher

This workspace integrates the C++ registration library from
[MIT-SPARK/KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) and its ROS 2 package.

- `cpp/kiss_matcher` builds and exports `kiss_matcher::kiss_matcher_core`.
- `ros` provides the `kiss_matcher_ros` nodes, launch files, configuration and RViz resources.
- `../global_relocalization_kiss_matcher` uses the same C++ library for global relocalization.

See the [environment setup](../../../../Environment_Setup_EN.md#42-relocalization-dependencies)
for local dependencies. From the workspace root, build the ROS package and C++ library with
`colcon build --packages-up-to kiss_matcher_ros`.
