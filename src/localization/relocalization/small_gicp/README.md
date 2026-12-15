# small_gicp

The C++ headers in `cpp` are from
[koide3/small_gicp at a8f2a42](https://github.com/koide3/small_gicp/tree/a8f2a42d4e022d5afd0b815ee2e2acb7dd479519).
The package exports `small_gicp::small_gicp` with the C++ headers used by the
relocalization nodes and their transitive includes. The original license is in
[cpp/LICENSE](cpp/LICENSE).

The `ros` directory contains the existing ROS 2 packages and launch files.
KISS-Matcher also links to this C++ target for local GICP. Colcon builds the
library before its ROS consumers.
