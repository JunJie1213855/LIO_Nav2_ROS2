# global_relocalization

早期的全局重定位节点，现已被 `global_relocalization_kiss_matcher` 取代。

## 特点

- 通过 CMake 查找工作空间内置的 `small_gicp`，编译和链接重定位节点
- 功能上与 `global_relocalization_kiss_matcher` 类似，但不集成 KISS-Matcher

## 当前状态

保留用于参考和测试用途。推荐使用 `global_relocalization_kiss_matcher` 作为重定位方案。
