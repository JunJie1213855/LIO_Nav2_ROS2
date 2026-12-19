# DDDMR dependency provenance

Source: https://github.com/dfl-rlab/dddmr_navigation
Commit: d33550f211409199b2fe1c2da3a00acc15ed55da
Imported directories: src/dddmr_sys_core and src/dddmr_perception_3d.
Local changes: complete ROS 2 package dependency declarations and add explicit
.launch.xml entry points. Existing license notices are preserved.

Four-package consolidation: perception now lives in perception/; GetPlan is owned by this package.
Core state/action code is embedded in dddmr_local_planner; GetKeyFrameCloud is owned by dddmr_explorer.
