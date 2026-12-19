# Gazebo world runtime dependencies

This directory is the model search root for map_scene_1.world through map_scene_4.world.
It contains only referenced model metadata, SDF files, meshes, material scripts,
shaders and textures, plus source/license records in SOURCES.json and LICENSE.*.
Gazebo's built-in media/materials/scripts/gazebo.material remains a system resource.

Set GAZEBO_MODEL_PATH to this directory when loading the worlds outside get_urdf.
The package launch already selects the adjacent worlds/deps or installed worlds/deps.
Do not point GAZEBO_MODEL_PATH at an individual model's directory.
