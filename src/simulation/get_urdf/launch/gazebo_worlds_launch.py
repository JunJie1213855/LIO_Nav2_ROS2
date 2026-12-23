"""Load an external gazebo_worlds collection with get_urdf's robot launcher."""

import hashlib
import os
from pathlib import Path, PureWindowsPath
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
    OpaqueFunction, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _path(value):
    # WSL accepts both /mnt/d/... and a quoted D:\... directory argument.
    windows = PureWindowsPath(value)
    if len(windows.drive) == 2 and windows.drive[1] == ':':
        return Path('/mnt') / windows.drive[0].lower() / Path(*windows.parts[1:])
    return Path(value).expanduser()


def _existing_paths(paths):
    return list(dict.fromkeys(str(p) for p in paths if p.is_dir()))


def _prepare_world(tree, source, environment):
    # 部分数据集（warehouse）重复使用 include/name，Gazebo 会丢掉后一个模型。
    # 仅在运行副本中给重复的世界级实体加后缀，保留原始数据集。
    renamed = []
    for world in tree.findall('world'):
        entities = []
        for child in world:
            if child.tag == 'include':
                name = child.find('name')
                if name is not None and name.text:
                    entities.append((child, name.text, name))
            elif child.tag in ('model', 'actor', 'light') and child.get('name'):
                entities.append((child, child.get('name'), None))
        reserved = {name for _, name, _ in entities}
        seen = set()
        for child, name, element in entities:
            if name in seen:
                suffix = 2
                while f'{name}__{suffix}' in reserved:
                    suffix += 1
                replacement = f'{name}__{suffix}'
                reserved.add(replacement)
                if element is None:
                    child.set('name', replacement)
                else:
                    element.text = replacement
                renamed.append(f'{name} -> {replacement}')
            seen.add(name)
    if not renamed:
        return source, renamed
    data = ET.tostring(tree.getroot(), encoding='utf-8', xml_declaration=True)
    digest = hashlib.sha256(str(source).encode() + data).hexdigest()[:16]
    cache = Path(environment.get('ROS_HOME', str(Path.home() / '.ros')))
    cache = cache / 'gazebo_worlds' / digest
    cache.mkdir(parents=True, exist_ok=True)
    target = cache / source.name
    target.write_bytes(data)
    return target, renamed


def launch_setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    dataset = _path(value('dataset_dir')).resolve()
    worlds = dataset / 'worlds'
    models = dataset / 'models'
    if not worlds.is_dir() or not models.is_dir():
        raise RuntimeError(
            f'gazebo_worlds directory must contain worlds/ and models/: {dataset}')

    available = sorted(p.name for p in worlds.glob('*.world'))
    if value('list_worlds').lower() == 'true':
        return [LogInfo(msg='Available worlds:\n' + '\n'.join(available))]

    selected = _path(value('world'))
    if not selected.suffix:
        selected = selected.with_suffix('.world')
    world = (selected if selected.is_absolute() else worlds / selected).resolve()
    if not world.is_file():
        raise RuntimeError(
            f'World not found: {world}. Use list_worlds:=true to list the collection.')

    pkg = Path(get_package_share_directory('get_urdf'))
    extra = value('extra_model_path')
    model_paths = [models]
    model_paths.extend(_path(p) for p in extra.split(os.pathsep) if p)
    model_paths.extend(Path(p) for p in context.environment.get(
        'GAZEBO_MODEL_PATH', '').split(os.pathsep) if p)
    # The collection reuses standard Gazebo models (sun, house_2, fast_food, ...).
    # This machine keeps the standard model repository in a nested directory.
    model_paths.extend([
        Path.home() / '.gazebo/models/gazebo_models',
        Path.home() / '.gazebo/models',
        Path('/usr/share/gazebo-11/models'),
        pkg / 'worlds/deps',
    ])
    model_paths = _existing_paths(model_paths)

    # Report missing dependencies before Gazebo waits on its online model server.
    tree = ET.parse(world)
    referenced = {
        uri.text.strip()[len('model://'):].split('/')[0]
        for uri in tree.iter('uri')
        if uri.text and uri.text.strip().startswith('model://')
    }
    missing = sorted(name for name in referenced
                     if not any((Path(base) / name).is_dir() for base in model_paths))
    if missing:
        raise RuntimeError(
            f'{world.name} requires missing models: {", ".join(missing)}. '
            'Add their parent directory with extra_model_path:=/path/to/models.')

    resource_paths = [dataset, worlds, models]
    resource_paths.extend(Path(p) for p in context.environment.get(
        'GAZEBO_RESOURCE_PATH', '').split(os.pathsep) if p)
    resource_paths.extend([Path('/usr/share/gazebo-11'), Path('/usr/share/gazebo')])

    runtime_world, renamed = _prepare_world(tree, world, context.environment)

    arguments = {name: value(name) for name in (
        'robot', 'spawn_x', 'spawn_y', 'spawn_z', 'spawn_yaw', 'gui', 'rviz',
        'lidar_horizontal_samples', 'lidar_vertical_samples',
    )}
    arguments['world_path'] = str(runtime_world)
    return [GroupAction(actions=[
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.pathsep.join(model_paths)),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH',
                               os.pathsep.join(_existing_paths(resource_paths))),
        LogInfo(msg=f'gazebo_worlds: {world}'),
        *([LogInfo(msg='Renamed duplicate world entities in runtime copy: '
                       + '; '.join(renamed))] if renamed else []),
        LogInfo(msg=f'Robot: {arguments["robot"]}; '
                    f'spawn=({arguments["spawn_x"]}, {arguments["spawn_y"]}, '
                    f'{arguments["spawn_z"]})'),
        # ================ Gazebo 世界、小车模型与雷达传感器 ================
        # get_urdf_launch.py 创建 Gazebo、robot_state_publisher、spawn_entity。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pkg / 'launch/get_urdf_launch.py')),
            launch_arguments=arguments.items()),
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'dataset_dir', default_value='/mnt/d/dataset/SLAM/gazebo_worlds',
            description='Collection root containing models/ and worlds/'),
        DeclareLaunchArgument(
            'world', default_value='house',
            description='World name, e.g. house / warehouse / office_small, or full path'),
        DeclareLaunchArgument(
            'list_worlds', default_value='false', choices=['true', 'false'],
            description='List available worlds and exit without starting Gazebo'),
        DeclareLaunchArgument(
            'extra_model_path', default_value='',
            description='Additional Linux model search roots, separated by colon'),
        DeclareLaunchArgument(
            'robot', default_value='diff_robot_2d_laser_odom',
            description='Robot from get_urdf/model/<robot>.urdf'),
        DeclareLaunchArgument('spawn_x', default_value='0.0', description='Spawn X (m)'),
        DeclareLaunchArgument('spawn_y', default_value='0.0', description='Spawn Y (m)'),
        DeclareLaunchArgument(
            'spawn_z', default_value='0.10',
            description='Spawn Z (m); adjust for worlds with raised floors or terrain'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='Yaw (rad)'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_horizontal_samples', default_value='0'),
        DeclareLaunchArgument('lidar_vertical_samples', default_value='0'),
        OpaqueFunction(function=launch_setup),
    ])
