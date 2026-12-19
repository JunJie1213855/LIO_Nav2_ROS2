from glob import glob
from setuptools import find_packages, setup

setup(
    name='dddmr_global_python', version='0.1.0',
    packages=['dddmr_global_python'] + find_packages(where='dddmr_py', include=['dddmr_py*']),
    package_dir={'dddmr_py': 'dddmr_py/dddmr_py'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/dddmr_global_python']),
        ('share/dddmr_global_python', ['package.xml', 'ROS2_README.md']),
        ('share/dddmr_global_python/launch', glob('launch/*.launch.py')),
        ('share/dddmr_global_python/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'numpy>=1.21', 'scipy>=1.7'],
    zip_safe=True,
    maintainer='ros', maintainer_email='ros@example.com',
    description='DDDMR ROS2 global planner bridge', license='Apache-2.0',
    entry_points={'console_scripts': ['planner_node = dddmr_global_python.node:main']},
)
