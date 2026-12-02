"""巡检入口：一条命令起 amcl 定位 + 导航 + 打滑保护 + 巡检三件套 + 视觉 + 控制台。

    ros2 launch mybot_patrol patrol.launch.py

换地图：

    ros2 launch mybot_patrol patrol.launch.py map_yaml_file:=$HOME/maps/maps.yaml

不要控制台（纯命令行）：

    ros2 launch mybot_patrol patrol.launch.py console:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    console_share = get_package_share_directory('mybot_console')

    map_yaml = LaunchConfiguration('map_yaml_file')
    rviz = LaunchConfiguration('rviz')
    console = LaunchConfiguration('console')
    with_slip = LaunchConfiguration('with_slip')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_yaml_file',
            default_value=os.path.join(os.path.expanduser('~'), 'maps', 'maps.yaml'),
            description='已存好的地图 yaml（pgm 在同一个目录）'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true=一起拉起 RViz'),
        DeclareLaunchArgument('console', default_value='true',
                              description='true=起控制台网页（默认开）'),
        DeclareLaunchArgument('with_slip', default_value='true',
                              description='true=开打滑检测与恢复（巡检默认开）'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(console_share, 'launch', 'robot.launch.py')),
            launch_arguments={
                'map_yaml_file': map_yaml,
                # 巡检用事先建好的图 + amcl，不再实时建图
                'localization': 'amcl',
                'nav': 'true',
                'patrol': 'true',
                'rviz': rviz,
                'console': console,
                'with_slip': with_slip,
                'scan_match': 'true',
            }.items(),
        ),
    ])
