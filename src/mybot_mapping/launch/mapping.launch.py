"""自主建图入口：一条命令起 slam 建图 + 导航 + 打滑保护 + 自主探索。

    ros2 launch mybot_mapping mapping.launch.py

只建图不探索（手动遥控 / RViz 里发点）：

    ros2 launch mybot_mapping mapping.launch.py explore:=false

带控制台网页：

    ros2 launch mybot_mapping mapping.launch.py with_console:=true

注意：探索自带的打滑检测与 /scan 门控默认关掉（slip_enabled:=false、
scan_gate_enabled:=false），统一由 mybot_slip 那条链负责，避免两套检测打架。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    console_share = get_package_share_directory('mybot_console')
    explore_share = get_package_share_directory('mybot_explore')

    rviz = LaunchConfiguration('rviz')
    explore = LaunchConfiguration('explore')
    autostart = LaunchConfiguration('autostart')
    with_console = LaunchConfiguration('with_console')
    slam_params = LaunchConfiguration('slam_params_file')
    with_slip = LaunchConfiguration('with_slip')
    scan_match = LaunchConfiguration('scan_match')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(console_share, 'launch', 'robot.launch.py')),
        launch_arguments={
            # 建图用 slam 当定位源；巡检才用 amcl + 静态图
            'localization': 'slam',
            'slam_params_file': slam_params,
            # 打滑保护必须开：建图时最容易把错位姿写进图
            'with_slip': with_slip,
            'scan_match': scan_match,
            'rviz': rviz,
            # 建图时不起巡检三件套
            'patrol': 'false',
            'console': LaunchConfiguration('with_console'),
        }.items(),
    )

    def _explore(context):
        custom = LaunchConfiguration('explore_params_file').perform(context).strip()
        params_file = custom or os.path.join(explore_share, 'config', 'explore.yaml')
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(explore_share, 'launch', 'explore.launch.py')),
            condition=IfCondition(explore),
            launch_arguments={
                'params_file': params_file,
                'drive': 'true',
                'autostart': autostart,
                # 和 mybot_slip 同跑：关掉探索自带的打滑检测与 /scan 门控
                'slip_enabled': 'false',
                'scan_gate_enabled': 'false',
            }.items(),
        )]

    explore_node = OpaqueFunction(function=_explore)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='true=一起拉起 RViz'),
        DeclareLaunchArgument('explore', default_value='true',
                              description='true=同时起自主探索'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='true=探索立即开始，不用再调 /explore/start'),
        DeclareLaunchArgument('with_console', default_value='false',
                              description='true=保留控制台网页（默认纯命令行）'),
        DeclareLaunchArgument('with_slip', default_value='true',
                              description='true=开打滑保护（建图强烈建议开）'),
        DeclareLaunchArgument('scan_match', default_value='true',
                              description='true=开激光速度估计，喂 EKF 做打滑判据'),
        DeclareLaunchArgument('slam_params_file', default_value='',
                              description='slam_toolbox 参数文件，空=用包内默认'),
        DeclareLaunchArgument('explore_params_file', default_value='',
                              description='探索参数文件，空=用包内默认'),
        robot,
        explore_node,
    ])
