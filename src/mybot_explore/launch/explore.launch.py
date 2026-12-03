"""自主探索启动文件。

看图（默认）：
    ros2 launch mybot_explore explore.launch.py
开车：
    ros2 launch mybot_explore explore.launch.py drive:=true
真正开跑：
    ros2 service call /explore/start std_srvs/srv/Trigger
（想一起就自动跑，加 autostart:=true）

RViz 里加 MarkerArray，话题 /explore/frontiers，就能看到红点。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('mybot_explore')
    default_params = os.path.join(share, 'config', 'explore.yaml')

    params = LaunchConfiguration('params_file')
    drive = LaunchConfiguration('drive')
    autostart = LaunchConfiguration('autostart')
    slip_enabled = LaunchConfiguration('slip_enabled')
    scan_gate_enabled = LaunchConfiguration('scan_gate_enabled')

    node = Node(
        package='mybot_explore',
        executable='explore_node',
        name='explore_node',
        output='both',
        parameters=[params, {
            'drive': drive,
            'autostart': autostart,
            # 和 mybot_slip 一起跑时必须关掉探索自带的打滑/门控，
            # 否则两套检测、两套 /scan 门控互相打架
            'slip_enabled': slip_enabled,
            'scan_gate_enabled': scan_gate_enabled,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='参数文件（默认包里的 explore.yaml）'),
        DeclareLaunchArgument('drive', default_value='false',
                              description='true=真的发 NavigateToPose 让车走'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='true=一起就自动开始，不用调服务'),
        DeclareLaunchArgument('slip_enabled', default_value='false',
                              description='探索自带的打滑检测；和 mybot_slip 同跑时传 false'),
        DeclareLaunchArgument('scan_gate_enabled', default_value='false',
                              description='探索自带的 /scan 门控；用 mybot_slip 的 /scan_safe 时传 false'),
        node,
    ])
