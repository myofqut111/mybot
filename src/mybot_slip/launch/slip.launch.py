"""打滑检测节点启动。

只判不动：ros2 launch fishbot_slip slip.launch.py
带恢复：  ros2 launch fishbot_slip slip.launch.py recovery:=true
干跑：    ros2 launch fishbot_slip slip.launch.py recovery:=true executor_dry_run:=true
          （执行器只打日志不发 /cmd_vel，用来先看动作序列对不对）
带仲裁：  ros2 launch fishbot_slip slip.launch.py recovery:=true with_mux:=true
          导航改发 /cmd_vel_nav，恢复动作发 /cmd_vel_slip，
          cmd_mux 按优先级并成 /cmd_vel（恢复刚发过的 0.5 秒内只听恢复的）
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bool(text):
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')


def _nodes(context):
    recovery = _bool(LaunchConfiguration('recovery').perform(context))
    dry = _bool(LaunchConfiguration('executor_dry_run').perform(context))
    mux = _bool(LaunchConfiguration('with_mux').perform(context))
    alternate = _bool(LaunchConfiguration('alternate_after_fail').perform(context))
    scan = LaunchConfiguration('scan_topic').perform(context)
    cmd = LaunchConfiguration('cmd_topic').perform(context)
    nav_in = LaunchConfiguration('nav_topic').perform(context)
    pause_map = _bool(LaunchConfiguration('pause_slam_on_slip').perform(context))
    map_gate = _bool(LaunchConfiguration('map_gate').perform(context))
    map_scan = LaunchConfiguration('map_scan_topic').perform(context)
    laser_gate = _bool(LaunchConfiguration('map_gate_use_laser').perform(context))
    gate_delay = float(LaunchConfiguration('gate_delay_s').perform(context))
    guard_tf = _bool(LaunchConfiguration('odom_guard_publish_tf').perform(context))

    # 开了仲裁：执行器不能直接发 /cmd_vel，改发 /cmd_vel_slip 交给仲裁节点
    executor_cmd = '/cmd_vel_slip' if mux else cmd

    nodes = [
        Node(
            package='fishbot_slip',
            executable='slip_node',
            name='slip_node',
            output='both',
            parameters=[{
                'scan_topic': scan,
                'recovery_enabled': recovery,
                'alternate_after_fail': alternate,
                'pause_slam_on_slip': pause_map,
                # 判据要看的"指令"话题：默认 /cmd_vel；没有仲裁（with_mux:=false）
                # 而导航又是发到 /cmd_vel_nav 时，必须一起传进来，否则指令覆盖率恒 0
                'cmd_topic': cmd,
                # 《补充说明》§3：建图门控（/scan → /scan_safe）
                'map_gate': map_gate,
                'map_scan_topic': map_scan,
                # 方案 §6：只靠激光与轮速的一致性决定要不要暂停写图
                'map_gate_use_laser': laser_gate,
                # 延迟门控：扫描先压 gate_delay_s 再交 slam，等窗口判决出来
                'gate_delay_s': gate_delay,
                # 由守门节点接管 odom→base_link（开启时 EKF 的 publish_tf 必须关）
                'odom_guard_publish_tf': guard_tf,
            }],
        ),
        Node(
            package='fishbot_slip',
            executable='slip_executor',
            name='slip_executor',
            output='both',
            parameters=[{
                'cmd_topic': executor_cmd,
                'dry_run': dry,
            }],
        ),
    ]
    if mux:
        nodes.append(Node(
            package='fishbot_slip',
            executable='cmd_mux',
            name='cmd_mux',
            output='both',
            parameters=[{
                'nav_topic': nav_in,
                'slip_topic': '/cmd_vel_slip',
                'out_topic': cmd,
            }],
        ))
    return nodes


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'recovery', default_value='false',
            description='是否让 slip_executor 自己动起来（默认只判不动）'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan_filtered',
            description='用哪一路激光（没有 scan_gate 时传 /scan）'),
        DeclareLaunchArgument(
            'cmd_topic', default_value='/cmd_vel',
            description='最终速度发到哪里'),
        DeclareLaunchArgument(
            'nav_topic', default_value='/cmd_vel_nav',
            description='开了仲裁后，导航/手动控制改发这个'),
        DeclareLaunchArgument(
            'executor_dry_run', default_value='false',
            description='执行器不发速度，只打日志'),
        DeclareLaunchArgument(
            'with_mux', default_value='false',
            description='是否起速度仲裁（恢复优先）'),
        DeclareLaunchArgument(
            'alternate_after_fail', default_value='true',
            description='恢复失败后是否换姿势（后退↔转向）'),
        DeclareLaunchArgument(
            'pause_slam_on_slip', default_value='false',
            description='打滑期间暂停 slam_toolbox（免得错位姿写进地图）；'
                        'amcl 模式下自动忽略'),
        DeclareLaunchArgument(
            'map_gate', default_value='true',
            description='《补充说明》§3：S1/S3/S4 期间停止把激光转发给建图'),
        DeclareLaunchArgument(
            'map_scan_topic', default_value='/scan_safe',
            description='建图门控的输出话题；slam 侧用 slam_scan_topic 指过来'),
        DeclareLaunchArgument(
            'gate_delay_s', default_value='0.6',
            description='延迟门控：扫描先缓冲这么久再交 slam（0=关，恢复旧行为）'),
        DeclareLaunchArgument(
            'map_gate_use_laser', default_value='true',
            description='方案 §6：轮速与激光速度矛盾（或激光不可用）时也暂停写图；'
                        '排查时可关掉，只保留打滑门控'),
        DeclareLaunchArgument(
            'odom_guard_publish_tf', default_value='false',
            description='由协方差守门节点广播 odom→base_link（冻结时位姿不动）；'
                        '开启时必须同时给 EKF 传 publish_tf:=false，否则两个广播者打架'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_nodes)])
