import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command, PathJoinSubstitution
from launch.substitutions import PythonExpression


def generate_launch_description():
    """
    一键建图：URDF/TF + EKF + slam_toolbox + RViz，一条命令拉起。
    不在本 launch 内的（需自行先开好）：
      1. micro-ROS Agent（ESP32 接入，发 /odom /imu）
      2. 雷达 docker（菜单选 1 驱动雷达，发 /scan，--network host）
    键盘遥控 teleop_twist_keyboard 因要独占键盘输入，另开一个终端跑。
    """
    nav_share = get_package_share_directory('mybot_navigation')
    slam_share = get_package_share_directory('slam_toolbox')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    # 1) robot_state_publisher：读 URDF，发 base_link -> laser_frame 的 /tf_static
    urdf_file = PathJoinSubstitution(
        [FindPackageShare('mybot_description'), 'urdf', 'mybot.urdf'])
    robot_description = ParameterValue(
        Command(['cat ', urdf_file]), value_type=str)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='both')

    # 2) EKF：融合 /odom + /imu，发 /odometry/filtered 和 odom -> base_link TF
    #    `ekf_odom_topic` 默认 /odom（保持旧行为）；用 with_slip 那套时传
    #    /odom_guarded，才能让协方差降权与冻结生效——原来这里直连 /odom，
    #    整个防护是空转的。
    ekf_odom_topic = LaunchConfiguration('ekf_odom_topic')
    # TF 归属：接 slip 的协方差守门时，odom→base_link 由守门节点发，
    # 这里必须传 ekf_publish_tf:=false，否则两个广播者打架。
    ekf_publish_tf = LaunchConfiguration('ekf_publish_tf')
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='both',
        parameters=[os.path.join(nav_share, 'config', 'ekf.yaml'),
                    {'odom0': ekf_odom_topic,
                     'publish_tf': ParameterValue(ekf_publish_tf,
                                                  value_type=bool)}])

    # 3) slam_toolbox 在线异步建图：发 map -> odom TF 和 /map
    #    自定义配置钉死 base_frame=base_link，并加强回环/更信激光。
    #    scan 话题按"有没有 slip 门控"选配置：传 slam_scan_topic:=/scan_safe 时
    #    用 safe 版（scan_topic: /scan_safe），否则沿用 filtered 版。这样单起
    #    mapping_full + slip 也能吃到门控（含 0.6 s 延迟门控）。
    _cfg_dir = os.path.join(nav_share, 'config')
    _slam_share_launch = PythonLaunchDescriptionSource(
        os.path.join(slam_share, 'launch', 'online_async_launch.py'))
    _safe = PythonExpression([
        "'", LaunchConfiguration('slam_scan_topic'), "' == '/scan_safe'"])
    slam_node_safe = IncludeLaunchDescription(
        _slam_share_launch,
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': os.path.join(
                _cfg_dir, 'mapper_params_online_async_safe.yaml'),
        }.items(),
        condition=IfCondition(_safe))
    slam_node = IncludeLaunchDescription(
        _slam_share_launch,
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': os.path.join(
                _cfg_dir, 'mapper_params_online_async.yaml'),
        }.items(),
        condition=IfCondition(PythonExpression(["not (", _safe, ")"])))

    # 4) RViz 使用低负载配置；Jetson 上默认不启动。
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(rviz),
        output='both')

    # 启动顺序：先 TF/EKF，SLAM/RViz 随后；SLAM 头几秒若提示等 TF 属正常，
    # 等 Agent 连上、EKF 收到 /odom 后即恢复。
    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Start RViz; keep false on Jetson and run RViz on a PC'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(
                nav_share, 'config', 'rviz_jetson.rviz')),
        DeclareLaunchArgument(
            'ekf_odom_topic', default_value='/odom',
            description='EKF 的 odom0 输入；接 slip 守卫时传 /odom_guarded'),
        DeclareLaunchArgument(
            'ekf_publish_tf', default_value='true',
            description='EKF 自己发 odom→base_link；交给 slip 守门节点发时必须传 false'),
        DeclareLaunchArgument(
            'slam_scan_topic', default_value='/scan_filtered',
            description='slam 订阅的扫描；接 slip 建图门控时传 /scan_safe'),
        robot_state_publisher,
        ekf_node,
        slam_node,
        slam_node_safe,
        rviz_node,
    ])
