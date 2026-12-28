import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_description = get_package_share_directory('robot_description')
    pkg_base = get_package_share_directory('robot_base')
    pkg_navigation = get_package_share_directory('robot_navigation')
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')

    default_slam_params = os.path.join(
        pkg_navigation, 'config', 'slam_toolbox_params.yaml'
    )
    default_rviz_config = os.path.join(
        pkg_navigation, 'rviz', 'slam.rviz'
    )

    lidar_type = LaunchConfiguration('lidar_type')
    lds01_port = LaunchConfiguration('lds01_port')
    c1m1_port = LaunchConfiguration('c1m1_port')
    c1m1_baudrate = LaunchConfiguration('c1m1_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    scan_mode = LaunchConfiguration('scan_mode')
    base_mode = LaunchConfiguration('base_mode')
    opencr_port = LaunchConfiguration('opencr_port')
    can_interface = LaunchConfiguration('can_interface')
    stm32_port = LaunchConfiguration('stm32_port')
    use_twist_mux = LaunchConfiguration('use_twist_mux')
    enable_remote = LaunchConfiguration('enable_remote')
    remote_udp_port = LaunchConfiguration('remote_udp_port')
    remote_tcp_port = LaunchConfiguration('remote_tcp_port')
    slam = LaunchConfiguration('slam')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_joint_state_publisher = LaunchConfiguration('use_joint_state_publisher')
    slam_params_file = LaunchConfiguration('slam_params_file')
    rviz_config = LaunchConfiguration('rviz_config')

    resolved_jsp = PythonExpression([
        "'true' if '", use_joint_state_publisher, "' == 'true' else (",
        "'false' if '", use_joint_state_publisher, "' == 'false' else ",
        "('false' if '", base_mode, "' in ('opencr', 'stm32', 'stm32_serial') else 'true'))"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_type',
            default_value='lds01',
            description='LiDAR type: lds01 (current) | c1m1_r2 (future SLAMTEC C1M1-R2)',
        ),
        DeclareLaunchArgument(
            'lds01_port',
            default_value='/dev/lds01',
            description='Serial port for LDS-01',
        ),
        DeclareLaunchArgument(
            'c1m1_port',
            default_value='/dev/rplidar',
            description='Serial port for SLAMTEC RPLIDAR C1M1-R2',
        ),
        DeclareLaunchArgument(
            'c1m1_baudrate',
            default_value='460800',
            description='Baudrate for SLAMTEC RPLIDAR C1M1-R2',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='laser',
            description='Unified TF frame_id for /scan',
        ),
        DeclareLaunchArgument(
            'scan_mode',
            default_value='',
            description='Optional sllidar_ros2 scan mode',
        ),
        DeclareLaunchArgument(
            'base_mode',
            default_value='opencr',
            description='Base MCU/odom mode: opencr (current) | stm32 (SocketCAN) | stm32_serial | rf2o | dummy | none',
        ),
        DeclareLaunchArgument(
            'opencr_port',
            default_value='/dev/opencr',
            description='Serial port for ROBOTIS OpenCR',
        ),
        DeclareLaunchArgument(
            'can_interface',
            default_value='can0',
            description='Linux SocketCAN interface for STM32H767ZI (e.g. can0 or vcan0)',
        ),
        DeclareLaunchArgument(
            'stm32_port',
            default_value='/dev/stm32',
            description='Serial port for optional stm32_serial fallback mode',
        ),
        DeclareLaunchArgument(
            'use_twist_mux',
            default_value='true',
            description='Enable twist_mux priority arbiter (/cmd_vel_remote > /cmd_vel_teleop > /cmd_vel_nav -> /cmd_vel)',
        ),
        DeclareLaunchArgument(
            'enable_remote',
            default_value='true',
            description='Enable Wi-Fi UDP/TCP wireless command bridge',
        ),
        DeclareLaunchArgument(
            'remote_udp_port',
            default_value='9000',
            description='UDP port for wireless controller commands',
        ),
        DeclareLaunchArgument(
            'remote_tcp_port',
            default_value='9001',
            description='TCP port for wireless controller commands',
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='false',
            description='Launch slam_toolbox online_async_launch if true',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz2 with pre-configured slam.rviz if true',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'use_joint_state_publisher',
            default_value='auto',
            description='auto | true | false (auto disables JSP for opencr/stm32 which publish /joint_states)',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Path to slam_toolbox parameter YAML file',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='Path to RViz2 configuration file',
        ),

        # 1. Robot URDF/TF (base_footprint -> base_link -> laser, wheel_*, imu_link)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_description, 'launch', 'description.launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'use_joint_state_publisher': resolved_jsp,
            }.items(),
        ),

        # 2. Modular LiDAR Driver (lds01 | c1m1_r2)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_navigation, 'launch', 'lidar.launch.py')
            ),
            launch_arguments={
                'lidar_type': lidar_type,
                'lds01_port': lds01_port,
                'c1m1_port': c1m1_port,
                'c1m1_baudrate': c1m1_baudrate,
                'frame_id': frame_id,
                'scan_mode': scan_mode,
                'use_sim_time': use_sim_time,
            }.items(),
        ),

        # 3. Modular Base Driver + Wireless Bridge + twist_mux
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_base, 'launch', 'base.launch.py')
            ),
            launch_arguments={
                'base_mode': base_mode,
                'opencr_port': opencr_port,
                'can_interface': can_interface,
                'stm32_port': stm32_port,
                'use_twist_mux': use_twist_mux,
                'enable_remote': enable_remote,
                'remote_udp_port': remote_udp_port,
                'remote_tcp_port': remote_tcp_port,
                'use_sim_time': use_sim_time,
            }.items(),
        ),

        # 4. Optional SLAM Toolbox (online async mapping)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_slam_toolbox, 'launch', 'online_async_launch.py')
            ),
            condition=IfCondition(slam),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_params_file,
            }.items(),
        ),

        # 5. Optional RViz2 (pre-configured /map + /scan + TF + RobotModel)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(rviz),
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
