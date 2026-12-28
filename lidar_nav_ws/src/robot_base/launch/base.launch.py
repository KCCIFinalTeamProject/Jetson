import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_base = get_package_share_directory('robot_base')
    default_opencr_params = os.path.join(pkg_base, 'config', 'opencr_params.yaml')
    default_stm32_can_params = os.path.join(pkg_base, 'config', 'stm32_can_params.yaml')
    default_stm32_params = os.path.join(pkg_base, 'config', 'stm32_params.yaml')
    default_twist_mux_config = os.path.join(pkg_base, 'config', 'twist_mux.yaml')
    default_remote_params = os.path.join(pkg_base, 'config', 'remote_cmd_params.yaml')

    base_mode = LaunchConfiguration('base_mode')
    opencr_port = LaunchConfiguration('opencr_port')
    opencr_params_file = LaunchConfiguration('opencr_params_file')
    can_interface = LaunchConfiguration('can_interface')
    stm32_can_params_file = LaunchConfiguration('stm32_can_params_file')
    stm32_port = LaunchConfiguration('stm32_port')
    stm32_params_file = LaunchConfiguration('stm32_params_file')
    use_twist_mux = LaunchConfiguration('use_twist_mux')
    twist_mux_config = LaunchConfiguration('twist_mux_config')
    enable_remote = LaunchConfiguration('enable_remote')
    remote_params_file = LaunchConfiguration('remote_params_file')
    remote_udp_port = LaunchConfiguration('remote_udp_port')
    remote_tcp_port = LaunchConfiguration('remote_tcp_port')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'base_mode',
            default_value='opencr',
            description='Base MCU/odom mode: opencr (current) | stm32 (SocketCAN) | stm32_serial | rf2o | dummy | none',
        ),
        DeclareLaunchArgument(
            'opencr_port',
            default_value='/dev/opencr',
            description='Serial port for ROBOTIS OpenCR board',
        ),
        DeclareLaunchArgument(
            'opencr_params_file',
            default_value=default_opencr_params,
            description='Parameter YAML file for turtlebot3_node (OpenCR)',
        ),
        DeclareLaunchArgument(
            'can_interface',
            default_value='can0',
            description='Linux SocketCAN interface for STM32H767ZI (e.g. can0 or vcan0)',
        ),
        DeclareLaunchArgument(
            'stm32_can_params_file',
            default_value=default_stm32_can_params,
            description='Parameter YAML file for stm32_can_node',
        ),
        DeclareLaunchArgument(
            'stm32_port',
            default_value='/dev/stm32',
            description='Serial port for optional stm32_serial fallback mode',
        ),
        DeclareLaunchArgument(
            'stm32_params_file',
            default_value=default_stm32_params,
            description='Parameter YAML file for stm32_base_node (serial fallback)',
        ),
        DeclareLaunchArgument(
            'use_twist_mux',
            default_value='true',
            description='Enable twist_mux priority arbiter (/cmd_vel_remote > /cmd_vel_teleop > /cmd_vel_nav -> /cmd_vel)',
        ),
        DeclareLaunchArgument(
            'twist_mux_config',
            default_value=default_twist_mux_config,
            description='Parameter YAML file for twist_mux',
        ),
        DeclareLaunchArgument(
            'enable_remote',
            default_value='true',
            description='Launch Wi-Fi UDP/TCP remote command bridge (remote_cmd_bridge)',
        ),
        DeclareLaunchArgument(
            'remote_params_file',
            default_value=default_remote_params,
            description='Parameter YAML file for remote_cmd_bridge',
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
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),

        # ---------------------------------------------------------------------
        # 0. Velocity command mux (remote > teleop > navigation, /e_stop lock)
        # ---------------------------------------------------------------------
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            condition=IfCondition(use_twist_mux),
            remappings=[('/cmd_vel_out', '/cmd_vel')],
            parameters=[
                twist_mux_config,
                {'use_sim_time': use_sim_time},
            ],
        ),

        # ---------------------------------------------------------------------
        # 0b. Wireless controller bridge (Wi-Fi UDP / TCP -> /cmd_vel_remote)
        # ---------------------------------------------------------------------
        Node(
            package='robot_base',
            executable='remote_cmd_bridge',
            name='remote_cmd_bridge',
            output='screen',
            condition=IfCondition(enable_remote),
            parameters=[
                remote_params_file,
                {
                    'udp_port': remote_udp_port,
                    'tcp_port': remote_tcp_port,
                    'use_sim_time': use_sim_time,
                },
            ],
        ),

        # ---------------------------------------------------------------------
        # 1. OpenCR mode (현재 임시 하드웨어: ROBOTIS OpenCR / TurtleBot3 펌웨어)
        # ---------------------------------------------------------------------
        Node(
            package='turtlebot3_node',
            executable='turtlebot3_ros',
            output='screen',
            condition=IfCondition(EqualsSubstitution(base_mode, 'opencr')),
            parameters=[
                opencr_params_file,
                {
                    'use_sim_time': use_sim_time,
                    'namespace': '',
                },
            ],
            arguments=['-i', opencr_port],
        ),

        # ---------------------------------------------------------------------
        # 2. STM32 SocketCAN mode (추후 메인 MCU: STM32H767ZI via Jetson can0)
        # ---------------------------------------------------------------------
        Node(
            package='robot_base',
            executable='stm32_can_node',
            name='stm32_can_node',
            output='screen',
            condition=IfCondition(EqualsSubstitution(base_mode, 'stm32')),
            parameters=[
                stm32_can_params_file,
                {
                    'can_interface': can_interface,
                    'use_sim_time': use_sim_time,
                },
            ],
        ),

        # ---------------------------------------------------------------------
        # 2b. Optional STM32 serial fallback (if ever tested over UART)
        # ---------------------------------------------------------------------
        Node(
            package='robot_base',
            executable='stm32_base_node',
            name='stm32_base_node',
            output='screen',
            condition=IfCondition(EqualsSubstitution(base_mode, 'stm32_serial')),
            parameters=[
                stm32_params_file,
                {
                    'serial_port': stm32_port,
                    'use_sim_time': use_sim_time,
                },
            ],
        ),

        # ---------------------------------------------------------------------
        # 3. RF2O mode (모터/MCU 없이 라이다 스캔만으로 오도메트리 추정)
        # ---------------------------------------------------------------------
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            condition=IfCondition(EqualsSubstitution(base_mode, 'rf2o')),
            parameters=[{
                'use_sim_time': use_sim_time,
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom',
                'publish_tf': True,
                'base_frame_id': 'base_footprint',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 10.0,
            }],
        ),

        # ---------------------------------------------------------------------
        # 4. Dummy mode (정지/가상 /cmd_vel 테스트용)
        # ---------------------------------------------------------------------
        Node(
            package='robot_base',
            executable='dummy_odom_node',
            name='dummy_odom_node',
            output='screen',
            condition=IfCondition(EqualsSubstitution(base_mode, 'dummy')),
            parameters=[{
                'use_sim_time': use_sim_time,
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
                'publish_rate': 20.0,
                'publish_tf': True,
            }],
        ),
    ])
