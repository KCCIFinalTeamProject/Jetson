from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lidar_type = LaunchConfiguration('lidar_type')
    lds01_port = LaunchConfiguration('lds01_port')
    c1m1_port = LaunchConfiguration('c1m1_port')
    c1m1_baudrate = LaunchConfiguration('c1m1_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    scan_mode = LaunchConfiguration('scan_mode')
    angle_compensate = LaunchConfiguration('angle_compensate')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_type',
            default_value='lds01',
            description='LiDAR backend to launch: lds01 (HLS-LFCD2) | c1m1_r2 (SLAMTEC RPLIDAR C1M1-R2)',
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
            description='Unified TF frame_id for /scan regardless of LiDAR hardware',
        ),
        DeclareLaunchArgument(
            'scan_mode',
            default_value='',
            description='Optional sllidar_ros2 scan mode (empty = hardware default)',
        ),
        DeclareLaunchArgument(
            'angle_compensate',
            default_value='true',
            description='Enable angle compensation for sllidar_ros2',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),

        # ---------------------------------------------------------------------
        # 1. Current: HLS-LFCD2 / LDS-01
        # ---------------------------------------------------------------------
        Node(
            package='hls_lfcd_lds_driver',
            executable='hlds_laser_publisher',
            name='hlds_laser_publisher',
            output='screen',
            condition=IfCondition(EqualsSubstitution(lidar_type, 'lds01')),
            parameters=[{
                'port': lds01_port,
                'frame_id': frame_id,
                'use_sim_time': use_sim_time,
            }],
        ),

        # ---------------------------------------------------------------------
        # 2. Future: SLAMTEC RPLIDAR C1M1-R2
        # ---------------------------------------------------------------------
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            output='screen',
            condition=IfCondition(EqualsSubstitution(lidar_type, 'c1m1_r2')),
            parameters=[{
                'channel_type': 'serial',
                'serial_port': c1m1_port,
                'serial_baudrate': c1m1_baudrate,
                'frame_id': frame_id,
                'inverted': False,
                'angle_compensate': angle_compensate,
                'scan_mode': scan_mode,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
