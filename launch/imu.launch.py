from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wt901_imu',
            executable='wt901_imu_node',
            name='imu_node',
            output='screen',
            parameters=[{
                'port': '/dev/ttyUSB0',     # 필요 시 '/dev/ttyUSB1' 등으로 변경
                'frame_id': 'imu_link',
                'publish_rate_hz': 50.0    # 최소 50 이상 권장
            }]
        )
    ])
