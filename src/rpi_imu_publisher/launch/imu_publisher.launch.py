from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get the launch directory
    pkg_dir = get_package_share_directory('rpi_imu_publisher')
    
    # Parameters file
    params_file = os.path.join(pkg_dir, 'config', 'imu_params.yaml')
    
    # Declare launch arguments
    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='imu_link',
        description='Frame ID for the IMU data'
    )
    
    publish_frequency_arg = DeclareLaunchArgument(
        'publish_frequency',
        default_value='100.0',
        description='Publishing frequency in Hz'
    )
    
    # Create the node
    imu_publisher_node = Node(
        package='rpi_imu_publisher',
        executable='imu_publisher_node',
        name='imu_publisher_node',
        parameters=[params_file, {
            'frame_id': LaunchConfiguration('frame_id'),
            'publish_frequency': LaunchConfiguration('publish_frequency')
        }],
        output='screen',
        emulate_tty=True
    )
    
    return LaunchDescription([
        frame_id_arg,
        publish_frequency_arg,
        imu_publisher_node
    ])
