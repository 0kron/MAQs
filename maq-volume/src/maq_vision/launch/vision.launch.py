from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_topic = LaunchConfiguration('image_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'image_topic',
            default_value='/camera/image_raw',
            description='Camera topic (/camera/image_raw on real Go2, /rgb_image in Gazebo)',
        ),
        Node(
            package='maq_vision',
            executable='vision_node',
            name='maq_vision_node',
            output='screen',
            parameters=[{'image_topic': image_topic}],
        ),
    ])
