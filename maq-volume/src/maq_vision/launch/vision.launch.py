from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'image_topic',
            default_value='/camera/image_raw',
            description='Camera topic (/camera/image_raw on real Go2, /rgb_image in Gazebo)',
        ),
        DeclareLaunchArgument('enable_yolo', default_value='false', description='Enable Stage-1 YOLO detector'),
        DeclareLaunchArgument('enable_hazmat_vit', default_value='false', description='Enable Stage-2 HazmatViT on hazmat_label crops'),
        DeclareLaunchArgument('enable_acuity_vit', default_value='false', description='Enable Stage-2 AcuityViT on acuity_target crops'),
        DeclareLaunchArgument('enable_gauge_vit', default_value='false', description='Enable Stage-2 GaugeViT on pressure_gauge crops'),
        DeclareLaunchArgument('enable_qr', default_value='false', description='Enable QR code decoder'),
        DeclareLaunchArgument('enable_apriltag', default_value='false', description='Enable AprilTag 36h11 detector'),
        DeclareLaunchArgument('yolo_conf', default_value='0.25', description='YOLO confidence threshold'),
        DeclareLaunchArgument('inference_hz', default_value='5.0', description='Max inference rate (Hz)'),
        Node(
            package='maq_vision',
            executable='vision_node',
            name='maq_vision_node',
            output='screen',
            parameters=[{
                'image_topic': LaunchConfiguration('image_topic'),
                'enable_yolo': LaunchConfiguration('enable_yolo'),
                'enable_hazmat_vit': LaunchConfiguration('enable_hazmat_vit'),
                'enable_acuity_vit': LaunchConfiguration('enable_acuity_vit'),
                'enable_gauge_vit': LaunchConfiguration('enable_gauge_vit'),
                'enable_qr': LaunchConfiguration('enable_qr'),
                'enable_apriltag': LaunchConfiguration('enable_apriltag'),
                'yolo_conf': LaunchConfiguration('yolo_conf'),
                'inference_hz': LaunchConfiguration('inference_hz'),
            }],
        ),
    ])
