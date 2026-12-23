from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model_path = LaunchConfiguration("model_path")
    image_topic = LaunchConfiguration("image_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "model_path",
            default_value="",
            description="Ultralytics best.pt model path",
        ),
        DeclareLaunchArgument(
            "image_topic",
            default_value="/image_raw",
            description="Input image topic",
        ),
        Node(
            package="yolo_detector",
            executable="yolo_node",
            name="yolo_detector",
            output="screen",
            parameters=[{
                "model_path": model_path,
                "image_topic": image_topic,
                "detection_topic": "/yolo/detections",
                "annotated_topic": "/yolo/image_annotated",
                "confidence_threshold": 0.25,
                "image_size": 640,
                "device": "cpu",
                "publish_annotated": True,
            }],
        ),
    ])
