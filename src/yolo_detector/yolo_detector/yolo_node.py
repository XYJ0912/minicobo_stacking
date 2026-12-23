import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)

from cv_bridge import CvBridge
from ultralytics import YOLO


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__("yolo_detector")

        self.declare_parameter("model_path", "")
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("detection_topic", "/yolo/detections")
        self.declare_parameter("annotated_topic", "/yolo/image_annotated")
        self.declare_parameter("confidence_threshold", 0.25)
        self.declare_parameter("image_size", 640)
        self.declare_parameter("device", "cpu")
        self.declare_parameter("publish_annotated", True)

        model_path = self.get_parameter("model_path").value
        image_topic = self.get_parameter("image_topic").value
        detection_topic = self.get_parameter("detection_topic").value
        annotated_topic = self.get_parameter("annotated_topic").value

        self.confidence_threshold = self.get_parameter(
            "confidence_threshold"
        ).value
        self.image_size = self.get_parameter("image_size").value
        self.device = self.get_parameter("device").value
        self.publish_annotated = self.get_parameter(
            "publish_annotated"
        ).value

        if not model_path:
            raise ValueError(
                "Please set model_path to your trained best.pt file"
            )

        self.model = YOLO(model_path)
        self.bridge = CvBridge()

        self.detection_publisher = self.create_publisher(
            Detection2DArray,
            detection_topic,
            10,
        )
        self.annotated_publisher = self.create_publisher(
            Image,
            annotated_topic,
            10,
        )

        self.image_subscription = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(f"Model loaded: {model_path}")
        self.get_logger().info(f"Image input: {image_topic}")
        self.get_logger().info(f"Detection output: {detection_topic}")
        self.get_logger().info(f"Annotated image output: {annotated_topic}")
        self.get_logger().info(f"Inference device: {self.device}")

    def image_callback(self, image_msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                image_msg,
                desired_encoding="bgr8",
            )

            results = self.model.predict(
                source=frame,
                imgsz=self.image_size,
                conf=self.confidence_threshold,
                device=self.device,
                verbose=False,
            )
            result = results[0]

            detection_array = Detection2DArray()
            detection_array.header = image_msg.header

            for box in result.boxes:
                class_index = int(box.cls.item())
                class_name = self.model.names[class_index]
                confidence = float(box.conf.item())
                x1, y1, x2, y2 = box.xyxy[0].tolist()

                center_x = (x1 + x2) / 2.0
                center_y = (y1 + y2) / 2.0
                width = x2 - x1
                height = y2 - y1

                detection = Detection2D()
                detection.header = image_msg.header

                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = class_name
                hypothesis.hypothesis.score = confidence
                detection.results.append(hypothesis)

                detection.bbox.center.position.x = center_x
                detection.bbox.center.position.y = center_y
                detection.bbox.center.theta = 0.0
                detection.bbox.size_x = width
                detection.bbox.size_y = height

                detection_array.detections.append(detection)

                self.get_logger().info(
                    f"class={class_name}, confidence={confidence:.3f}, "
                    f"box=[{x1:.1f}, {y1:.1f}, {x2:.1f}, {y2:.1f}]"
                )

            self.detection_publisher.publish(detection_array)

            if self.publish_annotated:
                annotated_frame = result.plot()
                annotated_msg = self.bridge.cv2_to_imgmsg(
                    annotated_frame,
                    encoding="bgr8",
                )
                annotated_msg.header = image_msg.header
                self.annotated_publisher.publish(annotated_msg)

        except Exception as error:
            self.get_logger().error(f"Inference failed: {error}")


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
