import base64

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class CameraNode(Node):
    def __init__(self):
        super().__init__(node_name="cam_node")

        cam_id = int(self.declare_parameter("cam_id", 0).value)  # type: ignore
        res = tuple(self.declare_parameter("res", [1920, 1080]).value)  # type: ignore
        fps = int(self.declare_parameter("fps", 30).value)  # type: ignore
        save_path = str(self.declare_parameter("save_path", "/home/abhinav/cam_rec/qwen_cam.mp4").value).rstrip("/")
        request_image_service = str(self.declare_parameter("request_image_service", "/qwen/get_image").value)
        response_topic = str(self.declare_parameter("response_topic", "/qwen/response_text").value)
        
        self.log_ = self.get_logger()
        self.log_.info(f'Saving video to: {save_path}')

        self.camera = cv2.VideoCapture(cam_id, cv2.CAP_V4L2)
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, res[0])
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, res[1])
        self.camera.set(cv2.CAP_PROP_FPS, fps)

        if not self.camera.isOpened():
            raise RuntimeError("Could not open camera")

        success, frame = self.camera.read()
        if not success:
            raise RuntimeError("Could not read camera")

        height, width = frame.shape[:2]

        self.writer = cv2.VideoWriter(
            save_path,
            cv2.VideoWriter_fourcc(*"mp4v"),  # type: ignore
            fps,
            (width, height),
        )

        if not self.writer.isOpened():
            raise RuntimeError("Could not open video writer")

        self.latest_frame = frame
        self.response_text = "Waiting for Qwen response"

        self.create_service(
            Trigger,
            request_image_service,
            self.on_image_request,
        )

        self.create_subscription(
            String,
            response_topic,
            self.on_response,
            10,
        )

        self.create_timer(
            1.0 / fps,
            self.capture_frame,
        )
        self.log_.info("Camera node ready")

    def capture_frame(self):
        success, frame = self.camera.read()

        if not success:
            self.log_.warning("Could not read camera frame")
            return

        # Keep an unannotated image for Qwen.
        self.latest_frame = frame.copy()

        # Write the annotated image to video.
        annotated = frame.copy()

        cv2.putText(
            annotated,
            self.response_text[:100],
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

        self.writer.write(annotated)

    def on_image_request(self, _request, response):
        success, encoded = cv2.imencode(
            ".jpg",
            self.latest_frame,
            [cv2.IMWRITE_JPEG_QUALITY, 85],
        )

        if not success:
            response.success = False
            response.message = "JPEG encoding failed"
            return response

        response.success = True
        response.message = base64.b64encode(encoded.tobytes()).decode("utf-8")

        self.log_.info("Returned one camera image")

        return response

    def on_response(self, message):
        if message.data.strip():
            self.response_text = message.data.strip()

    def destroy_node(self):
        self.camera.release()
        self.writer.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():  # type: ignore
            rclpy.shutdown()


if __name__ == "__main__":
    main()
