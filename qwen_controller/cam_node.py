import base64
import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
import os
from pathlib import Path
from ament_index_python import get_package_share_directory
import json
import numpy as np
import textwrap


class CameraNode(Node):
    def __init__(self):
        super().__init__(node_name="cam_node")
        HOME = os.environ["HOME"]

        cam_id = int(self.declare_parameter("cam_id", 0).value)  # type: ignore
        self.fps = int(self.declare_parameter("fps", 30).value)  # type: ignore
        save_path = str(
            self.declare_parameter("save_path", f"{HOME}/cam_rec/qwen_cam.mp4").value
        ).rstrip("/")
        calib_file = str(self.declare_parameter("calib_file", "").value)
        request_image_service = str(self.declare_parameter("request_image_service", "").value)
        response_topic = str(self.declare_parameter("response_topic", "").value)
        self.show_video = bool(self.declare_parameter("show_video", True).value)

        cam_calib_path = str(
            (
                Path(get_package_share_directory("qwen_controller")) / "config" / f"{calib_file}"
            ).resolve()
        )
        self.log_ = self.get_logger()
        self.log_.info(f"Saving video to: {save_path}")
        self.log_.info(f"Using calib file: {cam_calib_path}")
        self.compute_distortion(cam_calib_path)

        self.load_camera(cam_id)
        self.load_writer(save_path)
        self.response_text = "Waiting for VLM response"

        if self.show_video:
            # Resizable preview window at half the camera resolution.
            cv2.namedWindow("Qwen camera", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("Qwen camera", self.width // 2, self.height // 2)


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
            1.0 / self.fps,
            self.capture_frame,
        )
        self.log_.info("Camera node ready")

    def load_camera(self, cam_id):
        self.camera = cv2.VideoCapture(cam_id, cv2.CAP_V4L2)
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.res[0])
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.res[1])
        self.camera.set(cv2.CAP_PROP_FPS, self.fps)

        if not self.camera.isOpened():
            raise RuntimeError("Could not open camera")

        success, frame = self.camera.read()
        if not success:
            raise RuntimeError("Could not read camera")

        self.height, self.width = frame.shape[:2]
        if (self.width, self.height) != self.res:
            raise RuntimeError(
                f"Camera returned {self.width}x{self.height}, "
                f"but calibration requires {self.res[0]}x{self.res[1]}"
            )
        self.latest_frame = frame

    def load_writer(self, save_path):
        self.writer = cv2.VideoWriter(
            save_path,
            cv2.VideoWriter_fourcc(*"mp4v"),  # type: ignore
            self.fps,
            (self.width, self.height),
        )

        if not self.writer.isOpened():
            raise RuntimeError("Could not open video writer")

    def compute_distortion(self, cam_calib_path):
        K_file = None
        with open(cam_calib_path) as f:
            K_file = json.load(f)

        K = np.array(K_file["camera_matrix"], dtype=np.float64)
        self.res = tuple(K_file['img_size'])
        distCoeffs = np.array(K_file["distortion_coefficients"], dtype=np.float64)

        K_new, roi = cv2.getOptimalNewCameraMatrix(
            K, distCoeffs, self.res, alpha=0, newImgSize=self.res
        )

        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            K, distCoeffs, None, K_new, self.res, cv2.CV_16SC2
        )

    def capture_frame(self):
        success, frame = self.camera.read()

        if not success:
            self.log_.warning("Could not read camera frame")
            return

        frame_undistort = cv2.remap(frame, self.map1, self.map2, interpolation=cv2.INTER_LINEAR)

        # Keep an unannotated image for Qwen.
        self.latest_frame = frame_undistort.copy()
        # Write the annotated image to video.
        annotated = frame_undistort.copy()
        # new_h, new_w, _ = annotated.shape

        self.draw_wrapped_text(annotated, self.response_text)
        self.writer.write(annotated)

        if self.show_video:
            cv2.imshow("Qwen camera", annotated)
            cv2.waitKey(1)

    def draw_wrapped_text(self, frame, text, width=25):
        # Ensure User and Qwen begin on separate lines.
        text = text.replace("User:", "\nUser:")
        text = text.replace("Qwen:", "\nQwen:")

        lines = []
        for section in text.splitlines():
            lines.extend(textwrap.wrap(section.strip(), width=width))

        line_height = 25
        y = frame.shape[0] - 15 - line_height * (len(lines) - 1)

        for line in lines:
            cv2.putText(
                frame,
                line,
                (20, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 0),
                2,
                cv2.LINE_AA,
            )
            y += line_height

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
        cv2.destroyAllWindows()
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
