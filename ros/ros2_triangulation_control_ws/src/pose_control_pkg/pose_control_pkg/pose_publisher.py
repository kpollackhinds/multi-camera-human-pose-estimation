import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from pose_control_pkg.config import CALIBRATION_DIR, CAMERA_INDICES, LANDMARKS_DIR, NUM_CAMERAS
from utils_3D.offline_pipeline import iter_triangulated_frames, load_cameras


USE_CONFIDENCE_WEIGHTS = True


class PosePublisher(Node):

    def __init__(self):
        super().__init__('pose_publisher')
        self.trigger_service_server = self.create_service(
            Trigger, 'trigger_service', self.trigger_service
        )

    def trigger_service(self, request, response):
        try:
            cameras = load_cameras(CALIBRATION_DIR, NUM_CAMERAS)
            frames = iter_triangulated_frames(
                cameras, LANDMARKS_DIR, use_confidence_weights=USE_CONFIDENCE_WEIGHTS
            )
            for frame_index, frame_3d in enumerate(frames):
                self.get_logger().info(
                    f"Triangulated frame {frame_index}: {frame_3d}"
                )
        except Exception as error:
            response.success = False
            response.message = f"Triangulation failed: {error}"
            self.get_logger().error(response.message)
            return response

        response.success = True
        response.message = "Triangulation completed successfully"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
