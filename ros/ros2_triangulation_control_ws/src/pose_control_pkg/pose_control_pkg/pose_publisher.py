import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseArray, Pose

from pose_control_pkg.config import CALIBRATION_DIR, CAMERA_INDICES, LANDMARKS_DIR, NUM_CAMERAS
from utils_3D.core.point import Point3D
from utils_3D.offline_pipeline import iter_triangulated_frames, load_cameras
from rclpy.time import Time


USE_CONFIDENCE_WEIGHTS = True


class PosePublisher(Node):

    def __init__(self):
        super().__init__('pose_publisher')
        self.publisher_ = self.create_publisher(PoseArray, 'human_pose_3d', 10)
        self.trigger_service_server = self.create_service(
            Trigger, 'trigger_service', self.trigger_service
        )

    def trigger_service(self, request, response):
        start_time = self.get_clock().now()
        try:
            cameras = load_cameras(CALIBRATION_DIR, NUM_CAMERAS)
            frames = iter_triangulated_frames(
                cameras, LANDMARKS_DIR, use_confidence_weights=USE_CONFIDENCE_WEIGHTS
            )
            for frame_index, frame_3d in enumerate(frames):
                current_time = start_time + rclpy.duration.Duration(seconds=frame_index * (1.0 / 30.0))  # 30 FPS
                self.publish_frame(frame_3d, current_time)
        except Exception as error:
            response.success = False
            response.message = f"Triangulation failed: {error}"
            self.get_logger().error(response.message)
            return response

        response.success = True
        response.message = "Triangulation completed successfully"
        return response

    def publish_frame(self, points: list[Point3D], time_stamp: Time):
        msg = PoseArray()
        msg.header.stamp = time_stamp.to_msg()
        msg.header.frame_id = "world"

        for point in points:
            pose = Pose()
            pose.position.x = float(point.x)
            pose.position.y = float(point.y)
            pose.position.z = float(point.z)
            msg.poses.append(pose)

        self.publisher_.publish(msg)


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
