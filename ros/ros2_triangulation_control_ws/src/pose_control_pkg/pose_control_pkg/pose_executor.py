import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseArray, Pose

from pose_control_pkg.config import CALIBRATION_DIR, CAMERA_INDICES, LANDMARKS_DIR, NUM_CAMERAS
from utils_3D.core.point import Point3D
from utils_3D.offline_pipeline import iter_triangulated_frames, load_cameras
from rclpy.time import Time



class PoseExecutor(Node):

    def __init__(self):
        super().__init__('pose_executor')
        self.subscription = self.create_subscription(PoseArray, 'human_pose_3d', self.listener_callback, 10)
    

    def listener_callback(self, msg: PoseArray):
        for pose in msg.poses:
            self.get_logger().info(f"Received pose: x={pose.position.x}, y={pose.position.y}, z={pose.position.z}")

    

def main(args=None):
    rclpy.init(args=args)
    node = PoseExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
