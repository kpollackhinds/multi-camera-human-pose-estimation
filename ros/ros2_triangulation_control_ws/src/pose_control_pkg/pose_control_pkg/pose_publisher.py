import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from std_srvs.srv import Trigger

class PosePublisher(Node):

    def __init__(self):
        super().__init__('pose_publisher')
        self.publisher_ = self.create_publisher(String, 'pose_out', 10)
        self.subscription = self.create_subscription(
            String, 'pose_in', self.listener_callback, 10)
        self.timer = self.create_timer(0.5, self.timer_callback)
        self.i = 0

        # TODO: add your service here, e.g.
        self.trigger_service = self.create_service(Trigger, 'trigger_service', self.trigger_service)

    def timer_callback(self):
        msg = String()
        msg.data = f'Hello World: {self.i}'
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')
        self.i += 1

    def listener_callback(self, msg):
        self.get_logger().info(f'Received: "{msg.data}"')

    def trigger_service(self, request, response):
        response.success = True
        response.message = "Service triggered successfully"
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


if __name__ == '__main__':
    main()
