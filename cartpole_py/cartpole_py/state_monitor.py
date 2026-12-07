import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from cartpole_interfaces.msg import CartPoleState

class StateMonitor(Node):

    def __init__(self):
        super().__init__('state_monitor')
        # TODO: subscription a 'cart_pole/state', Float64MultiArray, self.on_state, coda 10
        self.subscription = self.create_subscription(
            CartPoleState,
            'cart_pole/state',
            self.on_state,
            10)
        self.subscription

    def on_state(self, msg):
        # TODO: theta_deg da msg.data (quale indice è θ?) con math.degrees
        theta_deg = math.degrees(msg.theta)
        if abs(theta_deg) > 5.0:
            self.get_logger().warn(f'theta = {theta_deg:.2f} deg', throttle_duration_sec=1.0)
        else:
            # TODO: info con lo stesso throttle
            self.get_logger().info(f'theta = {theta_deg:.2f} deg', throttle_duration_sec=1.0)
            


# TODO: main come quello del subscriber del tutorial, con StateMonitor
def main(args=None):
    rclpy.init(args=args)

    minimal_subscriber = StateMonitor()

    rclpy.spin(minimal_subscriber)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
