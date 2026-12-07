import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from cartpole_interfaces.msg import CartPoleState

class FakePlant(Node):

    def __init__(self):
        super().__init__('fake_plant')
        self.declare_parameter('amplitude', 0.1)
        self.Ts = 0.01
        self.f = 0.5
        self.t = 0.0
        # TODO: publisher su 'cart_pole/state', tipo Float64MultiArray, coda 10
        self.publisher_ = self.create_publisher(CartPoleState, 'cart_pole/state', 10)
        # TODO: timer con periodo self.Ts che chiama self.on_timer
        self.timer = self.create_timer(self.Ts, self.on_timer)
        self.srv = self.create_service(Trigger, 'fake_plant/reset', self.reset_cb)

    def on_timer(self):
        # TODO: theta e dtheta dalle formule
        A = self.get_parameter('amplitude').value
        theta = A*math.sin(2*math.pi*self.f*self.t)
        dtheta = A*2*math.pi*self.f*math.cos(2*math.pi*self.f*self.t)
        msg = CartPoleState()
        # TODO: msg.data = lista di 4 float [p, dp, theta, dtheta]
        msg.theta = A*math.sin(2*math.pi*self.f*self.t)
        msg.theta_dot = A*2*math.pi*self.f*math.cos(2*math.pi*self.f*self.t)
        # TODO: pubblica msg
        self.publisher_.publish(msg)
        self.t += self.Ts

    def reset_cb(self, request, response):
        # azzera self.t
        self.t = 0.0
        # response.success = True;  response.message = 't = 0'
        response.success = True
        response.message = 't = 0'
        # log INFO con self.get_logger().info(...)
        self.get_logger().info('reset: t = 0')
        # restituisci response
        return response

# TODO: main come quello del publisher del tutorial, con FakePlant
def main(args=None):
    rclpy.init(args=args)

    minimal_publisher = FakePlant()

    rclpy.spin(minimal_publisher)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
