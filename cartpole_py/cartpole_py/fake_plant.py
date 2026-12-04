import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class FakePlant(Node):

    def __init__(self):
        super().__init__('fake_plant')
        self.Ts = 0.01
        self.f = 0.5
        self.t = 0.0
        # TODO: publisher su 'cart_pole/state', tipo Float64MultiArray, coda 10
        self.publisher_ = self.create_publisher(Float64MultiArray, 'cart_pole/state', 10)
        # TODO: timer con periodo self.Ts che chiama self.on_timer
        self.timer = self.create_timer(self.Ts, self.on_timer)

    def on_timer(self):
        # TODO: theta e dtheta dalle formule
        theta = 0.1*math.sin(2*math.pi*self.f*self.t)
        dtheta = 0.1*2*math.pi*self.f*math.cos(2*math.pi*self.f*self.t)
        msg = Float64MultiArray()
        # TODO: msg.data = lista di 4 float [p, dp, theta, dtheta]
        msg.data = [0.0, 0.0, theta, dtheta]
        # TODO: pubblica msg
        self.publisher_.publish(msg)
        self.t += self.Ts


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
