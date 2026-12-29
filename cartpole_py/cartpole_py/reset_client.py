import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class ResetClient(Node):

    def __init__(self):
        super().__init__('reset_client')
        # self.cli = client sul servizio 'fake_plant/reset', tipo Trigger
        self.cli = self.create_client(Trigger, 'fake_plant/reset')
        # ciclo while: finché wait_for_service(timeout_sec=1.0) è False,
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('servizio non disponibile, attendo...')
        #   log INFO 'servizio non disponibile, attendo...'

    def send_request(self):
        # req = Trigger.Request()
        req = Trigger.Request()
        # return self.cli.call_async(req)
        return self.cli.call_async(req)
        pass


def main():
    rclpy.init()
    node = ResetClient()
    future = node.send_request()
    rclpy.spin_until_future_complete(node, future)
    response = future.result()
    # log INFO con response.success e response.message
    node.get_logger().info(f'success={response.success}, message={response.message}')
    # node.destroy_node()
    node.destroy_node()
    # rclpy.shutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
