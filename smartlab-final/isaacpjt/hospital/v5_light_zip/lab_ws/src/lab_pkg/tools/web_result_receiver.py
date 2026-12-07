import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool


class WebResultReceiver(Node):
    def __init__(self):
        super().__init__('web_result_receiver')
        self.servers = []
        for kind in ('emergency_stop', 'emergency_resume', 'call_room', 'call_room_arrival'):
            self.servers.append(self.create_service(
                SetBool, f'/web/amr/{kind}_result', self.callback_for(kind)))

    def callback_for(self, kind):
        def callback(request, response):
            self.get_logger().info(f'{kind}: result={request.data}')
            response.success = True
            response.message = 'received'
            return response
        return callback


def main():
    rclpy.init()
    node = WebResultReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
