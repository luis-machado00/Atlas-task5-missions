"""State monitor: prints the drone's MAVROS state whenever it changes."""
import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State


class StateMonitor(Node):
    def __init__(self):
        super().__init__('state_monitor')
        # Last state seen; None until the first message arrives
        self.last_state = None
        # Every message on /mavros/state calls self.state_cb
        self.create_subscription(State, '/mavros/state', self.state_cb, 10)
        self.get_logger().info('Waiting for /mavros/state ...')

    def state_cb(self, msg):
        # Group the fields we care about into one tuple to compare easily
        current = (msg.connected, msg.armed, msg.guided, msg.mode)
        if current == self.last_state:
            return  # nothing changed -> don't spam the terminal
        self.last_state = current
        self.get_logger().info(
            f'connected={msg.connected} | armed={msg.armed} | '
            f'guided={msg.guided} | mode={msg.mode}')


def main():
    rclpy.init()
    node = StateMonitor()
    try:
        rclpy.spin(node)          # wait for messages until Ctrl+C
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()