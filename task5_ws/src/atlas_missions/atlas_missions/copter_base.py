import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode


class CopterBase(Node):
    """Node with the drone's 'senses' (state, position) and 'actions'."""

    def __init__(self, name):
        super().__init__(name)
        self.state = State()   # latest /mavros/state
        self.pose = None       # latest local position (ENU, metres)

        # --- Senses (subscriptions) ---
        self.create_subscription(State, '/mavros/state', self._state_cb, 10)
        # local_position is published with SensorData QoS (best effort),
        # so the subscriber MUST use the same profile or it receives nothing
        self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                 self._pose_cb, qos_profile_sensor_data)

        # --- Actions ---
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, '/mavros/cmd/takeoff')

    # ---------------- callbacks: just store the latest data ----------------
    def _state_cb(self, msg):
        self.state = msg

    def _pose_cb(self, msg):
        self.pose = msg

    # ---------------- generic helpers ----------------
    def wait_until(self, condition, timeout, what, quiet=False):
        """Wait (real seconds) until condition() is True. State-based, not time-based."""
        start = time.time()
        while time.time() - start < timeout:
            if condition():
                return True
            time.sleep(0.1)
        if not quiet:
            self.get_logger().error(f'Timeout waiting for: {what}')
        return False

    def call(self, client, request, timeout=30.0):
        """Call a ROS service and wait for the answer (None on failure)."""
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f'Service {client.srv_name} not available')
            return None
        future = client.call_async(request)
        if not self.wait_until(future.done, timeout, client.srv_name):
            return None
        return future.result()

    def altitude(self):
        return self.pose.pose.position.z if self.pose else 0.0

    def distance_to(self, x, y, z):
        p = self.pose.pose.position
        return math.sqrt((p.x - x) ** 2 + (p.y - y) ** 2 + (p.z - z) ** 2)

    # ---------------- flight procedure ----------------
    def wait_for_connection(self, timeout=600.0):
        self.get_logger().info('Waiting for FCU connection and position...')
        ok = self.wait_until(
            lambda: self.state.connected and self.pose is not None,
            timeout, 'connection + local position')
        if ok:
            self.get_logger().info('Connected, position available')
        return ok

    def set_mode(self, mode, timeout=30.0):
        req = SetMode.Request()
        req.custom_mode = mode
        res = self.call(self.mode_cli, req)
        if res is None or not res.mode_sent:
            self.get_logger().error(f'Mode change to {mode} rejected')
            return False
        ok = self.wait_until(lambda: self.state.mode == mode, timeout, f'mode {mode}')
        if ok:
            self.get_logger().info(f'Mode: {mode}')
        return ok

    def arm(self, retries=20):
        """Arm, retrying while ArduCopter's pre-arm checks (GPS, EKF) aren't ready."""
        for attempt in range(1, retries + 1):
            res = self.call(self.arm_cli, CommandBool.Request(value=True))
            if res is not None and res.success and \
                    self.wait_until(lambda: self.state.armed, 10.0, 'armed', quiet=True):
                self.get_logger().info('Armed')
                return True
            self.get_logger().warn(f'Arming refused (attempt {attempt}), '
                                   'pre-arm checks not passed yet? Retrying in 5 s')
            time.sleep(5.0)
        self.get_logger().error('Could not arm')
        return False

    def takeoff(self, altitude, timeout=300.0, retries=3):
         """Command a takeoff and confirm it by the STATE (altitude), not by the reply.
         At low RTF, ArduPilot's ACK can arrive after MAVROS's timeout even though
         the command was accepted, so a 'failed' reply alone is not trusted."""

         for attempt in range(1, retries + 1):
            req = CommandTOL.Request()
            req.altitude = float(altitude)
            res = self.call(self.takeoff_cli, req)
            if res is None or not res.success:
                self.get_logger().warn(
                    f'Takeoff reply not confirmed (attempt {attempt}), '
                    'checking if the drone is actually climbing...')
            if self.wait_until(lambda: self.altitude() > 0.5, 60.0,
                               'climb start', quiet=True):
                self.get_logger().info(f'Taking off to {altitude} m...')
                ok = self.wait_until(lambda: self.altitude() >= 0.95 * altitude,
                                     timeout, f'altitude {altitude} m')
                if ok:
                    self.get_logger().info(f'Reached {self.altitude():.2f} m')
                return ok
            if not self.state.armed:
                self.get_logger().error('Disarmed before takeoff (auto-disarm)')
                return False
         self.get_logger().error('Takeoff failed after retries')
         return False

    def goto(self, x, y, z, yaw=None, tol=0.5, timeout=300.0):
        """Fly to (x, y, z) in the local ENU frame (x=East, y=North, z=Up), metres.
        yaw: None (keep current heading), a number in rad (0 = East),
             or a function returning the yaw (for Mission 2)."""
        sp = PoseStamped()
        sp.header.frame_id = 'map'
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = \
            float(x), float(y), float(z)
        start = time.time()
        self.get_logger().info(f'Going to ({x}, {y}, {z})')
        while time.time() - start < timeout:
            if yaw is None:
                sp.pose.orientation = self.pose.pose.orientation
            else:
                psi = yaw() if callable(yaw) else yaw
                sp.pose.orientation.z = math.sin(psi / 2.0)
                sp.pose.orientation.w = math.cos(psi / 2.0)
            sp.header.stamp = self.get_clock().now().to_msg()
            self.setpoint_pub.publish(sp)
            if self.distance_to(x, y, z) < tol:
                self.get_logger().info(f'Reached ({x}, {y}, {z})')
                return True
            time.sleep(0.1)   # publish at ~10 Hz
        self.get_logger().error(f'Timeout going to ({x}, {y}, {z})')
        return False

    def land(self, timeout=900.0):
        """Switch to LAND and wait until it is really on the ground.
        Only trust the state while connected: on a heartbeat timeout MAVROS
        publishes a 'disconnected' state with armed=False."""
        if not self.set_mode('LAND'):
            return False
        self.get_logger().info('Landing...')
        ok = self.wait_until(
            lambda: self.state.connected and not self.state.armed
                    and self.altitude() < 0.5,
            timeout, 'landed and disarmed')
        if ok:
            self.get_logger().info('Landed and disarmed')
        return ok

def run(node_class):
    """Spin the node in a background thread and run its mission() in the main one."""
    rclpy.init()
    node = node_class()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.mission()
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted by user')
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()