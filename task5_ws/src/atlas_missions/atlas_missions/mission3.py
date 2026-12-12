"""Mission 3 - Simple VTOL flight with ArduPlane (QuadPlane).

Vertical takeoff -> transition to fixed-wing flight -> straight line of
waypoints -> return turn -> fly back -> transition back and vertical landing.
The whole flight is uploaded as an ArduPilot AUTO mission through MAVROS;
this node only uploads it, starts it, and supervises it.
"""
import math

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from mavros_msgs.msg import Waypoint, WaypointReached, ExtendedState, StatusText
from mavros_msgs.srv import WaypointPush, WaypointClear

from atlas_missions.copter_base import CopterBase, run

# MAVLink constants (https://mavlink.io/en/messages/common.html)
FRAME_GLOBAL_REL_ALT = 3   # lat/lon, altitude relative to home
NAV_WAYPOINT = 16
NAV_VTOL_TAKEOFF = 84
NAV_VTOL_LAND = 85

TAKEOFF_ALT = 30.0         # vertical climb before transitioning [m]
CRUISE_ALT = 50.0          # fixed-wing altitude [m]
ROUTE = [                  # (north, east, altitude) in metres from home
    (200.0, 0.0, CRUISE_ALT),    # straight line north
    (400.0, 0.0, CRUISE_ALT),
    (600.0, 0.0, CRUISE_ALT),
    (600.0, 200.0, CRUISE_ALT),  # return turn
    (200.0, 200.0, CRUISE_ALT),  # fly back south
]

VTOL_STATES = {0: 'UNDEFINED', 1: 'TRANSITION TO FIXED-WING',
               2: 'TRANSITION TO HOVER', 3: 'HOVER (multicopter)',
               4: 'FIXED-WING (plane)'}


def offset(lat, lon, north, east):
    """Move (lat, lon) by north/east metres (flat-Earth, fine for a few km)."""
    r_earth = 6378137.0
    dlat = north / r_earth
    dlon = east / (r_earth * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


class Mission3(CopterBase):
    def __init__(self):
        super().__init__('mission3')
        self.gps = None
        self.vtol_state = None
        self.create_subscription(NavSatFix, '/mavros/global_position/global',
                                 self._gps_cb, qos_profile_sensor_data)
        self.create_subscription(WaypointReached, '/mavros/mission/reached',
                                 self._reached_cb, 10)
        self.create_subscription(ExtendedState, '/mavros/extended_state',
                                 self._ext_cb, 10)
        self.create_subscription(StatusText, '/mavros/statustext/recv',
                                 self._text_cb, qos_profile_sensor_data)
        self.push_cli = self.create_client(WaypointPush, '/mavros/mission/push')
        self.clear_cli = self.create_client(WaypointClear, '/mavros/mission/clear')

    # ---------- callbacks ----------
    def _gps_cb(self, msg):
        self.gps = msg

    def _text_cb(self, msg):
        """Log the autopilot's own messages about the VTOL phases."""
        if any(k in msg.text for k in ('Transition', 'VTOL', 'Land', 'Takeoff')):
            self.get_logger().info(f'FCU: {msg.text}')

    def _reached_cb(self, msg):
        self.get_logger().info(f'Reached mission item {msg.wp_seq}')

    def _ext_cb(self, msg):
        if msg.vtol_state != self.vtol_state:     # log only changes
            self.vtol_state = msg.vtol_state
            self.get_logger().info(
                f'VTOL state: {VTOL_STATES.get(msg.vtol_state, msg.vtol_state)}')

    # ---------- mission building ----------
    @staticmethod
    def item(command, lat, lon, alt, current=False):
        wp = Waypoint()
        wp.frame = FRAME_GLOBAL_REL_ALT
        wp.command = command
        wp.is_current = current
        wp.autocontinue = True
        wp.x_lat, wp.y_long, wp.z_alt = float(lat), float(lon), float(alt)
        return wp

    def build_mission(self, lat0, lon0):
        # seq 0 is always "home" in ArduPilot (it overwrites it)
        items = [self.item(NAV_WAYPOINT, lat0, lon0, 0.0)]
        items.append(self.item(NAV_VTOL_TAKEOFF, lat0, lon0, TAKEOFF_ALT, current=True))
        for north, east, alt in ROUTE:
            lat, lon = offset(lat0, lon0, north, east)
            items.append(self.item(NAV_WAYPOINT, lat, lon, alt))
        items.append(self.item(NAV_VTOL_LAND, lat0, lon0, 0.0))
        return items

    def upload_mission(self, items):
        self.call(self.clear_cli, WaypointClear.Request())   # remove old plan
        req = WaypointPush.Request()
        req.start_index = 0
        req.waypoints = items
        res = self.call(self.push_cli, req, timeout=60.0)
        if res is None or not res.success:
            self.get_logger().error('Mission upload failed')
            return False
        self.get_logger().info(f'Mission uploaded: {res.wp_transfered} items')
        return True

    # ---------- flight procedure ----------
    def mission(self):
        if not self.wait_for_connection(timeout=600.0):
            return
        if not self.wait_until(
                lambda: self.gps is not None and self.gps.status.status >= 0,
                600.0, 'GPS fix'):
            return
        lat0, lon0 = self.gps.latitude, self.gps.longitude
        self.get_logger().info(f'Home: {lat0:.7f}, {lon0:.7f}')

        if not self.upload_mission(self.build_mission(lat0, lon0)):
            return
        if not self.set_mode('AUTO'):
            return
        if not self.arm():        # arming in AUTO starts the mission
            return
        self.get_logger().info('Mission running (VTOL takeoff -> plane -> VTOL land)')

        # Supervise: the autopilot flies; we wait until it lands and disarms
        self.wait_until(lambda: self.state.connected and not self.state.armed,
                3600.0, 'landing and disarm at the end of the mission')
        self.get_logger().info('Mission 3 complete')


def main():
    run(Mission3)


if __name__ == '__main__':
    main()