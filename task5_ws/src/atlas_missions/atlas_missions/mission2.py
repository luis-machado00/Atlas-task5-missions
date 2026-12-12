"""Mission 2 - Flight with dynamic heading (Iris copter).

Fly a circle of waypoints around a fixed point of interest (POI) while the
yaw is continuously recomputed so the nose always points at the POI.
Frame: local ENU (x = East, y = North, z = Up), metres. Yaw 0 = East.
"""
import math

from atlas_missions.copter_base import CopterBase, run

TAKEOFF_ALT = 5.0
POI = (10.0, 0.0)        # point of interest (x, y)
RADIUS = 8.0             # circle radius around the POI [m]
ALT = 5.0                # flight altitude [m]
N_POINTS = 8             # waypoints on the circle (every 360/N deg)
START_ANGLE_DEG = 180.0  # first waypoint: the side closest to home


def circle_waypoints():
    """Waypoints on a full circle around the POI, closing back at the start."""
    pts = []
    for k in range(N_POINTS + 1):          # +1 -> return to the start point
        a = math.radians(START_ANGLE_DEG - k * 360.0 / N_POINTS)  # clockwise
        pts.append((POI[0] + RADIUS * math.cos(a),
                    POI[1] + RADIUS * math.sin(a),
                    ALT))
    return pts


class Mission2(CopterBase):
    def __init__(self):
        super().__init__('mission2')

    def yaw_to_poi(self):
        """Yaw [rad] that points the nose from the current position to the POI."""
        p = self.pose.pose.position
        return math.atan2(POI[1] - p.y, POI[0] - p.x)

    def current_yaw(self):
        """Yaw [rad] of the drone right now, from its orientation quaternion."""
        q = self.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y ** 2 + q.z ** 2))

    def heading_error_deg(self):
        """How far (deg) the nose is from pointing exactly at the POI."""
        err = self.yaw_to_poi() - self.current_yaw()
        err = math.atan2(math.sin(err), math.cos(err))  # wrap to [-180, 180]
        return math.degrees(err)

    def mission(self):
        if not self.wait_for_connection(timeout=600.0):
            return
        if not self.set_mode('GUIDED'):
            return
        if not self.arm():
            return
        if not self.takeoff(TAKEOFF_ALT):
            self.land() # try to land safely if takeoff failed
            return

        waypoints = circle_waypoints()
        for i, (x, y, z) in enumerate(waypoints, start=1):
            self.get_logger().info(f'Waypoint {i}/{len(waypoints)}')
            # yaw is a FUNCTION: recomputed at every goto cycle (10 Hz)
            if not self.goto(round(x, 2), round(y, 2), z, yaw=self.yaw_to_poi):
                self.get_logger().error('Waypoint failed, landing for safety')
                break
            self.get_logger().info(
                f'Heading error to POI: {self.heading_error_deg():+.1f} deg')

        self.land()
        self.get_logger().info('Mission 2 complete')


def main():
    run(Mission2)


if __name__ == '__main__':
    main()