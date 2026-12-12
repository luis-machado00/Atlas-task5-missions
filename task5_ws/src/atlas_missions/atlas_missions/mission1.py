"""Mission 1 - Square flight with altitude change (Iris copter).

Take off, visit 4 corners of a 10 x 10 m square climbing 2 m at each
corner (a 'staircase' in space), then land safely.
Frame: local ENU (x = East, y = North, z = Up), metres, origin = home.
"""
from atlas_missions.copter_base import CopterBase, run

TAKEOFF_ALT = 4.0
WAYPOINTS = [            # (x, y, z)
    (10.0, 0.0, 6.0),
    (10.0, 10.0, 8.0),
    (0.0, 10.0, 10.0),
    (0.0, 0.0, 12.0),
]


class Mission1(CopterBase):
    def __init__(self):
        super().__init__('mission1')

    def mission(self):
        # 1. System check -> 2. GUIDED -> 3. Arm -> 4. Take off
        if not self.wait_for_connection(timeout=600.0):
            return
        if not self.set_mode('GUIDED'):
            return
        if not self.arm():
            return
        if not self.takeoff(TAKEOFF_ALT):
            self.land() # try to land safely if takeoff failed
            return

        # 5. Mission: visit each corner in order
        for i, (x, y, z) in enumerate(WAYPOINTS, start=1):
            self.get_logger().info(f'Waypoint {i}/{len(WAYPOINTS)}')
            if not self.goto(x, y, z):
                self.get_logger().error('Waypoint failed, landing for safety')
                break

        # 6. Safe landing (always, even if a waypoint failed)
        self.land()
        self.get_logger().info('Mission 1 complete')


def main():
    run(Mission1)


if __name__ == '__main__':
    main()