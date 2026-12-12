"""Test: GUIDED -> arm -> take off to 5 m -> hover -> land."""
import time

from atlas_missions.copter_base import CopterBase, run


class TakeoffLand(CopterBase):
    def __init__(self):
        super().__init__('takeoff_land')

    def mission(self):
        if not self.wait_for_connection():
            return
        if not self.set_mode('GUIDED'):
            return
        if not self.arm():
            return
        if not self.takeoff(5.0):
            self.land() # try to land safely if takeoff failed
            return
        self.get_logger().info('Hovering...')
        time.sleep(5.0)
        self.land()
        self.get_logger().info('Test complete')


def main():
    run(TakeoffLand)


if __name__ == '__main__':
    main()