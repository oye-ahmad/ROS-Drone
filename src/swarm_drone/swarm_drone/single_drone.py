#!/usr/bin/env python3
"""Step 1: fly ONE drone through ROS 2.
GUIDED -> arm -> take off -> fly a square -> land, as a 10 Hz state machine."""
import rclpy

from swarm_drone.drone_base import DroneBase


class SingleDrone(DroneBase):

    def __init__(self):
        super().__init__('single_drone')
        self.declare_parameter('takeoff_alt', 10.0)
        self.declare_parameter('square_size', 10.0)
        self.declare_parameter('wp_tolerance', 0.8)
        self.alt = float(self.get_parameter('takeoff_alt').value)
        side = float(self.get_parameter('square_size').value)
        self.tol = float(self.get_parameter('wp_tolerance').value)
        # Square relative to the take-off point. ENU: x = East, y = North.
        self.route = [(side, 0.0), (side, side), (0.0, side), (0.0, 0.0)]
        self.home = None
        self.wp = 0
        self.takeoff_ok = False
        self.create_timer(0.1, self.loop)
        self.get_logger().info('single_drone started, waiting for MAVROS...')

    def _takeoff_accepted(self):
        self.takeoff_ok = True

    def loop(self):
        if self.pose is None:
            return
        x, y, z = self.xyz()

        if self.phase == 'BOOT':
            if self.fcu.connected:
                self.home = (x, y, z)
                self.set_phase('ARMING')

        elif self.phase == 'ARMING':
            if self.fcu.mode != 'GUIDED':
                self.request_mode('GUIDED')
            elif not self.fcu.armed:
                self.request_arm()
            else:
                self.set_phase('TAKEOFF')

        elif self.phase == 'TAKEOFF':
            if not self.fcu.armed:          # auto-disarmed before take-off: start again
                self.takeoff_ok = False
                self.set_phase('ARMING')
            elif not self.takeoff_ok:
                self.request_takeoff(self.alt, self._takeoff_accepted)
            elif z - self.home[2] > self.alt - 0.5:
                self.set_phase('MOVE')

        elif self.phase == 'MOVE':
            dx, dy = self.route[self.wp]
            dist = self.goto(self.home[0] + dx, self.home[1] + dy, self.home[2] + self.alt)
            if dist < self.tol:
                self.get_logger().info(f'waypoint {self.wp + 1}/{len(self.route)} reached')
                self.wp += 1
                if self.wp == len(self.route):
                    self.set_phase('LANDING')

        elif self.phase == 'LANDING':
            if self.fcu.armed:
                self.request_mode('LAND')   # ArduPilot lands and disarms by itself
            else:
                self.set_phase('DONE')


def main(args=None):
    rclpy.init(args=args)
    node = SingleDrone()
    try:
        while rclpy.ok() and node.phase != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info('Landed and disarmed. Done.')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
