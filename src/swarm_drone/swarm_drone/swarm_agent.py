#!/usr/bin/env python3
"""Step 2: one decentralised swarm agent. Run the SAME node once per drone.

There is no leader. Each agent:
  * broadcasts its own DroneState on /swarm/states (5 Hz) and listens to everyone else's,
  * decides by itself when to move on, using the same rules as its peers:
      READY    -> wait for /swarm/start and for every peer to be READY
      AT_LAYER -> wait until every live peer has reached its layer
  * flies its own task (a square around its own home, at its own altitude layer),
  * holds position if a peer with right of way (lower id) is too close,
  * ignores a peer whose messages stop for peer_timeout seconds, or whose autopilot
    link is down, so one lost drone never blocks the others.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty
from swarm_interfaces.msg import DroneState

from swarm_drone.drone_base import DroneBase
from swarm_drone.mission_loader import MissionError, load_mission, log_mission

PHASES = ['BOOT', 'READY', 'ARMING', 'TAKEOFF', 'AT_LAYER', 'MISSION',
          'RETURN', 'LANDING', 'LANDED']
AIRBORNE = {'TAKEOFF', 'AT_LAYER', 'MISSION', 'RETURN', 'LANDING'}


def ground_distance(lat1, lon1, lat2, lon2):
    """Flat-earth distance in metres; fine for drones a few hundred metres apart."""
    k = 6378137.0 * math.pi / 180.0
    dy = (lat2 - lat1) * k
    dx = (lon2 - lon1) * k * math.cos(math.radians(lat1))
    return math.hypot(dx, dy)


class SwarmAgent(DroneBase):

    def __init__(self):
        super().__init__('swarm_agent')
        p = self.declare_parameter
        p('drone_id', 1)
        p('num_drones', 3)
        p('layer_alt', 0.0)          # 0 = automatic: 8, 11, 14 m ... by id
        p('square_size', 8.0)
        p('wp_tolerance', 0.8)
        p('safe_dist', 5.0)          # horizontal metres
        p('vertical_safe', 2.0)      # vertical metres
        p('peer_timeout', 3.0)       # seconds without a message = peer lost
        p('battery_min', 25.0)       # percent, land below this
        p('mission_file', '')        # mission YAML; empty = no mission (test square only)
        p('home_alt_offset_m', 0.0)  # this drone's home ground minus the origin ground (SITL: 0)
        g = self.get_parameter
        self.id = int(g('drone_id').value)
        self.n = int(g('num_drones').value)
        self.mission = self.load_mission_file(str(g('mission_file').value))
        self.frame = self.mission.map_frame if self.mission else None
        self.home_alt_offset = float(g('home_alt_offset_m').value)
        self.map_logged = False
        self.layer = float(g('layer_alt').value) or 8.0 + 3.0 * (self.id - 1)
        side = float(g('square_size').value)
        self.tol = float(g('wp_tolerance').value)
        self.safe = float(g('safe_dist').value)
        self.vsafe = float(g('vertical_safe').value)
        self.peer_timeout = float(g('peer_timeout').value)
        self.battery_min = float(g('battery_min').value)

        self.route = [(side, 0.0), (side, side), (0.0, side), (0.0, 0.0)]
        self.home = None
        self.wp = 0
        self.takeoff_ok = False
        self.started = False
        self.hold_at = None
        self.peers = {}              # id -> (DroneState, time received)

        self.state_pub = self.create_publisher(DroneState, '/swarm/states', 10)
        self.map_pub = self.create_publisher(PoseStamped, 'map_pose', 10)   # /uavN/map_pose
        self.create_subscription(DroneState, '/swarm/states', self.on_peer, 10)
        self.create_subscription(Empty, '/swarm/start', self.on_start, 10)
        self.create_timer(0.1, self.loop)
        self.create_timer(0.2, self.broadcast)
        self.get_logger().info(f'agent {self.id}/{self.n} up, layer {self.layer:.0f} m')

    def load_mission_file(self, path):
        """Load and log the mission. A bad file stops the agent before it can arm."""
        if not path:
            self.get_logger().info('no mission_file set: flying the test square only')
            return None
        try:
            mission = load_mission(path)
        except MissionError as exc:
            for err in exc.errors:
                self.get_logger().error(f'mission {path}: {err}')
            raise SystemExit(f'mission file refused: {path}') from exc
        log_mission(mission, self.get_logger().info)
        name = f'uav{self.id}'
        if name not in mission.drones:
            self.get_logger().error(f'{name} is not in the mission drones {list(mission.drones)}')
            raise SystemExit(f'{name} not in mission {mission.mission_id}')
        return mission

    # ---------- swarm messages ----------
    def on_peer(self, msg):
        if msg.drone_id != self.id:
            if msg.drone_id not in self.peers:
                self.get_logger().info(f'heard drone {msg.drone_id}')
            self.peers[msg.drone_id] = (msg, self.now())

    def on_start(self, _msg):
        if not self.started:
            self.get_logger().info('start received')
        self.started = True

    def live_peers(self):
        t = self.now()
        # a peer counts only if its messages are fresh AND its autopilot link is up
        return [m for m, rx in self.peers.values()
                if t - rx < self.peer_timeout and m.connected]

    def peers_reached(self, phase):
        need = PHASES.index(phase)
        return all(m.phase in PHASES and PHASES.index(m.phase) >= need
                   for m in self.live_peers())

    def rel_alt(self):
        return self.xyz()[2] - self.home[2] if self.home else 0.0

    def map_position(self):
        """This drone's (x, y, z) in the shared map frame, or None.

        x, y come from the GPS fix; z is the height above the origin ground:
        height above own home (local_position) + home_alt_offset_m. MAVROS's GPS
        altitude is not used, because it is above the ellipsoid, not AMSL."""
        if self.frame is None or self.gps is None or self.pose is None or self.home is None:
            return None
        alt_amsl = self.mission.origin.alt_amsl_m + self.home_alt_offset + self.rel_alt()
        return self.frame.to_map(self.gps.latitude, self.gps.longitude, alt_amsl)

    def broadcast(self):
        m = DroneState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drone_id = self.id
        m.phase = self.phase
        m.connected = self.fcu.connected
        m.armed = self.fcu.armed
        m.mode = self.fcu.mode
        if self.gps is not None:
            m.latitude = self.gps.latitude
            m.longitude = self.gps.longitude
        if self.pose is not None:
            m.rel_alt = float(self.rel_alt())
        pos = self.map_position()
        if pos is not None:
            m.map_valid = True
            m.map_x, m.map_y, m.map_z = (float(v) for v in pos)
            self.publish_map_pose(pos, m.header.stamp)
        m.battery_pct = float(self.battery)
        m.holding = self.hold_at is not None
        self.state_pub.publish(m)

    def publish_map_pose(self, pos, stamp):
        sp = PoseStamped()
        sp.header.stamp = stamp
        sp.header.frame_id = self.frame.frame_id
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = (float(v) for v in pos)
        sp.pose.orientation.w = 1.0
        self.map_pub.publish(sp)
        if not self.map_logged:
            self.map_logged = True
            self.get_logger().info(f'map position ({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) m '
                                   f'in frame "{self.frame.frame_id}"')

    def separation(self, m):
        """(horizontal, vertical) metres to peer m: shared map frame when both have it."""
        pos = self.map_position()
        if pos is not None and m.map_valid:
            return math.hypot(m.map_x - pos[0], m.map_y - pos[1]), abs(m.map_z - pos[2])
        d = ground_distance(self.gps.latitude, self.gps.longitude, m.latitude, m.longitude)
        return d, abs(self.rel_alt() - m.rel_alt)

    def conflict(self):
        """True if a peer with right of way (lower id) is too close in 3-D."""
        if self.gps is None:
            return False
        for m in self.live_peers():
            if m.drone_id > self.id or m.phase not in AIRBORNE:
                continue
            d, dz = self.separation(m)
            if d < self.safe and dz < self.vsafe:
                return True
        return False

    # ---------- state machine ----------
    def _takeoff_accepted(self):
        self.takeoff_ok = True

    def loop(self):
        if self.pose is None:
            return
        x, y, z = self.xyz()

        if self.phase in ('AT_LAYER', 'MISSION', 'RETURN') and 0.0 <= self.battery < self.battery_min:
            self.get_logger().warn(f'battery {self.battery:.0f} %: landing here')
            self.set_phase('LANDING')

        if self.phase == 'BOOT':
            if self.fcu.connected and self.gps is not None and self.gps.status.status >= 0:
                self.home = (x, y, z)
                self.set_phase('READY')

        elif self.phase == 'READY':
            if (self.started and len(self.live_peers()) >= self.n - 1
                    and self.peers_reached('READY')):
                self.set_phase('ARMING')

        elif self.phase == 'ARMING':
            if self.fcu.mode != 'GUIDED':
                self.request_mode('GUIDED')
            elif not self.fcu.armed:
                self.request_arm()
            else:
                self.set_phase('TAKEOFF')

        elif self.phase == 'TAKEOFF':
            if not self.fcu.armed:
                self.takeoff_ok = False
                self.set_phase('ARMING')
            elif not self.takeoff_ok:
                self.request_takeoff(self.layer, self._takeoff_accepted)
            elif self.rel_alt() > self.layer - 0.5:
                self.set_phase('AT_LAYER')

        elif self.phase == 'AT_LAYER':
            self.goto(self.home[0], self.home[1], self.home[2] + self.layer)
            if self.peers_reached('AT_LAYER'):
                self.set_phase('MISSION')

        elif self.phase == 'MISSION':
            if self.conflict():
                if self.hold_at is None:
                    self.get_logger().warn('peer too close: holding')
                    self.hold_at = (x, y, z)
                self.goto(*self.hold_at)
                return
            if self.hold_at is not None:
                self.get_logger().info('clear: resuming')
                self.hold_at = None
            dx, dy = self.route[self.wp]
            if self.goto(self.home[0] + dx, self.home[1] + dy, self.home[2] + self.layer) < self.tol:
                self.get_logger().info(f'waypoint {self.wp + 1}/{len(self.route)}')
                self.wp += 1
                if self.wp == len(self.route):
                    self.set_phase('RETURN')

        elif self.phase == 'RETURN':
            if self.goto(self.home[0], self.home[1], self.home[2] + self.layer) < self.tol:
                self.set_phase('LANDING')

        elif self.phase == 'LANDING':
            if self.fcu.armed:
                self.request_mode('LAND')
            else:
                self.set_phase('LANDED')


def main(args=None):
    rclpy.init(args=args)
    try:
        node = SwarmAgent()
    except SystemExit:
        rclpy.try_shutdown()
        raise
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
