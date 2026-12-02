"""Shared MAVROS plumbing for one drone. Every topic is relative, so the
node's namespace (/uav1, /uav2, ...) decides which drone it talks to."""
import math

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from sensor_msgs.msg import BatteryState, NavSatFix


class DroneBase(Node):

    def __init__(self, name):
        super().__init__(name)
        self.fcu = State()
        self.pose = None        # local ENU pose, origin = this drone's home
        self.gps = None         # NavSatFix
        self.battery = -1.0     # percent, -1 = unknown
        self.phase = 'BOOT'

        qos = qos_profile_sensor_data
        self.create_subscription(State, 'mavros/state', self._on_state, qos)
        self.create_subscription(PoseStamped, 'mavros/local_position/pose', self._on_pose, qos)
        self.create_subscription(NavSatFix, 'mavros/global_position/global', self._on_gps, qos)
        self.create_subscription(BatteryState, 'mavros/battery', self._on_battery, qos)
        self.setpoint_pub = self.create_publisher(PoseStamped, 'mavros/setpoint_position/local', 10)
        self.mode_cli = self.create_client(SetMode, 'mavros/set_mode')
        self.arm_cli = self.create_client(CommandBool, 'mavros/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, 'mavros/cmd/takeoff')

        self._busy = False       # one service call in flight at a time
        self._last_try = 0.0

    # ---------- callbacks ----------
    def _on_state(self, msg):
        self.fcu = msg

    def _on_pose(self, msg):
        self.pose = msg

    def _on_gps(self, msg):
        self.gps = msg

    def _on_battery(self, msg):
        if msg.percentage >= 0.0:
            self.battery = msg.percentage * 100.0

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def xyz(self):
        p = self.pose.pose.position
        return p.x, p.y, p.z

    def set_phase(self, phase):
        if phase != self.phase:
            self.get_logger().info(f'{self.phase} -> {phase}')
            self.phase = phase

    def call(self, client, request, what, on_ok=None):
        """Non-blocking service call, retried at most once a second.
        Never use spin_until_future_complete inside a timer: it deadlocks."""
        if self._busy or self.now() - self._last_try < 1.0 or not client.service_is_ready():
            return
        self._busy = True
        self._last_try = self.now()

        def done(future):
            self._busy = False
            try:
                result = future.result()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'{what} failed: {exc}')
                return
            ok = getattr(result, 'mode_sent', None)
            if ok is None:
                ok = getattr(result, 'success', False)
            self.get_logger().info(f'{what}: {"accepted" if ok else "rejected, will retry"}')
            if ok and on_ok:
                on_ok()

        client.call_async(request).add_done_callback(done)

    def request_mode(self, mode):
        if self.fcu.mode != mode:
            self.call(self.mode_cli, SetMode.Request(custom_mode=mode), f'mode {mode}')

    def request_arm(self):
        self.call(self.arm_cli, CommandBool.Request(value=True), 'arm')

    def request_takeoff(self, altitude, on_ok):
        self.call(self.takeoff_cli, CommandTOL.Request(altitude=float(altitude)), 'takeoff', on_ok)

    def goto(self, x, y, z):
        """Send one position setpoint (local ENU, metres); return 3-D distance to it."""
        sp = PoseStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'map'
        sp.pose.position.x = float(x)
        sp.pose.position.y = float(y)
        sp.pose.position.z = float(z)
        sp.pose.orientation.w = 1.0
        self.setpoint_pub.publish(sp)
        cx, cy, cz = self.xyz()
        return math.dist((cx, cy, cz), (x, y, z))
