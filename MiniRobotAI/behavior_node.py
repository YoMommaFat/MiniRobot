"""MiniRobot body language: micro-gestures and LED colours for state codes, agent motion and LED commands."""

import json
import math
import os
import time

# ROS 2 log lines without timestamps
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{name}] [{severity}]: {message}"

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, ColorRGBA, String

LOOP_DT = 0.05             # control loop period (s)
MAX_V = 0.10               # linear speed limit (m/s)
MAX_W = math.radians(90)   # angular speed limit (rad/s)
SLOW = 0.5                 # speed factor of slow gesture segments
K_LIN = 4.0                # linear P gain (1/s)
K_ROT = 4.0                # angular P gain (1/s)
K_HEAD = 3.0               # heading hold gain during linear segments (1/s)
TOL_LIN = 0.004            # linear segment done (m)
TOL_ROT = math.radians(2)  # angular segment done (rad)
SEG_TIMEOUT = 3.0          # a blocked segment is abandoned after this (s)
MANUAL_HOLD = 5.0          # no motion and no LED after a manual command (s)
MAX_TURN = 180             # agent turn limit (deg)
MAX_MOVE = 50              # agent move limit (cm)
SLEEP_DIM = 0.15           # LED brightness while sleeping

COLORS = {
    "off": (0.0, 0.0, 0.0),
    "white": (1.0, 1.0, 1.0),
    "red": (1.0, 0.0, 0.0),
    "green": (0.0, 1.0, 0.0),
    "lime": (0.0, 1.0, 0.0),
    "blue": (0.0, 0.0, 1.0),
    "cyan": (0.0, 1.0, 1.0),
    "yellow": (1.0, 1.0, 0.0),
    "orange": (1.0, 0.5, 0.0),
    "purple": (0.5, 0.0, 1.0),
    "hotpink": (1.0, 0.41, 0.71),
    "dodgerblue": (0.12, 0.56, 1.0),
}

# LED colour of each state code, following web_ui/face.js (THINKING is yellow on the LEDs)
STATE_COLOR = {
    "READY": "cyan", "THINKING": "yellow", "SUCCESS": "lime", "CONFUSED": "cyan",
    "CURIOSITY": "cyan", "OBSERVING": "cyan", "AFFECTION": "hotpink", "WINK": "cyan",
    "SORRY": "cyan", "ALERT": "red",
}

# Gesture segments relative to the base pose: ("rot", deg, speed) or ("lin", cm, speed); all end at the base
GESTURES = {
    "SUCCESS": [("rot", 10, 1), ("rot", -10, 1), ("rot", 10, 1), ("rot", -10, 1), ("rot", 0, 1)],
    "CONFUSED": [("rot", 5, SLOW), ("rot", -5, SLOW), ("rot", 0, SLOW)],
    "CURIOSITY": [("lin", 2, 1), ("lin", 0, 1)],
    "OBSERVING": [("rot", 15, SLOW), ("rot", -15, SLOW), ("rot", 0, SLOW)],
    "AFFECTION": [("lin", 3, 1), ("lin", 0, SLOW)],
    "WINK": [("rot", 8, 1), ("rot", -8, 1), ("rot", 0, 1)],
    "SORRY": [("lin", -2, 1), ("lin", 0, SLOW)],
}


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def parse_color(value) -> tuple | None:
    """Colour name or '#RRGGBB'."""
    if not isinstance(value, str):
        return None
    v = value.strip().lower()
    if v in COLORS:
        return COLORS[v]
    if len(v) == 7 and v[0] == "#":
        try:
            return tuple(int(v[i:i + 2], 16) / 255.0 for i in (1, 3, 5))
        except ValueError:
            return None
    return None


class BehaviorNode(Node):
    def __init__(self):
        super().__init__("behavior_node")
        self.pose = None             # (x, y, theta) from /odom
        self.base = None             # base pose, updated while idle
        self.ref = None              # reference pose of the running sequence
        self.segments = []           # remaining segments of the running sequence
        self.is_gesture = False      # running sequence is a gesture (returns to base)
        self.seg_start = 0.0
        self.sleeping = False
        self.manual_until = 0.0
        self.led_auto = True
        self.led_state = None        # colour name of the current automatic LED state
        self.led_sent = (None, None)
        self.motion_turn = False     # the current question was a motion command: no gestures in its answer
        self.estop = False           # E-STOP reported by the firmware (stat message): no motion

        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.led_pub = self.create_publisher(ColorRGBA, "/led", 10)  # both LEDs
        self.led_left_pub = self.create_publisher(ColorRGBA, "/led_left", 10)
        self.led_right_pub = self.create_publisher(ColorRGBA, "/led_right", 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(String, "/cmd_face", self.on_face, 10)
        self.create_subscription(String, "/robot_state", self.on_robot_state, 10)
        self.create_subscription(Bool, "/mic_open", self.on_mic_open, latched)
        self.create_subscription(String, "/cmd_motion", self.on_motion, 10)
        self.create_subscription(String, "/cmd_led", self.on_led, 10)
        self.create_subscription(Twist, "/cmd_vel_manual", self.on_manual, 10)
        self.create_subscription(String, "/arduino_sensors", self.on_sensors, 10)
        self.create_subscription(ColorRGBA, "/led_manual", self.on_manual, 10)
        self.create_subscription(ColorRGBA, "/led_left_manual", self.on_manual, 10)
        self.create_subscription(ColorRGBA, "/led_right_manual", self.on_manual, 10)

        self.loop_timer = self.create_timer(LOOP_DT, self.loop)  # runs only during a motion: run() starts it
        self.loop_timer.cancel()
        self.get_logger().info("Behavior node started.")

    # --- inputs ---

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, 2.0 * math.atan2(q.z, q.w))
        if not self.segments:
            self.base = self.pose

    def on_face(self, msg: String):
        code = msg.data.strip().upper()
        self.get_logger().info(f"State code: {code}")
        if code == "THINKING":
            self.motion_turn = False  # the agent sends THINKING once at the start of every question
        if code in STATE_COLOR:
            self.set_auto_led(STATE_COLOR[code])
        if code == "ALERT":
            self.cancel()
        elif code in GESTURES:
            self.start_gesture(code)

    def on_robot_state(self, msg: String):
        if msg.data == "SLEEPING":
            self.get_logger().info("Sleeping: no motion")
            self.sleeping = True
            self.cancel()
            self.set_auto_led("dodgerblue")
        elif msg.data == "SHUTDOWN":
            self.get_logger().info("Shutdown: no motion")
            self.sleeping = True  # never cleared: the Pi powers off
            self.cancel()
            self.led_auto = True
            self.set_auto_led("orange")  # like the firmware ring
        elif msg.data == "AWAKE":
            self.get_logger().info("Awake")
            self.sleeping = False
            self.set_auto_led("hotpink")  # the face shows hearts while waking up

    def on_sensors(self, msg: String):
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        val = data.get("stat") if isinstance(data, dict) else None
        if not isinstance(val, list) or len(val) < 3:
            return
        estop = bool(val[2])
        if estop != self.estop:
            self.estop = estop
            self.get_logger().info(f"E-STOP {'on: motion stopped' if estop else 'released'}")
            if estop:
                self.cancel()

    def on_mic_open(self, msg: Bool):
        if msg.data and not self.sleeping:
            self.set_auto_led("cyan")  # the face returns to READY when listening

    def on_motion(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warn(f"Bad /cmd_motion: {msg.data}")
            return
        if not isinstance(cmd, dict):
            return
        if cmd.get("stop"):
            self.get_logger().info("Stop")
            self.cancel()
        elif "turn" in cmd:
            deg = max(-MAX_TURN, min(MAX_TURN, float(cmd["turn"])))
            self.get_logger().info(f"Turn: {deg:.0f} deg")
            self.start_tool([("rot", deg, 1)])
        elif "move" in cmd:
            cm = max(-MAX_MOVE, min(MAX_MOVE, float(cmd["move"])))
            self.get_logger().info(f"Move: {cm:.0f} cm")
            self.start_tool([("lin", cm, 1)])

    def on_led(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warn(f"Bad /cmd_led: {msg.data}")
            return
        if not isinstance(cmd, dict):
            return
        if cmd.get("auto"):
            self.get_logger().info("LED: auto")
            self.led_auto = True
            self.led_sent = (None, None)
            self.update_led()
            return
        left, right = parse_color(cmd.get("left")), parse_color(cmd.get("right"))
        if left is None and right is None:
            self.get_logger().warn(f"Unknown colour in /cmd_led: {msg.data}")
            return
        self.get_logger().info(f"LED: manual {cmd.get('left')} / {cmd.get('right')}")
        self.led_auto = False
        self.send_led(left or self.led_sent[0] or COLORS["off"], right or self.led_sent[1] or COLORS["off"])

    def on_manual(self, _msg):
        if time.monotonic() >= self.manual_until:
            self.get_logger().info(f"Manual control: paused for {MANUAL_HOLD:.0f} s")
        self.manual_until = time.monotonic() + MANUAL_HOLD
        if self.segments:
            self.cancel()

    # --- motion ---

    def start_gesture(self, code: str):
        if self.motion_turn:
            self.get_logger().info("Answer to a motion command: gesture skipped")
            return
        if not self.can_move():
            return
        if not self.is_gesture or not self.segments:
            self.base = self.pose  # after an interrupted agent motion the base is where the robot is now
        self.run(GESTURES[code], self.base, gesture=True)

    def start_tool(self, segments: list):
        self.motion_turn = True
        if not self.can_move():
            return
        self.run(segments, self.pose, gesture=False)

    def can_move(self) -> bool:
        if self.pose is None:
            self.get_logger().warn("No /odom yet: not moving")
        elif self.estop:
            self.get_logger().info("E-STOP active: command ignored")
        elif self.sleeping:
            self.get_logger().info("Sleeping: command ignored")
        elif time.monotonic() < self.manual_until:
            self.get_logger().info("Manual control active: command ignored")
        else:
            return True
        return False

    def run(self, segments: list, ref: tuple, gesture: bool):
        if self.segments:
            self.get_logger().info("Previous motion replaced")
        self.segments = list(segments)
        self.ref = ref
        self.is_gesture = gesture
        self.seg_start = time.monotonic()
        self.loop_timer.reset()

    def cancel(self):
        if self.segments:
            self.get_logger().info("Motion interrupted")
            self.segments = []
            self.publish_vel(0.0, 0.0)

    def loop(self):
        if not self.segments:
            self.loop_timer.cancel()  # idle: no wake-ups until the next run()
            return
        if self.pose is None:
            return
        kind, value, speed = self.segments[0]
        x, y, th = self.pose
        rx, ry, rth = self.ref
        if kind == "rot":
            err = wrap(rth + math.radians(value) - th)
            done = abs(err) < TOL_ROT
            v, w = 0.0, self.clamp(K_ROT * err, MAX_W * speed)
        else:
            progress = (x - rx) * math.cos(rth) + (y - ry) * math.sin(rth)
            err = value / 100.0 - progress
            done = abs(err) < TOL_LIN
            v, w = self.clamp(K_LIN * err, MAX_V * speed), self.clamp(K_HEAD * wrap(rth - th), MAX_W)
        if not done and time.monotonic() - self.seg_start > SEG_TIMEOUT:
            self.get_logger().warn(f"Segment {kind} {value} timed out")
            done = True
        if done:
            self.segments.pop(0)
            self.seg_start = time.monotonic()
            if not self.segments:
                self.get_logger().info("Motion done")
                self.publish_vel(0.0, 0.0)
                return
        self.publish_vel(v, w)

    @staticmethod
    def clamp(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    def publish_vel(self, v: float, w: float):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.cmd_vel_pub.publish(msg)

    # --- LEDs ---

    def set_auto_led(self, name: str):
        self.led_state = name
        self.update_led()

    def update_led(self):
        if not self.led_auto or self.led_state is None or time.monotonic() < self.manual_until:
            return
        rgb = COLORS[self.led_state]
        if self.sleeping:
            rgb = tuple(c * SLEEP_DIM for c in rgb)
        if (rgb, rgb) == self.led_sent:
            return
        self.led_sent = (rgb, rgb)
        self.publish_color(self.led_pub, rgb)

    def send_led(self, left: tuple, right: tuple):
        if (left, right) == self.led_sent:
            return
        self.led_sent = (left, right)
        self.publish_color(self.led_left_pub, left)
        self.publish_color(self.led_right_pub, right)

    @staticmethod
    def publish_color(pub, rgb: tuple):
        msg = ColorRGBA()
        msg.r, msg.g, msg.b = rgb
        msg.a = 1.0
        pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_vel(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
