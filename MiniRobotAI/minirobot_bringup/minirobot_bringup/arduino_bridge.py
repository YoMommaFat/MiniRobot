import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, ColorRGBA, Empty, String, UInt8
from tf2_ros import TransformBroadcaster
import serial
import json
import os
import subprocess
import threading
import time
import math

class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        
        # --- Kinematic Parameters ---
        self.wheel_radius = 0.020        # 20mm
        self.wheel_separation = 0.092    # 92mm
        self.ticks_per_rev = 2772.0       # 4x dekódolás: 7 PPR x 4 él x 99,002 áttétel
        self.max_wheel_mms = 250           # a firmware ennél nagyobb kereksebesség-parancsot nem fogad el
        
        # --- Serial Config ---
        self.declare_parameter('serial_port', '/dev/ttyAMA0') 
        self.declare_parameter('baud_rate', 115200)
        
        self.WRITE_TIMEOUT = 0.5  # s: a serial write that takes longer is reported as a stall
        self.RX_TIMEOUT = 2.0     # s: no message from the Arduino for this long is reported
        self.write_failing = False  # a write error is logged once, then its recovery
        self.last_rx = None         # time of the last valid message from the Arduino
        self.rx_missing = False

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        
        try:
            # write_timeout: a stalled UART raises an error instead of blocking the node forever
            self.ser = serial.Serial(port, baud, timeout=0.1, write_timeout=self.WRITE_TIMEOUT)
            self.get_logger().info(f"Connected to Arduino on {port}")
        except Exception as e:
            self.get_logger().error(f"Serial connection failed: {e}")
            self.ser = None

        # --- ROS 2 Interfaces ---
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        # Manual control (web UI) wins: automatic /cmd_vel and LED commands are ignored for MANUAL_HOLD s after it
        self.MANUAL_HOLD = 5.0
        self.manual_at = -self.MANUAL_HOLD
        self.create_subscription(Twist, '/cmd_vel_manual', lambda msg: self.cmd_vel_callback(msg, manual=True), 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        # odom -> base_link TF, the same pose as /odom; off by default (robot_config.json bridge.publish_tf)
        self.tf_broadcaster = TransformBroadcaster(self) if self.load_publish_tf() else None
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.sensor_pub = self.create_publisher(String, '/arduino_sensors', 10)
        self.sensors = {}  # telemetry of the current cycle, published at its last line (stat)
        # RGB LED-ek (a színkomponensek 0..1 között, az alfát nem használjuk)
        self.create_subscription(ColorRGBA, '/led', lambda msg: self.set_led("led", msg), 10)  # both LEDs
        self.create_subscription(ColorRGBA, '/led_left', lambda msg: self.set_led("ledL", msg), 10)
        self.create_subscription(ColorRGBA, '/led_right', lambda msg: self.set_led("ledR", msg), 10)
        self.create_subscription(ColorRGBA, '/led_manual', lambda msg: self.set_led("led", msg, manual=True), 10)
        self.create_subscription(ColorRGBA, '/led_left_manual', lambda msg: self.set_led("ledL", msg, manual=True), 10)
        self.create_subscription(ColorRGBA, '/led_right_manual', lambda msg: self.set_led("ledR", msg, manual=True), 10)
        # Motor Assist mód: 0 = OFF, 1 = BUMP, 2 = CLIFF, 3 = ALL (a firmware a stat üzenetben jelzi vissza)
        self.create_subscription(UInt8, '/motor_assist', lambda msg: self.send_json({"cmd": "assist", "val": msg.data}), 10)
        # Shutdown: from the Pi (AI tool, web UI) via /system_shutdown, or from the firmware (button) via its pdn message
        self.SHUTDOWN_MS = 30000   # the firmware cuts the power this long after the pdn
        self.POWEROFF_DELAY = 8.0  # s between SHUTDOWN and poweroff: the goodbye can still be spoken
        self.shutting_down = False
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.create_subscription(Empty, '/system_shutdown', lambda msg: self.begin_shutdown(from_pi=True), 10)
        # E-STOP: latched in the firmware; resent while the stat message reports a different state
        self.estop_req = None  # last requested state; None after start: the firmware state is kept
        self.create_subscription(Bool, '/estop', lambda msg: self.set_estop(msg.data), 10)
        
        # The Arduino empties its 64-byte RX buffer only every 16 ms and strip.show() blocks interrupts: keep a gap between messages
        self.SEND_GAP = 0.05
        self.send_ok_at = 0.0

        # Motorparancs: 200 ms-onként újraküldjük (a firmware 500 ms csend után megállítja a motorokat),
        # és 0 lesz, ha 500 ms-ig nem jön /cmd_vel (lefagyott böngésző, megszakadt WiFi)
        self.last_mot = [0, 0]
        self.last_cmd_vel = 0.0
        self.create_timer(0.2, self.resend_mot)

        # --- Odometry state (pose since the bridge started) ---
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_ticks = None   # previous [left, right] encoder counts
        self.last_enc_time = 0.0
        
        self.create_timer(1.0, self.check_rx)

        # Start background thread for reading serial data
        if self.ser:
            self.read_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
            self.read_thread.start()

    def load_publish_tf(self):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "robot_config.json")
        try:
            with open(path, encoding="utf-8") as f:
                return bool(json.load(f).get("bridge", {}).get("publish_tf", False))
        except (OSError, ValueError) as e:
            self.get_logger().warn(f"robot_config.json not read ({e}): no TF")
            return False

    def manual_gate(self, manual):
        """True if the command may pass: manual always, automatic only outside the manual hold."""
        now = time.monotonic()
        if manual:
            self.manual_at = now
            return True
        return now - self.manual_at >= self.MANUAL_HOLD

    def cmd_vel_callback(self, msg, manual=False):
        """
        Converts Linear/Angular velocity to Left/Right wheel speed in mm/s [-250, 250]
        """
        if not self.manual_gate(manual):
            return
        v = msg.linear.x
        w = msg.angular.z
        
        # 1. Calculate individual wheel velocities (m/s)
        v_left = v - (w * self.wheel_separation / 2.0)
        v_right = v + (w * self.wheel_separation / 2.0)
        
        # 2. m/s -> mm/s, constrained to the firmware limit
        mms_l = max(min(int(v_left * 1000), self.max_wheel_mms), -self.max_wheel_mms)
        mms_r = max(min(int(v_right * 1000), self.max_wheel_mms), -self.max_wheel_mms)

        # 3. Sent at once: the sources already send at most every SEND_GAP
        self.last_mot = [mms_l, mms_r]
        self.last_cmd_vel = time.monotonic()
        self.send_json({"cmd": "mot", "val": self.last_mot})

    def resend_mot(self):
        if time.monotonic() - self.last_cmd_vel > 0.5:
            self.last_mot = [0, 0]
        self.send_json({"cmd": "mot", "val": self.last_mot})

    def set_led(self, cmd, msg, manual=False):
        """ColorRGBA -> a firmware 24 bites 0xRRGGBB színe."""
        if not self.manual_gate(manual):
            return
        r, g, b = (max(0, min(255, round(c * 255))) for c in (msg.r, msg.g, msg.b))
        self.send_json({"cmd": cmd, "val": (r << 16) | (g << 8) | b})

    def send_json(self, data):
        wait = self.send_ok_at - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        self.send_ok_at = time.monotonic() + self.SEND_GAP
        if self.ser and self.ser.is_open:
            try:
                line = json.dumps(data, separators=(',', ':')) + "\n"  # no spaces: shorter message
                self.ser.write(line.encode('utf-8'))
                if self.write_failing:
                    self.write_failing = False
                    self.get_logger().info("Serial write recovered")
            except Exception as e:
                if not self.write_failing:
                    self.write_failing = True
                    self.get_logger().error(f"Serial write failed (Pi -> Arduino stalled?): {e}")

    def serial_read_loop(self):
        """
        Continuously reads JSON from Arduino and publishes to ROS topics
        """
        while rclpy.ok():
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()  # waits for data, at most the port timeout
            if not line: continue
            try:
                data = json.loads(line)
                self.last_rx = time.monotonic()
                cmd = data.get("cmd")
                val = data.get("val")

                if cmd == "pdn":
                    self.begin_shutdown(from_pi=False)
                elif cmd == "pwr":
                    self.publish_battery(val)
                elif cmd == "enc":
                    self.process_odometry(val)
                elif cmd == "stat" and self.estop_req is not None and len(val) > 2 and bool(val[2]) != self.estop_req:
                    self.send_json({"cmd": "estop", "val": int(self.estop_req)})  # lost or not yet applied

                if cmd in ("enc", "cliff", "bump", "dist", "pwr", "stat"):
                    self.sensors[cmd] = val
                if cmd == "stat":  # last line of a telemetry cycle: one message with all its values
                    msg = String()
                    msg.data = json.dumps(self.sensors)
                    self.sensor_pub.publish(msg)
                    self.sensors = {}
            except Exception:
                pass  # malformed line

    def set_estop(self, active):
        self.get_logger().info(f"E-STOP {'on' if active else 'released'}")
        self.estop_req = bool(active)
        self.send_json({"cmd": "estop", "val": int(active)})

    def check_rx(self):
        """Reports when the Arduino stops sending (and when it resumes)."""
        if self.last_rx is None:
            return
        missing = time.monotonic() - self.last_rx > self.RX_TIMEOUT
        if missing and not self.rx_missing:
            self.get_logger().error(f"No data from the Arduino for {self.RX_TIMEOUT:.0f} s")
        elif self.rx_missing and not missing:
            self.get_logger().info("Arduino data resumed")
        self.rx_missing = missing

    def begin_shutdown(self, from_pi):
        """Common shutdown: firmware power-off countdown, SHUTDOWN state, then OS poweroff."""
        if self.shutting_down:
            return
        self.shutting_down = True
        self.get_logger().info(f"Shutdown requested ({'Pi' if from_pi else 'power button'}): poweroff in {self.POWEROFF_DELAY:.0f} s")
        if from_pi:
            self.send_json({"cmd": "pdn", "val": self.SHUTDOWN_MS})
        msg = String()
        msg.data = "SHUTDOWN"
        self.state_pub.publish(msg)
        threading.Timer(self.POWEROFF_DELAY, self.poweroff).start()

    def poweroff(self):
        try:
            subprocess.run(["systemctl", "poweroff"], check=True, timeout=10)
        except Exception as e:
            self.get_logger().error(f"systemctl poweroff failed: {e}")

    def publish_battery(self, val):
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        # Akkumulátor feszültség:
        # V_bat = ADC * (2.56V / 1023) * 6 (mivel 1/6-os feszosztó van az OPAMP előtt)
        msg.voltage = float(val[0]) * (2.56 / 1023.0) * 6.0
        self.battery_pub.publish(msg)

    def process_odometry(self, val):
        now = time.monotonic()
        if self.last_ticks is None:
            self.last_ticks, self.last_enc_time = val, now
            return
        d_l = val[0] - self.last_ticks[0]
        d_r = val[1] - self.last_ticks[1]
        dt = now - self.last_enc_time
        self.last_ticks, self.last_enc_time = val, now
        # Arduino reset (counters restart from 0) or a lost gap: skip, the pose stays
        if abs(d_l) > 2000 or abs(d_r) > 2000 or dt <= 0.0:
            return

        m_per_tick = 2.0 * math.pi * self.wheel_radius / self.ticks_per_rev
        ds = (d_l + d_r) / 2.0 * m_per_tick                            # distance of the centre, m
        dth = (d_r - d_l) * m_per_tick / self.wheel_separation         # rotation, rad (left positive)
        self.x += ds * math.cos(self.th + dth / 2.0)                   # midpoint heading of the arc
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))  # -pi..pi

        stamp = self.get_clock().now().to_msg()
        qz = math.sin(self.th / 2.0)   # yaw as a quaternion
        qw = math.cos(self.th / 2.0)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = ds / dt
        msg.twist.twist.angular.z = dth / dt
        self.odom_pub.publish(msg)

        if self.tf_broadcaster is None:
            return
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
