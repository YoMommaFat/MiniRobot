"""MiniRobot arc: ROS 2 jelek -> WebSocket -> böngésző (web_ui).

Az érzelmeken és a beszédjelen túl itt fut a robot állapotgépe is:
a meglévő topikokból rakja össze, mit csinál éppen a robot, és ezt kiírja a kijelzőre.
"""

import asyncio
import glob
import json
import os
import threading

# ROS 2 naplósorok időbélyeg nélkül
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{name}] [{severity}]: {message}"

import rclpy
import websockets
from rai_interfaces.msg import HRIMessage
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# Állapotok: BOOTING, LISTENING, HEARING, TRANSCRIBING, THINKING, SPEAKING, IDLE (üres felirat), ERROR, SLEEPING
# A LISTENING ("Figyelek") kizárólag a /mic_open jelből jön, így a felirat pontosan a mikrofon állapotát mutatja.
# (a kiírt szövegek a web_ui/app.js-ben vannak)


class WebFaceNode(Node):
    def __init__(self):
        super().__init__("face_node")
        with open(os.path.join(BASE_DIR, "robot_config.json"), "r", encoding="utf-8") as f:
            cfg = json.load(f).get("face", {})
        self.ws_host = cfg.get("ws_host", "0.0.0.0")
        self.ws_port = cfg.get("ws_port", 8765)

        self.state = "BOOTING"
        self.sleeping = False
        self.shutdown = False  # SHUTDOWN received: the face keeps showing it
        self.mic_open = None
        self.ws_clients = set()
        self.loop = None
        self.cpu_prev = (0, 0)  # /proc/stat idle and total jiffies at the previous stats request

        self.create_subscription(String, "/cmd_face", self.on_emotion, 10)
        self.create_subscription(Bool, "/robot_mouth", self.on_mouth, 10)
        self.create_subscription(String, "/voice_commands", self.on_voice_command, 10)
        self.create_subscription(HRIMessage, "/from_human", self.on_question, 10)
        self.create_subscription(String, "/robot_state", self.on_robot_state, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/mic_open", self.on_mic_open, latched)
        self.face_pub = self.create_publisher(String, "/cmd_face", 10)  # emotion panel with MOVE on
        self.state_pub = self.create_publisher(String, "/robot_state", 10)  # ébresztés a kijelző gombjáról
        self.boot_timer = self.create_timer(1.0, self.check_ready)

        threading.Thread(target=lambda: asyncio.run(self.run_ws()), daemon=True).start()
        self.get_logger().info(f"WebFace Node started! Waiting for Chromium browser connection on port {self.ws_port}...")

    # --- Állapotgép ---

    def set_state(self, state: str, force: bool = False):
        if state == self.state and not force:
            return
        if self.shutdown and state != "SHUTDOWN":  # nothing overrides the shutdown
            return
        self.state = state
        self.get_logger().info(f"State: {state}")
        self.broadcast({"type": "state", "value": state})

    def check_ready(self):
        """Ébredezek -> Figyelek, ha az ASR, az agent és a TTS is felállt."""
        asr_ready = self.mic_open is not None                         # az ASR már közzétette a mikrofon állapotát
        agent_ready = self.count_subscribers("/from_human") >= 2      # az agent és ez a node
        tts_ready = self.count_subscribers("/to_human") >= 1          # a TTS betöltötte a hangmodellt
        if asr_ready and agent_ready and tts_ready:
            self.boot_timer.cancel()
            self.set_state("LISTENING" if self.mic_open else "IDLE")

    def on_mic_open(self, msg: Bool):
        self.mic_open = msg.data
        if msg.data and self.state != "BOOTING" and not self.sleeping:
            self.set_state("LISTENING")

    def on_voice_command(self, msg: String):
        if self.sleeping:
            return
        if msg.data == "pause":     # az ASR beszédet hall (felvétel közben folyamatosan jön)
            self.set_state("HEARING")
        elif msg.data == "stop":    # vége a felvételnek, indul az átírás
            self.set_state("TRANSCRIBING")

    def on_question(self, msg: HRIMessage):
        if self.sleeping:
            return
        text = msg.text.strip()
        if not text:  # zaj volt: a "Figyelek" a mikrofon visszakapcsolásakor jön
            return
        self.broadcast({"type": "user_text", "value": text})
        self.set_state("THINKING")

    def on_mouth(self, msg: Bool):
        self.broadcast({"type": "speaking", "value": msg.data})
        if self.sleeping:
            if not msg.data:  # az elköszönés végén újra küldjük, hogy az arc alvó legyen
                self.set_state("SLEEPING", force=True)
            return
        if msg.data:
            if self.state != "ERROR":   # a hibaüzenet alatt a hiba felirat marad
                self.set_state("SPEAKING")
        else:
            self.set_state("IDLE")  # a felirat eltűnik; a "Figyelek" a mikrofon visszakapcsolásakor jön

    def on_robot_state(self, msg: String):
        if msg.data == "SLEEPING":
            self.sleeping = True
            self.set_state("SLEEPING")
        elif msg.data == "AWAKE":
            self.sleeping = False  # a "Figyelek" a mikrofon visszakapcsolásakor jön
        elif msg.data == "SHUTDOWN":
            self.shutdown = True
            self.set_state("SHUTDOWN")
        else:
            self.set_state(msg.data)

    def wake_up(self):
        msg = String()
        msg.data = "AWAKE"
        self.state_pub.publish(msg)

    def go_to_sleep(self):
        msg = String()
        msg.data = "SLEEPING"
        self.state_pub.publish(msg)

    def on_emotion(self, msg: String):
        self.get_logger().info(f"Emotion command received: {msg.data}")
        self.broadcast({"type": "emotion", "value": msg.data})

    # --- WebSocket (saját szálon, asyncio) ---

    def broadcast(self, data: dict):
        if self.loop is not None:
            asyncio.run_coroutine_threadsafe(self.send_to_all(json.dumps(data)), self.loop)

    async def send_to_all(self, message: str):
        for client in list(self.ws_clients):
            try:
                await client.send(message)
            except Exception:
                self.ws_clients.discard(client)

    async def ws_handler(self, websocket):
        self.get_logger().info("Browser display connected successfully!")
        self.ws_clients.add(websocket)
        try:
            await websocket.send(json.dumps({"type": "state", "value": self.state}))
            async for message in websocket:
                data = json.loads(message)
                kind = data.get("type")
                if kind == "wake":  # az Ébredj gomb, a konzol ÉBRESZTÉS gombja
                    self.wake_up()
                elif kind == "sleep":  # a konzol ALTATÁS gombja
                    self.go_to_sleep()
                elif kind == "emotion" and isinstance(data.get("value"), str):  # emotion panel, MOVE on: like the agent
                    msg = String()
                    msg.data = data["value"]
                    self.face_pub.publish(msg)
                elif kind == "stats":  # open console: CPU, temperature, fan; answered to this browser only
                    await websocket.send(json.dumps({"type": "stats", **self.read_stats()}))
        except Exception:
            pass
        finally:
            self.ws_clients.discard(websocket)
            self.get_logger().info("Browser display disconnected from server.")

    def read_stats(self) -> dict:
        """CPU load since the previous request (%), SoC temperature (°C), fan PWM (%)."""
        with open("/proc/stat") as f:
            t = [int(x) for x in f.readline().split()[1:9]]
        idle, total = t[3] + t[4], sum(t)
        d_idle, d_total = idle - self.cpu_prev[0], total - self.cpu_prev[1]
        self.cpu_prev = (idle, total)
        cpu = round(100 * (d_total - d_idle) / d_total) if d_total > 0 else None
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            temp = round(int(f.read()) / 1000)
        fan = None
        for path in glob.glob("/sys/devices/platform/cooling_fan/hwmon/hwmon*/pwm1"):
            with open(path) as f:
                fan = round(int(f.read()) * 100 / 255)
        return {"cpu": cpu, "temp": temp, "fan": fan}

    async def run_ws(self):
        self.loop = asyncio.get_running_loop()
        async with websockets.serve(self.ws_handler, self.ws_host, self.ws_port):
            await asyncio.Future()  # örökké fut


def main(args=None):
    rclpy.init(args=args)
    node = WebFaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
