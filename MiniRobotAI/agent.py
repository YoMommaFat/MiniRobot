"""MiniRobot agy: kérdés a /from_human topikon -> Gemini (RAI ReAct ágens) -> válasz a /to_human topikra."""

import json
import math
import os
import queue
import random
import threading

# ROS 2 naplósorok időbélyeg nélkül
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{name}] [{severity}]: {message}"

import rclpy
from langchain_core.messages import HumanMessage
from langchain_core.runnables import RunnableConfig
from langchain_core.tools import tool
from rai.agents import BaseAgent, wait_for_shutdown
from rai.agents.langchain import (
    HRICallbackHandler,
    ReActAgentState,
    create_react_runnable,
)
from rai.communication.ros2 import ROS2Context, ROS2HRIConnector, ROS2HRIMessage
from rai.messages.multimodal import SystemMultimodalMessage
from rai_interfaces.msg import HRIMessage
from nav_msgs.msg import Odometry
from rclpy.logging import get_logger
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Empty, String

from latency_log import mark

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
ERROR_REPLY = "[SORRY] Most nem tudok válaszolni, nem érem el a felhőt."
ASSIST_MODES = ["OFF", "BUMP", "CLIFF", "ALL"]
CLIFF_NAMES = ["BE", "KE", "JE", "BH", "KH", "JH"]

# Ébredéskor ezek közül mond egyet véletlenszerűen (a Gemini nélkül, azonnal)
WAKE_PHRASES = [
    "[SUCCESS] Itt vagyok!",
    "[SUCCESS] Jó reggelt! Miben segíthetek?",
    "[AFFECTION] Szia, már hiányoztál!",
    "[CURIOSITY] Ébren vagyok. Mi újság?",
    "[WINK] Csak szundikáltam egy kicsit.",
    "[SUCCESS] Kipihentem magam, mehetünk!",
    "[CURIOSITY] Hű, mennyi ideig aludtam?",
    "[AFFECTION] De jó, hogy felébresztettél!",
    "[WINK] Álmodtam valami szépet. Na, mit csináljunk?",
    "[SUCCESS] Feltöltődtem. Kérdezz bátran!",
]
SHUTDOWN_PHRASES = [  # goodbye on power button or web UI shutdown
    "[AFFECTION] Most pihenek egy nagyot.",
    "[WINK] Kikapcsolok, de hamarosan találkozunk!",
    "[AFFECTION] Köszönöm a mai napot!",
    "[SUCCESS] Mindent elraktam, mehetek aludni.",
    "[WINK] Egy kis szünet, aztán folytatjuk!",
]


def load_system_prompt() -> str:
    with open(os.path.join(BASE_DIR, "robot_prompt.json"), "r", encoding="utf-8") as f:
        raw = json.load(f).get("system_prompt", "")
    return "\n".join(raw) if isinstance(raw, list) else str(raw)


class TextOnlyHRICallbackHandler(HRICallbackHandler):
    """A Gemini a tokent néha tartalomblokkok listájaként küldi; a /to_human csak szöveget fogad.
    Közben a válaszidő-mérés pontjait is naplózza (egy kérdésnél tool-hívás esetén több Gemini-kör is lehet)."""

    _awaiting_first_token = False

    def on_llm_start(self, *args, **kwargs):
        mark("llm_start")
        self._awaiting_first_token = True
        return super().on_llm_start(*args, **kwargs)

    def on_llm_new_token(self, token, **kwargs):
        if isinstance(token, list):
            token = "".join(b.get("text", "") for b in token if isinstance(b, dict))
        elif not isinstance(token, str):
            token = str(token)
        if self._awaiting_first_token and token.strip():
            mark("llm_first_token")
            self._awaiting_first_token = False
        return super().on_llm_new_token(token, **kwargs)

    def on_llm_end(self, response, **kwargs):
        mark("llm_end", **_token_usage(response))
        return super().on_llm_end(response, **kwargs)


def _token_usage(response) -> dict:
    """Token-számok a Gemini válaszából (gondolkodás = reasoning_tokens), ha a LangChain átadja."""
    try:
        usage = response.generations[0][0].message.usage_metadata or {}
    except (AttributeError, IndexError, TypeError):
        return {}
    return {
        "input_tokens": usage.get("input_tokens"),
        "output_tokens": usage.get("output_tokens"),
        "reasoning_tokens": (usage.get("output_token_details") or {}).get("reasoning"),
    }


class MiniRobotAgent(BaseAgent):
    def __init__(self):
        super().__init__()
        self.log = get_logger("agent")

        self.hri_connector = ROS2HRIConnector()

        @tool
        def go_to_sleep() -> str:
            """Elalszol: nem hallasz semmit, amíg valaki meg nem nyomja az Ébredj gombot a kijelződön.
            Akkor hívd, ha a felhasználó azt kéri, hogy aludj, pihenj vagy ne figyelj rá."""
            self._publish_string(self.state_pub, "SLEEPING")
            return "Elaludtál. Köszönj el röviden, és mondd, hogy a gombbal lehet felébreszteni."

        @tool
        def shutdown_robot() -> str:
            """Leállítod és kikapcsolod a robotot (a Raspberry Pi-t és az áramellátást). Nem vonható vissza.
            Csak akkor hívd, ha a felhasználó kifejezetten kéri, hogy kapcsolj ki vagy állj le teljesen (nem alvás)."""
            self.shutdown_by_tool = True
            self.shutdown_pub.publish(Empty())
            return "A leállítás elindult, néhány másodperc múlva kikapcsolsz. Köszönj el röviden."

        @tool
        def turn(degrees: float) -> str:
            """Elfordulsz helyben. degrees: fok, balra pozitív, jobbra negatív, legfeljebb ±180.
            Akkor hívd, ha a felhasználó kéri, hogy fordulj, vagy ha oda kell fordulnod valamihez."""
            self._publish_string(self.motion_pub, json.dumps({"turn": degrees}))
            return f"Elindultál: {degrees:.0f} fokos fordulat."

        @tool
        def move(centimeters: float) -> str:
            """Egyenesen mozogsz. centimeters: előre pozitív, hátra negatív, legfeljebb ±50.
            Akkor hívd, ha a felhasználó kéri, hogy gyere, menj vagy hátrálj."""
            self._publish_string(self.motion_pub, json.dumps({"move": centimeters}))
            return f"Elindultál: {centimeters:.0f} cm."

        @tool
        def stop() -> str:
            """Azonnal megállsz. Akkor hívd, ha a felhasználó azt mondja, állj meg."""
            self._publish_string(self.motion_pub, json.dumps({"stop": True}))
            return "Megálltál."

        @tool
        def set_led(left: str, right: str) -> str:
            """Beállítod a két fedélzeti LED színét, csak ha a felhasználó kéri.
            left, right: angol színnév (off, white, red, green, blue, cyan, yellow, orange, purple, hotpink) vagy #RRGGBB.
            Ezután a LED-ek nem követik az érzelmeidet, amíg a led_auto eszközt meg nem hívod."""
            self._publish_string(self.led_pub, json.dumps({"left": left, "right": right}))
            return "A LED-ek színe beállítva, kézi módban vannak."

        @tool
        def led_auto() -> str:
            """A LED-ek újra az érzelmeidet követik. Akkor hívd, ha a felhasználó ezt kéri."""
            self._publish_string(self.led_pub, json.dumps({"auto": True}))
            return "A LED-ek újra automatikusan követik az érzelmeidet."

        self.agent = create_react_runnable(
            tools=[go_to_sleep, shutdown_robot, turn, move, stop, set_led, led_auto],
            system_prompt=SystemMultimodalMessage(content=load_system_prompt()),
        )
        self.state = ReActAgentState(messages=[])
        self.callback_handler = TextOnlyHRICallbackHandler(
            connectors={"/to_human": self.hri_connector}
        )

        # Saját jelek: arc (THINKING), hibaállapot és a válasz vége (seq_end) a TTS-nek
        self.node = rclpy.create_node("agent_signals")
        self.face_pub = self.node.create_publisher(String, "/cmd_face", 10)
        self.state_pub = self.node.create_publisher(String, "/robot_state", 10)
        self.tts_pub = self.node.create_publisher(HRIMessage, "/to_human", 10)
        self.motion_pub = self.node.create_publisher(String, "/cmd_motion", 10)
        self.led_pub = self.node.create_publisher(String, "/cmd_led", 10)
        self.shutdown_pub = self.node.create_publisher(Empty, "/system_shutdown", 10)
        self.shutdown_by_tool = False  # the goodbye then comes from the agent's own reply
        self.node.create_subscription(String, "/robot_state", self.on_robot_state, 10)
        # Latest body state for the status line
        self.body = {}
        self.node.create_subscription(String, "/arduino_sensors", self.on_sensors, 10)
        self.node.create_subscription(BatteryState, "/battery_state", self.on_battery, 10)
        self.node.create_subscription(Odometry, "/odom", self.on_odom, 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

        # A RAI a bejövő üzeneteket több szálon adja át, ezért egy sorba tesszük őket,
        # és egyetlen saját szál válaszol rájuk sorban. (Váltott beszédnél egyszerre csak egy kérdés jön.)
        self._questions = queue.Queue()
        threading.Thread(target=self._worker_loop, daemon=True).start()

        self.hri_connector.register_callback("/from_human", self.on_question)
        self.log.info("Agent node started successfully. Waiting for questions on /from_human!")

    def on_robot_state(self, msg: String):
        if msg.data == "AWAKE":  # az Ébredj gomb megnyomása
            self._publish_tts(random.choice(WAKE_PHRASES))
            self._publish_tts("", seq_end=True)
        elif msg.data == "SHUTDOWN" and not self.shutdown_by_tool:  # power button or web UI
            self._publish_tts(random.choice(SHUTDOWN_PHRASES))
            self._publish_tts("", seq_end=True)

    def on_sensors(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.body[data["type"]] = data["val"]
        except (json.JSONDecodeError, KeyError, TypeError):
            pass

    def on_battery(self, msg: BatteryState):
        self.body["voltage"] = msg.voltage

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.body["pose"] = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                             math.degrees(2.0 * math.atan2(q.z, q.w)))

    def _status_line(self) -> str:
        """Short body state for the current request only."""
        b = self.body
        parts = []
        if "voltage" in b:
            parts.append(f"akku {b['voltage']:.1f} V".replace(".", ","))
        if "bump" in b:
            sides = [n for n, v in zip(("bal", "jobb"), b["bump"]) if v == 0]  # raw level: 0 = pressed (BUMP_ACTIVE LOW)
            parts.append("ütköző: " + (", ".join(sides) or "–"))
        if "cliff" in b:
            parts.append("szakadék: " + ", ".join(f"{n} {v}" for n, v in zip(CLIFF_NAMES, b["cliff"])))
        if "stat" in b:
            assist, fault = b["stat"][0], b["stat"][1]
            parts.append("Assist: " + (ASSIST_MODES[assist] if 0 <= assist < 4 else str(assist)))
            sides = [n for bit, n in ((1, "bal"), (2, "jobb")) if fault & bit]
            parts.append("hiba: " + (", ".join(sides) or "–"))
            if len(b["stat"]) > 2 and b["stat"][2]:
                parts.append("E-STOP aktív")
        if "pose" in b:
            x, y, th = b["pose"]
            parts.append(f"x {x:.2f} m, y {y:.2f} m, θ {th:.0f}°".replace(".", ","))
        return "[" + " | ".join(parts) + "]" if parts else "[testállapot nem érhető el]"

    def on_question(self, message: ROS2HRIMessage):
        mark("question_received")
        if (message.text or "").strip():  # üres: a Whisper nem talált beszédet
            self._questions.put(message)

    def _worker_loop(self):
        while True:
            self._answer(self._questions.get())

    def _answer(self, message: ROS2HRIMessage):
        self.log.info(f"USER: {message.text.strip()}")
        self._publish_string(self.face_pub, "THINKING")
        # The status line goes only into this request; the memory keeps the plain question
        status = self._status_line()
        self.log.info(f"STATUS: {status}")
        n = len(self.state["messages"])
        request = {**self.state, "messages": self.state["messages"]
                   + [HumanMessage(content=f"{status}\n{message.text.strip()}")]}
        try:
            mark("llm_request")
            result = self.agent.invoke(
                request, config=RunnableConfig(callbacks=[self.callback_handler])
            )
            msgs = list(result["messages"])
            msgs[n] = message.to_langchain()
            self.state = {**result, "messages": msgs}
        except Exception as e:
            self.log.error(f"LLM error: {e}")
            self._publish_string(self.state_pub, "ERROR")
            self._publish_tts(ERROR_REPLY)
        finally:
            # Streamelésnél a RAI nem jelzi a válasz végét, ezt mi küldjük a TTS-nek
            self._publish_tts("", seq_end=True)

    @staticmethod
    def _publish_string(publisher, text: str):
        msg = String()
        msg.data = text
        publisher.publish(msg)

    def _publish_tts(self, text: str, seq_end: bool = False):
        msg = HRIMessage()
        msg.text = text
        msg.seq_end = seq_end
        self.tts_pub.publish(msg)

    def run(self):
        pass

    def stop(self):
        self.hri_connector.shutdown()
        self.node.destroy_node()


@ROS2Context()
def main():
    agent = MiniRobotAgent()
    wait_for_shutdown([agent])


if __name__ == "__main__":
    main()
