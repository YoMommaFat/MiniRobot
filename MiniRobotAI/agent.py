"""MiniRobot agy: kérdés a /from_human topikon -> Gemini (RAI ReAct ágens) -> válasz a /to_human topikra."""

import json
import os
import queue
import random
import threading

# ROS 2 naplósorok időbélyeg nélkül
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{name}] [{severity}]: {message}"

import rclpy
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
from rclpy.logging import get_logger
from std_msgs.msg import String

from latency_log import mark

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
ERROR_REPLY = "[SORRY] Most nem tudok válaszolni, nem érem el a felhőt."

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

        self.agent = create_react_runnable(
            tools=[go_to_sleep],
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
        self.node.create_subscription(String, "/robot_state", self.on_robot_state, 10)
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
        self.state["messages"].append(message.to_langchain())
        try:
            mark("llm_request")
            self.state = self.agent.invoke(
                self.state, config=RunnableConfig(callbacks=[self.callback_handler])
            )
        except Exception as e:
            self.log.error(f"LLM error: {e}")
            self.state["messages"].pop()  # a megválaszolatlan kérdés ne maradjon az emlékben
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
