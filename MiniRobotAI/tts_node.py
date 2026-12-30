"""MiniRobot száj: szöveg a /to_human topikon -> Piper (a memóriában) -> aplay.

Két jelet küld:
- /robot_speaking: a mikrofon némítása. Már a hang előállítása előtt bekapcsol, és csak az utolsó hang után
  (TAIL_SECONDS utócsengéssel) kapcsol ki, így a robot nem hallja vissza magát.
- /robot_mouth: a száj mozgása és a "Beszélek" felirat. Akkor indul, amikor az első hang ténylegesen megszólal.
Egy válasz alatt egyetlen aplay fut, és csak a válasz vége (seq_end) után zárjuk le, amikor kijátszotta a hangot.
"""

import json
import os
import queue
import re
import subprocess
import threading
import time

# ROS 2 naplósorok időbélyeg nélkül
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{name}] [{severity}]: {message}"

import rclpy
from piper_tts import PiperVoice
from rai_interfaces.msg import HRIMessage
from rclpy.node import Node
from std_msgs.msg import Bool, String

from latency_log import mark

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
EMOTION_TAG = re.compile(r"\[([A-Z_]+)\]\s*")
UNFINISHED_TAG = re.compile(r"\[[A-Z_]*$")
SENTENCE_ENDS = ".!?\n"
END_OF_ANSWER = None    # jelölő a mondatsorban: a válasz véget ért
TAIL_SECONDS = 0.5      # utócsengés: ennyit várunk a mikrofon visszakapcsolása előtt (> az ASR 0,4 mp-es előpuffere)
ANSWER_TIMEOUT = 15.0   # biztosíték, ha a válasz vége jel elmaradna
STALL_MARGIN = 3.0      # s past the expected end of the written audio: aplay is stuck (sound card stall)


class TTSNode(Node):
    def __init__(self):
        super().__init__("tts_node")
        with open(os.path.join(BASE_DIR, "robot_config.json"), "r", encoding="utf-8") as f:
            cfg = json.load(f).get("tts", {})
        model = cfg.get("piper_model", "hu_HU-berta-medium.onnx")
        self.audio_device = cfg.get("audio_device", "default")
        self.speaking_delay = cfg.get("speaking_delay", 0.1)

        self.get_logger().info(f"Loading Piper model ({model}) into memory...")
        self.voice = PiperVoice.load(os.path.join(BASE_DIR, model))

        self.speaking_pub = self.create_publisher(Bool, "/robot_speaking", 10)
        self.mouth_pub = self.create_publisher(Bool, "/robot_mouth", 10)
        self.face_pub = self.create_publisher(String, "/cmd_face", 10)
        self.create_subscription(HRIMessage, "/to_human", self.on_text, 10)

        self.buffer = ""
        self.first_sentence_queued = False  # válaszidő-méréshez: a válasz első mondata már a sorban van
        self.sentences = queue.Queue()
        self.speak_timer = None
        self.aplay = None        # the running aplay, for the stall watchdog
        self.audio_end = 0.0     # monotonic time when the audio written so far finishes playing
        self.deadline = None     # set while blocked on aplay: past it, aplay is considered stuck
        threading.Thread(target=self.speaker_loop, daemon=True).start()
        self.create_timer(0.5, self.check_stall)
        self.get_logger().info("Local TTS (Piper) node started. Waiting for text...")

    # --- Szöveg fogadása (ROS szál): érzelemkódok kivágása, mondatokra bontás ---

    def on_text(self, msg: HRIMessage):
        self.buffer += msg.text
        for match in EMOTION_TAG.finditer(self.buffer):
            self.publish_face(match.group(1))
        self.buffer = EMOTION_TAG.sub("", self.buffer)

        if msg.seq_end:
            self.queue_sentence(UNFINISHED_TAG.sub("", self.buffer))
            self.buffer = ""
            self.sentences.put(END_OF_ANSWER)
            self.first_sentence_queued = False
            return

        if UNFINISHED_TAG.search(self.buffer):
            return  # a kód még nem érkezett meg teljesen
        cut = max(self.buffer.rfind(c) for c in SENTENCE_ENDS)
        if cut >= 0:
            self.queue_sentence(self.buffer[: cut + 1])
            self.buffer = self.buffer[cut + 1 :]

    def queue_sentence(self, text: str):
        text = text.strip()
        if text:
            if not self.first_sentence_queued:
                mark("first_sentence", chars=len(text))
                self.first_sentence_queued = True
            self.get_logger().info(f"Readout: {text}")
            self.sentences.put(text)

    # --- Felolvasás (saját szál): egy válasz = egy aplay ---

    def speaker_loop(self):
        aplay = None
        while True:
            try:
                item = self.sentences.get(timeout=ANSWER_TIMEOUT if aplay else None)
            except queue.Empty:
                item = END_OF_ANSWER

            if item is END_OF_ANSWER:
                if aplay is not None:
                    self.finish(aplay)
                    aplay = None
                else:  # üres válasz: a mikrofon visszakapcsolhat, az arc ne ragadjon gondolkodáson
                    self.set_mouth(False)
                    self.set_speaking(False)
                continue

            first = aplay is None
            if first:
                self.set_speaking(True)  # mikrofon némítása, még a hang előtt
                aplay = self.start_aplay()
                self.aplay = aplay
                self.audio_end = time.monotonic()
            try:
                timing = first  # válaszidő-mérés: a válasz első hangja
                if timing:
                    mark("piper_start")
                for chunk in self.voice.synthesize(item):
                    data = chunk.audio_int16_bytes
                    self.audio_end = max(time.monotonic(), self.audio_end) + len(data) / 2 / self.voice.config.sample_rate
                    self.deadline = self.audio_end + STALL_MARGIN
                    aplay.stdin.write(data)
                    self.deadline = None
                    if timing:
                        mark("audio_out", audio_s=round(len(chunk.audio_int16_bytes) / 2 / self.voice.config.sample_rate, 2))
                        timing = False
                aplay.stdin.flush()
                if first:
                    # A száj csak akkor indul, amikor az első mondat hangja már az aplay-nél van
                    # (a szintézis a Pi-n 1-2 mp is lehet), és még a hangkimenet pufferének idejét is kivárja.
                    self.speak_timer = threading.Timer(self.speaking_delay, self.set_mouth, args=(True,))
                    self.speak_timer.start()
            except Exception as e:  # aplay leállt vagy a Piper hibázott: a válasz itt véget ér, a robot ne ragadjon be
                self.get_logger().error(f"Readout failed: {e}")
                self.finish(aplay)
                aplay = None

    def start_aplay(self):
        return subprocess.Popen(
            ["aplay", "-q", "-D", self.audio_device, "-r", str(self.voice.config.sample_rate),
             "-f", "S16_LE", "-t", "raw", "-c", "1"],
            stdin=subprocess.PIPE,
        )

    def finish(self, aplay):
        try:
            aplay.stdin.close()  # az aplay kijátssza a maradékot, aztán kilép
        except (BrokenPipeError, OSError):
            pass
        if self.speak_timer is not None:
            self.speak_timer.join()  # a száj indulása mindenképp a leállása előtt menjen ki
            self.speak_timer = None
        self.deadline = max(time.monotonic(), self.audio_end) + STALL_MARGIN
        aplay.wait()
        self.deadline = None
        self.aplay = None
        self.set_mouth(False)
        time.sleep(TAIL_SECONDS)
        self.set_speaking(False)

    def check_stall(self):
        """Kills a stuck aplay: the speaker thread then finishes the answer and the microphone is released."""
        deadline, aplay = self.deadline, self.aplay
        if deadline is None or aplay is None or time.monotonic() < deadline:
            return
        self.deadline = None
        self.get_logger().error("aplay stuck past the end of the audio (sound card stall?): killed")
        aplay.kill()

    def set_speaking(self, speaking: bool):
        msg = Bool()
        msg.data = speaking
        self.speaking_pub.publish(msg)

    def set_mouth(self, moving: bool):
        msg = Bool()
        msg.data = moving
        self.mouth_pub.publish(msg)

    def publish_face(self, emotion: str):
        msg = String()
        msg.data = emotion
        self.face_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TTSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
