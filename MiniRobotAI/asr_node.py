import io
import os
import json
import time
import numpy as np
from openai import RateLimitError
import rclpy
import threading
from rclpy.node import Node
from rclpy.logging import get_logger
from rclpy.qos import DurabilityPolicy, QoSProfile
from rai_interfaces.msg import HRIMessage
from std_msgs.msg import Bool, String
from rai.communication.ros2 import ROS2Context
from rai_s2s.asr.agents.asr_agent import SpeechRecognitionAgent
from rai_s2s.asr.models import SileroVAD
from rai_s2s.asr.models.open_ai_whisper import OpenAIWhisper
from rai_s2s.sound_device import SoundDeviceConfig
from scipy.io import wavfile
from latency_log import mark

# Remove ROS 2 UNIX timestamps from terminal output globally
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{name}] [{severity}]: {message}"


# VAD Wrapper that can block voice detection
class MuteableVAD:
    def __init__(self, real_vad):
        self.real_vad = real_vad
        self.is_muted = False
        self._was_speech = False
        self.last_speech = None  # az utolsó beszédet tartalmazó keret ideje (válaszidő-méréshez)
        self.last_block = None   # time of the last microphone block (the VAD sees every block)
    
    def __call__(self, audio_data, input_parameters):
        self.last_block = time.monotonic()
        if self.is_muted:
            self._was_speech = False
            return False, {}
            
        is_speech, info = self.real_vad(audio_data, input_parameters)
        if is_speech:
            self.last_speech = time.monotonic()

        # State change detection for visual feedback
        if is_speech and not self._was_speech:
            get_logger('asr_node').info("Voice detected! Continuous recording started...")
            self._was_speech = True
        elif not is_speech and self._was_speech:
            self._was_speech = False
            
        return is_speech, info
        
    def reset(self):
        self._was_speech = False
        self.real_vad.reset()

ASR_ERROR_REPLY = "[SORRY] Most nem hallom, mit mondasz, nem érem el a leiratozót."
ASR_LIMIT_REPLY = "[SORRY] Elfogyott a leiratozási keretem, egy darabig nem hallom, mit mondasz."
ASR_LOG_PATH = os.path.expanduser("~/minirobot_asr.log")  # debug.asr_log: one tab-separated line per segment


# A RAI OpenAIWhisper 32 bites lebegőpontos WAV-ot küld, pedig a mikrofon 16 bites: ez kétszer akkora
# feltöltés, plusz információ nélkül. Itt a 16 bites mintákat változatlanul küldjük.
# Ha a Groq hibát ad (keret, hálózat), az on_error jelzi, és üres leiratot adunk vissza:
# a RAI leiratozó szála így nem omlik össze.
class Int16Whisper(OpenAIWhisper):
    on_error = None
    log_path = None  # set when debug.asr_log is on
    no_speech_max = 0.2   # hallucination filter, from robot_config.json (asr.no_speech_max, asr.logprob_min)
    logprob_min = -0.6

    def transcribe(self, data):
        try:
            with io.BytesIO() as wav:
                wavfile.write(wav, self.sample_rate, data.astype(np.int16, copy=False))
                wav.seek(0)
                wav.name = "speech.wav"
                response = self.model(file=wav, language=self.language, response_format="verbose_json")
        except Exception as e:
            get_logger('asr_node').error(f"Transcription failed: {e}")
            if self.on_error is not None:
                self.on_error(ASR_LIMIT_REPLY if isinstance(e, RateLimitError) else ASR_ERROR_REPLY)
            return ""
        segs = response.segments or []
        kept = [s.no_speech_prob <= self.no_speech_max and s.avg_logprob >= self.logprob_min for s in segs]
        # Each segment followed by its no_speech_prob / avg_logprob; dropped ones are marked
        shown = " ".join(f"{s.text.strip()} [{s.no_speech_prob:.2f}/{s.avg_logprob:.2f}{'' if k else ' dropped'}]"
                         for s, k in zip(segs, kept))
        get_logger('asr_node').info(f"Transcript: {shown}")
        if self.log_path is not None:
            stamp = time.strftime("%Y-%m-%d %H:%M:%S")
            with open(self.log_path, "a", encoding="utf-8") as f:
                for s, k in zip(segs, kept):
                    f.write(f"{stamp}\t{s.no_speech_prob:.2f}\t{s.avg_logprob:.2f}\t{'ok' if k else 'drop'}\t{s.text.strip()}\n")
        # Empty when every segment is dropped: the microphone reopens as for an empty transcript
        return " ".join(s.text.strip() for s, k in zip(segs, kept) if k)

TURN_TIMEOUT = 30.0  # mp: ha a felvétel lezárulta után ennyi ideig nem jön válasz, a mikrofon visszakapcsol
MIC_TIMEOUT = 3.0    # s without microphone blocks: the capture has stalled

# ROS 2 Node: a mikrofon némítása (váltott beszéd). A mikrofon néma, ha az alábbiak közül legalább egy igaz:
#  - a felvétel lezárult (a RAI "stop" jele): a robot hallotta a kérdést, és a válaszig nem figyel.
#    Visszakapcsol, ha a robot befejezte a beszédet, ha az átírás üres, vagy TURN_TIMEOUT után.
#  - a robot beszél (/robot_speaking)
#  - a robot alszik (/robot_state: SLEEPING ... AWAKE)
# Leiratozási hibánál hibaállapotot jelez (/robot_state: ERROR), és a robot kimondja a hibát; a mikrofon
# a hibaüzenet után kapcsol vissza.
# Minden változáskor közzéteszi a /mic_open jelet (az arc ebből írja ki a "Figyelek" feliratot).
class MuteListenerNode(Node):
    def __init__(self, muteable_vad):
        super().__init__('asr_mute_listener')
        self.muteable_vad = muteable_vad
        self.turn_closed = False
        self.speaking = False
        self.sleeping = False
        self.turn_timer = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # a később induló arc is megkapja
        self.mic_pub = self.create_publisher(Bool, '/mic_open', latched)
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.tts_pub = self.create_publisher(HRIMessage, '/to_human', 10)
        self.error_pending = False  # a hibaüzenet még nem hangzott el: az üres leirat ne kapcsolja vissza a mikrofont
        self.create_subscription(String, '/voice_commands', self.on_voice_command, 10)
        self.create_subscription(HRIMessage, '/from_human', self.on_question, 10)
        self.create_subscription(Bool, '/robot_speaking', self.on_speaking, 10)
        self.create_subscription(String, '/robot_state', self.on_robot_state, 10)
        self.mic_open = None
        self.mic_missing = False
        self.create_timer(1.0, self.check_mic)
        self.update()

    def check_mic(self):
        """Reports when the microphone stops delivering audio (and when it resumes)."""
        last = self.muteable_vad.last_block
        if last is None:
            return
        missing = time.monotonic() - last > MIC_TIMEOUT
        if missing and not self.mic_missing:
            self.get_logger().error(f"No audio from the microphone for {MIC_TIMEOUT:.0f} s (sound card stall?)")
        elif self.mic_missing and not missing:
            self.get_logger().info("Microphone audio resumed")
        self.mic_missing = missing

    def on_voice_command(self, msg):
        if msg.data == "stop":  # vége a felvételnek, indul az átírás
            mark("speech_end", t=self.muteable_vad.last_speech)
            mark("grace_end")
            self.set_turn_closed(True)

    def on_question(self, msg):
        mark("transcript", chars=len(msg.text.strip()))
        if not msg.text.strip() and not self.error_pending:  # üres átírás (zaj volt): nem lesz válasz
            self.set_turn_closed(False)

    def on_speaking(self, msg):
        self.speaking = msg.data
        if not msg.data:  # a robot befejezte a beszédet (vagy üres volt a válasz)
            self.error_pending = False
            self.set_turn_closed(False)  # az időzítőt is leállítja
            return
        self.update()

    def on_robot_state(self, msg):
        if msg.data in ("SLEEPING", "SHUTDOWN"):
            self.sleeping = True
        elif msg.data == "AWAKE":
            self.sleeping = False
        self.update()

    def set_turn_closed(self, closed):
        self.turn_closed = closed
        if self.turn_timer is not None:
            self.turn_timer.cancel()
            self.turn_timer = None
        if closed:
            self.turn_timer = self.create_timer(TURN_TIMEOUT, self.on_turn_timeout)
        self.update()

    def on_turn_timeout(self):
        self.get_logger().warning("No answer in time, microphone re-enabled.")
        self.error_pending = False
        self.set_turn_closed(False)

    def report_error(self, reply):
        """Leiratozási hiba (a leiratozó szálából hívódik): hibaállapot és kimondott hibaüzenet."""
        self.error_pending = True
        state = String()
        state.data = "ERROR"
        self.state_pub.publish(state)
        for text, end in ((reply, False), ("", True)):
            msg = HRIMessage()
            msg.text = text
            msg.seq_end = end
            self.tts_pub.publish(msg)

    def update(self):
        muted = self.turn_closed or self.speaking or self.sleeping
        self.muteable_vad.is_muted = muted
        if self.mic_open == (not muted):
            return
        self.mic_open = not muted
        msg = Bool()
        msg.data = self.mic_open
        self.mic_pub.publish(msg)
        if self.sleeping:
            status = "MUTED (Robot sleeping)"
        elif self.speaking:
            status = "MUTED (Robot speaking)"
        elif self.turn_closed:
            status = "MUTED (Waiting for answer)"
        else:
            status = "LISTENING"
        self.get_logger().info(f"Microphone status: {status}")

@ROS2Context()
def main():
    config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "robot_config.json")
    with open(config_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    asr_cfg = cfg.get("asr", {})

    sample_rate = asr_cfg.get("sample_rate", 16000)
    model_name = asr_cfg.get("model_name", "whisper-large-v3")
    language = asr_cfg.get("language", "hu")
    vad_threshold = asr_cfg.get("vad_threshold", 0.4)
    grace_period = asr_cfg.get("grace_period", 1.0)
    device_name = asr_cfg.get("device_name", "default")
    no_speech_max = asr_cfg.get("no_speech_max", 0.2)
    logprob_min = asr_cfg.get("logprob_min", -0.6)

    mic_config = SoundDeviceConfig(
        stream=True,
        channels=1,
        device_name=device_name,
        block_size=1280,
        consumer_sampling_rate=sample_rate,
        dtype="int16",
        device_number=None,
        is_input=True,
        is_output=False,
    )
    
    # CLOUD GROQ API (Lightning fast)
    get_logger('asr_node').info(f"Connecting to Groq API ({model_name}, lang={language})...")
    transcription_model = Int16Whisper(model_name=model_name, sample_rate=sample_rate, language=language)
    transcription_model.no_speech_max = no_speech_max
    transcription_model.logprob_min = logprob_min
    if cfg.get("debug", {}).get("asr_log", False):
        transcription_model.log_path = ASR_LOG_PATH
        get_logger('asr_node').info(f"ASR log on: {ASR_LOG_PATH}")
    
    vad_model = SileroVAD(sample_rate, vad_threshold)
    
    muteable_vad = MuteableVAD(vad_model)

    agent = SpeechRecognitionAgent(
        microphone_config=mic_config,
        ros2_name="minirobot_asr",
        transcription_model=transcription_model,
        vad=muteable_vad,
        grace_period=grace_period
    )
    
    # Start the mute listener Node on a separate thread
    mute_node = MuteListenerNode(muteable_vad)
    transcription_model.on_error = mute_node.report_error
    spin_thread = threading.Thread(target=rclpy.spin, args=(mute_node,))
    spin_thread.daemon = True
    spin_thread.start()
    
    get_logger('asr_node').info("Ears armed! Waiting for speech...")
    
    try:
        agent.run() # Note: this is a non-blocking call, it only starts background threads!
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        get_logger('asr_node').info("Ctrl+C detected. Force killing all threads...")
        os._exit(0)

if __name__ == '__main__':
    main()
