import json
import subprocess
import threading
import time
from collections import deque

import numpy as np
import rclpy
from faster_whisper import WhisperModel
from std_msgs.msg import Empty

from qwen_controller.qwen_client_node import QwenClientNode

RATE = 16000
CHUNK_SEC = 0.03
CHUNK_BYTES = int(RATE * CHUNK_SEC) * 2  # mono int16


class QwenVoiceClientNode(QwenClientNode):
    """Client that takes spoken instructions and runs validated plans without confirmation."""

    def __init__(self):
        super().__init__("qwen_voice_client_node")
        self.mic_source = self.declare_parameter("mic_source", "").value
        self.whisper_model = self.declare_parameter("whisper_model", "small.en").value
        self.whisper_device = self.declare_parameter("whisper_device", "cpu").value
        self.min_threshold = self.declare_parameter("min_threshold", 300.0).value
        self.silence_sec = self.declare_parameter("silence_sec", 0.8).value
        self.wake_word = self.declare_parameter("wake_word", "gemini").value.lower()
        self.speak_responses = self.declare_parameter("speak_responses", True).value
        self.plan_wait_sec = 3.0
        self.plan_time = None
        self.discard_result = False

        self.create_timer(0.1, self.execute_when_ready)
        threading.Thread(target=self.listen, daemon=True).start()

    def read_input(self):
        # Keyboard input is replaced by listen().
        return

    def listen(self):
        compute_type = "int8" if self.whisper_device == "cpu" else "float16"
        self.log_.info(f"Loading whisper model {self.whisper_model} on {self.whisper_device}")
        model = WhisperModel(self.whisper_model, device=self.whisper_device, compute_type=compute_type)

        source = self.mic_source or self.find_bluetooth_source()
        if not source:
            self.log_.warning("No Bluetooth mic found, using the default audio source")

        command = ["parec", "--raw", "--format=s16le", f"--rate={RATE}", "--channels=1", "--latency-msec=30"]
        if source:
            command.append(f"--device={source}")
        mic = subprocess.Popen(command, stdout=subprocess.PIPE)

        # Measure background noise for one second to set the speech threshold.
        noise = [self.rms(self.read_chunk(mic)) for _ in range(int(1.0 / CHUNK_SEC))]
        threshold = max(self.min_threshold, 3.0 * float(np.median(noise)))
        self.log_.info(f"Listening on {source or 'default source'} (threshold {threshold:.0f}). Speak an instruction")

        preroll = deque(maxlen=10)
        frames = []
        quiet = 0
        end_chunks = int(self.silence_sec / CHUNK_SEC)
        max_chunks = int(15.0 / CHUNK_SEC)

        while rclpy.ok():
            chunk = self.read_chunk(mic)
            if chunk is None:
                self.log_.error("Microphone stream ended")
                return

            loud = self.rms(chunk) > threshold

            if not frames:
                preroll.append(chunk)
                if loud:
                    frames = list(preroll)
                    quiet = 0
                continue

            frames.append(chunk)
            quiet = 0 if loud else quiet + 1

            if quiet >= end_chunks or len(frames) >= max_chunks:
                self.transcribe(model, np.concatenate(frames))
                frames = []
                preroll.clear()

    def transcribe(self, model, audio):
        segments, _ = model.transcribe(
            audio.astype(np.float32) / 32768.0,
            language="en",
            vad_filter=True,
            initial_prompt=self.wake_word.capitalize(),  # helps whisper spell the wake word
        )
        text = " ".join(segment.text.strip() for segment in segments).strip(" .!?,")
        if not text:
            return

        self.log_.info(f"Heard: {text}")
        words = [word.strip(".,!?") for word in text.lower().split()]
        woke = words[0] == self.wake_word
        command = words[1:] if woke else words

        # Stop works with or without the wake word.
        if command and command[0] in ("stop", "halt", "cancel") and len(command) <= 3:
            self.stop_robots()
            return

        if not woke:
            self.log_.info(f"Ignored: does not start with '{self.wake_word}'")
            return

        instruction = " ".join(text.split()[1:]).strip(" .!?,")
        if instruction:
            self.instructions.put(instruction)

    def stop_robots(self):
        with self.instructions.mutex:
            self.instructions.queue.clear()
        self.pending_plan = None
        self.discard_result = self.req_in_progress
        self.cancel_publisher.publish(Empty())
        self.log_.info("Stop heard: robots cancelled")

    def on_camera_image(self, future):
        try:
            response = future.result()

            if response is None or not response.success:
                message = "No camera response" if response is None else response.message
                raise RuntimeError(message)

            result = self.call_qwen(self.pending_instruction, response.message)

            if self.discard_result:
                self.log_.info("Response dropped: stop was requested")
                return

            if not isinstance(result, dict):
                raise ValueError("VLM response must be a JSON object")

            response_text = result.get("response")
            goals = result.get("goals")

            if not isinstance(response_text, str) or not response_text.strip():
                raise ValueError("VLM response needs a response string")

            if not isinstance(goals, list):
                raise ValueError("VLM response needs a goals list")

            if goals:
                self.validate_plan(result)
                self.pending_plan = result
                self.plan_time = time.monotonic()
                self.log_.info("Plan validated, executing:\n" + json.dumps(result, indent=2))
            else:
                self.pending_plan = None
                self.log_.info(f"{self.model_tag} response: {response_text}")

            self.history.append({"role": "user", "content": self.pending_instruction})
            self.history.append({"role": "assistant", "content": json.dumps(result)})
            self.history = self.history[-self.n_chat_history :]
            self.send_text_prompt(response_text)
            self.speak(response_text)

        except (RuntimeError, ValueError, KeyError) as exc:
            self.log_.error(str(exc))

        finally:
            self.req_in_progress = False
            self.pending_instruction = None
            self.discard_result = False

    def speak(self, text):
        # spd-say returns at once and plays on the default output (the headset when connected).
        if self.speak_responses:
            subprocess.Popen(["spd-say", "-l", "en", "--", text])

    def execute_when_ready(self):
        # Poses go stale during the VLM call, so wait for a fresh snapshot before executing.
        if self.pending_plan is None:
            return

        if self.snapshot_is_fresh():
            self.execute_pending_plan()
        elif time.monotonic() - self.plan_time > self.plan_wait_sec:
            self.log_.error("Plan dropped: pose snapshot is stale")
            self.pending_plan = None

    @staticmethod
    def find_bluetooth_source():
        sources = subprocess.run(["pactl", "list", "short", "sources"], capture_output=True, text=True).stdout
        for line in sources.splitlines():
            name = line.split("\t")[1]
            if name.startswith("bluez_") and not name.endswith(".monitor"):
                return name
        return ""

    @staticmethod
    def read_chunk(mic):
        data = mic.stdout.read(CHUNK_BYTES)
        if len(data) < CHUNK_BYTES:
            return None
        return np.frombuffer(data, dtype=np.int16)

    @staticmethod
    def rms(chunk):
        if chunk is None:
            return 0.0
        return float(np.sqrt(np.mean(chunk.astype(np.float32) ** 2)))


def main(args=None):
    rclpy.init(args=args)
    node = QwenVoiceClientNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
