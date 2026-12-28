"""Silero ONNX inference and endpoint detection for 16 kHz mono PCM."""

from pathlib import Path

import numpy as np
import onnxruntime as ort


DEFAULT_MODEL = Path.home() / "k1_robot_assets" / "vad" / "silero_vad.onnx"
SAMPLE_RATE = 16000
WINDOW = 512
CONTEXT = 64
START_TIMEOUT = 4
END_SILENCE = 2
SPEECH_THRESHOLD = 0.5
SPEECH_WINDOWS = 3


class NoSpeech(Exception):
    """The user did not speak within the opening window."""


class Silero:
    def __init__(self, model):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(model), sess_options=options, providers=["CPUExecutionProvider"],
        )
        self.rate = np.array(SAMPLE_RATE, dtype=np.int64)
        self.reset()

    def reset(self):
        self.pending = bytearray()
        self.state = np.zeros((2, 1, 128), dtype=np.float32)
        self.context = np.zeros((1, CONTEXT), dtype=np.float32)

    def scores(self, pcm):
        self.pending.extend(pcm)
        while len(self.pending) >= WINDOW * 2:
            window = np.frombuffer(self.pending[:WINDOW * 2], dtype="<i2")
            del self.pending[:WINDOW * 2]
            signal = window.astype(np.float32).reshape(1, WINDOW) / 32768.0
            inputs = np.concatenate((self.context, signal), axis=1)
            score, self.state = self.session.run(
                None, {"input": inputs, "state": self.state, "sr": self.rate},
            )
            self.context = inputs[:, -CONTEXT:]
            yield float(score.item())


class SpeechWindow:
    def __init__(self, detector, end_silence=END_SILENCE):
        self.detector = detector
        self.end_silence = end_silence
        self.detector.reset()
        self.started = False
        self.voiced = 0
        self.silent = 0

    def finished(self, pcm):
        for score in self.detector.scores(pcm):
            if score >= SPEECH_THRESHOLD:
                self.voiced += 1
                self.silent = 0
                if self.voiced >= SPEECH_WINDOWS:
                    self.started = True
            else:
                self.voiced = 0
                if self.started:
                    self.silent += WINDOW
                    if self.silent >= self.end_silence * SAMPLE_RATE:
                        return True
        return False
