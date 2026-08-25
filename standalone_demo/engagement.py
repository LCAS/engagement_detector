"""
Standalone, ROS-free port of the LCAS engagement_detector core.

Pipeline (unchanged from the original paper / repo):
    10 frames  ->  ResNeXt50 (per-frame 2048-d features)  ->  LSTM  ->  scalar in [0,1]

The only differences from src/engagement_detector/engagement_detector.py:
  * Python 3 + TF 2.15 (tf.keras) instead of Python 2 + TF 1.14 + classic Keras.
  * No ROS. You feed it plain numpy frames.
  * If the pretrained LSTM weights are missing, it falls back to a randomly
    initialised stand-in LSTM of the same shape, so the pipeline still runs
    (predictions are meaningless until the real weights are dropped in).

Reference: Del Duchetto, Baxter & Hanheide (2020), "Are You Still With Me?
Continuous Engagement Assessment From a Robot's Point of View."
"""
import os
os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "3")

import numpy as np
from PIL import Image
import tensorflow as tf
from keras_applications.resnext import ResNeXt50, preprocess_input

WINDOW_SIZE = 10          # the model consumes exactly 10 frames
FEATURE_DIM = 2048        # ResNeXt50(pooling='max') output width
DEFAULT_WEIGHTS = os.path.join(
    os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
    "models", "lstm_10_50_runsigm_runsigm.h5",
)

# tf.keras module set, injected into the backend-agnostic keras_applications.
_KA_KWARGS = dict(
    backend=tf.keras.backend,
    layers=tf.keras.layers,
    models=tf.keras.models,
    utils=tf.keras.utils,
)


class EngagementDetector:
    def __init__(self, weights_path=DEFAULT_WEIGHTS):
        self.window_size = WINDOW_SIZE
        self.using_real_weights = False

        # Front half: ResNeXt50 feature extractor (ImageNet weights).
        self.resnet = ResNeXt50(
            include_top=False,
            input_shape=(224, 224, 3),
            pooling="max",
            weights="imagenet",
            **_KA_KWARGS,
        )

        # Back half: the engagement LSTM.
        if weights_path and os.path.exists(weights_path):
            self.lstm = tf.keras.models.load_model(weights_path, compile=False)
            self.using_real_weights = True
            print("[EngagementDetector] Loaded pretrained LSTM:", weights_path)
        else:
            self.lstm = self._build_standin_lstm()
            print("[EngagementDetector] WARNING: pretrained weights not found at")
            print("   ", weights_path)
            print("    Using a RANDOM stand-in LSTM. Predictions are NOT meaningful")
            print("    until the real lstm_10_50_runsigm_runsigm.h5 is in place.")

    def _build_standin_lstm(self):
        """A shape-compatible placeholder: (10, 2048) -> scalar in [0,1].

        Matches the original naming hints (10 frames, ~50 units, sigmoid output)
        so the surrounding code path is exercised exactly as it will be for real.
        """
        model = tf.keras.Sequential([
            tf.keras.layers.Input(shape=(WINDOW_SIZE, FEATURE_DIM)),
            tf.keras.layers.LSTM(50, recurrent_activation="sigmoid"),
            tf.keras.layers.Dense(1, activation="sigmoid"),
        ])
        return model

    def predict(self, frames_seq):
        """frames_seq: list of exactly WINDOW_SIZE HxWx3 uint8 frames.

        Returns a float engagement score in [0,1], or None if the window is
        not yet full.
        """
        if len(frames_seq) != self.window_size:
            return None

        # Resize each frame to 224x224 (PIL, same as the original) and preprocess.
        frames = [np.array(Image.fromarray(f).resize((224, 224))) for f in frames_seq]
        batch = preprocess_input(np.array(frames, dtype="float32"), **_KA_KWARGS)

        # Per-frame features -> (10, 2048), then LSTM over the sequence.
        features = self.resnet.predict_on_batch(batch)          # (10, 2048)
        prediction = self.lstm.predict(features[np.newaxis, :], verbose=0)  # (1, 1)
        return float(np.squeeze(prediction))


if __name__ == "__main__":
    # Smoke test with dummy frames: proves the full front-to-back path runs.
    det = EngagementDetector()
    dummy_window = [
        np.random.randint(0, 256, size=(480, 640, 3), dtype="uint8")
        for _ in range(WINDOW_SIZE)
    ]
    score = det.predict(dummy_window)
    print("Engagement score on random frames:", score)
    print("Using real weights:", det.using_real_weights)
