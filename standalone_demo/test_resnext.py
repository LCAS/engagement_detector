"""
Step 3 test: build the ResNeXt50 feature extractor on modern TF 2.15.

The original repo pulls ResNeXt50 from the old `keras_applications` package,
which is "backend-agnostic": you hand it the backend/layers/models/utils to
build against. The original injected classic Keras; here we inject TF 2.15's
bundled Keras (tf.keras). If this works, we get the SAME architecture + ImageNet
weights the LSTM was trained on, running on a stack that installs on Apple Silicon.

Expected output: a (1, 2048) feature vector for one 224x224x3 frame
(2048 because pooling='max' collapses the spatial dims of ResNeXt50's final block).
"""
import os
os.environ["TF_CPP_MIN_LOG_LEVEL"] = "3"  # quiet TF's startup logs

import numpy as np
import tensorflow as tf
from keras_applications.resnext import ResNeXt50, preprocess_input

# tf.keras is Keras 2.15 here — exactly the module set keras_applications expects.
kwargs = dict(
    backend=tf.keras.backend,
    layers=tf.keras.layers,
    models=tf.keras.models,
    utils=tf.keras.utils,
)

print("Building ResNeXt50 (downloads ImageNet weights on first run)...")
resnet = ResNeXt50(
    include_top=False,
    input_shape=(224, 224, 3),
    pooling="max",
    weights="imagenet",
    **kwargs,
)
print("Built. Model output shape:", resnet.output_shape)

# One dummy frame -> preprocess -> features
dummy = np.random.randint(0, 256, size=(224, 224, 3)).astype("float32")
batch = preprocess_input(dummy[np.newaxis, ...], **kwargs)
features = resnet.predict(batch, verbose=0)
print("Feature vector shape:", features.shape)  # want (1, 2048)
assert features.shape == (1, 2048), "Unexpected feature shape!"
print("OK: ResNeXt50 feature extractor works.")
