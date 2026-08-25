# Standalone engagement demo (Python 3, no ROS)

A modernised, ROS-free port of the LCAS `engagement_detector` (Del Duchetto,
Baxter & Hanheide 2020), so it runs on a current Mac (Apple Silicon, Python 3.11,
TensorFlow 2.15) instead of the original Python 2 / TF 1.14 / ROS stack.

Pipeline: `10 frames -> ResNeXt50 (2048-d features/frame) -> LSTM -> engagement score in [0,1]`.

## Files
- `engagement.py` — the reusable `EngagementDetector` class (feed it numpy frames).
- `webcam_demo.py` — live webcam demo with an on-screen score overlay.
- `test_resnext.py` — checks just the ResNeXt50 feature extractor.
- `requirements.txt` — exact pins for the fragile TF/Keras combo (see comments inside).
- `engagement_service.py` — localhost HTTP service exposing the detector (see below).
- `run_service.sh` — launcher for the service (uses the local venv, works from any cwd).
- `test_service.py` — round-trip regression test for the service.
- `.venv/` — the isolated Python 3.11 environment (not committed; recreate as below).

## Setup

Requires **Python 3.11** (tensorflow-macos 2.15 has no 3.12 wheels):

```bash
# from this folder:
python3.11 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

On **Linux**, replace `tensorflow-macos==2.15.0` in `requirements.txt` with
`tensorflow==2.15.0` (same version, different distribution name).

## Model weights (required for meaningful output)
The pretrained LSTM `lstm_10_50_runsigm_runsigm.h5` (~256 MB) must sit in
`../models/`. Download it with the repo's `download_model.sh`, or directly:

```bash
curl -L -o ../models/lstm_10_50_runsigm_runsigm.h5 \
  'https://lcas.lincoln.ac.uk/nextcloud/index.php/s/UHWU1g5qXU9RiAp/download'
```

(The weights are not committed to git — they are the authors' artefact, served
from their host.) **Without the file, the demo still runs but falls back to a
random stand-in LSTM and the scores are not meaningful** (the overlay says so).

## Run it

```bash
# from this folder:
.venv/bin/python webcam_demo.py            # live mode, press q to quit
.venv/bin/python webcam_demo.py --selftest # headless: print a few scores and exit
```

On macOS the first run triggers a **camera-permission prompt** for your terminal
(System Settings > Privacy & Security > Camera). Allow it, then re-run.

The first run also downloads the ResNeXt50 ImageNet weights (~90 MB) once.

## Score service (for consuming apps)

`engagement_service.py` exposes the detector to other processes (e.g. apps on a
different Python version) over localhost HTTP:

```bash
./run_service.sh                # serves http://127.0.0.1:8100 once models load
./run_service.sh --port 8200    # alternative port
```

- `GET /health` → `{"status": "ok"}` (answers only once the model is ready)
- `POST /score` with `{"frames": [<base64 JPEG> x10, chronological]}` →
  `{"score": <float 0..1>}`; frames are decoded as BGR (OpenCV convention)
- Refuses to start without the real weights unless `--allow-standin` (test only)

Regression test: `.venv/bin/python test_service.py` (starts its own instance
on port 8199, no camera needed).
