"""
Standalone webcam engagement demo (no ROS).

Live mode (default):
    python webcam_demo.py
    Opens your webcam, runs the engagement model on a rolling 10-frame window,
    and overlays the score. Press 'q' to quit.

Self-test mode (no GUI):
    python webcam_demo.py --selftest
    Grabs a handful of windows, prints the scores, and exits. Useful to confirm
    camera access + the full pipeline work before opening the live window.

Until the real lstm_10_50_runsigm_runsigm.h5 weights are in ../models/, the score
comes from a random stand-in LSTM and is NOT meaningful (the overlay says so).
"""
import argparse
import time
from collections import deque

import cv2

from engagement import EngagementDetector, WINDOW_SIZE

PREDICT_EVERY = 3   # run a prediction every N captured frames (keeps video smooth)


def open_camera(index=0):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(
            "Could not open webcam (index %d). On macOS, grant camera permission "
            "to your terminal in System Settings > Privacy & Security > Camera." % index
        )
    return cap


def run_selftest(camera_index=0, num_windows=3):
    det = EngagementDetector()
    cap = open_camera(camera_index)
    buf = deque(maxlen=WINDOW_SIZE)
    scores = []
    print("Warming up camera and filling the 10-frame window...")
    frames_grabbed = 0
    t0 = time.time()
    while len(scores) < num_windows and time.time() - t0 < 30:
        ok, frame = cap.read()
        if not ok:
            continue
        buf.append(frame)
        frames_grabbed += 1
        if len(buf) == WINDOW_SIZE and frames_grabbed % PREDICT_EVERY == 0:
            s = det.predict(list(buf))
            scores.append(s)
            print("  window %d -> engagement = %.3f" % (len(scores), s))
    cap.release()
    print("Self-test done. real_weights=%s scores=%s" % (det.using_real_weights, scores))


def run_live(camera_index=0):
    det = EngagementDetector()
    cap = open_camera(camera_index)
    buf = deque(maxlen=WINDOW_SIZE)

    tag = "REAL weights" if det.using_real_weights else "STAND-IN (not meaningful)"
    last_score = None
    frame_count = 0
    fps_t0, fps_n = time.time(), 0

    print("Live mode. Press 'q' in the video window to quit.")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        buf.append(frame)
        frame_count += 1

        if len(buf) == WINDOW_SIZE and frame_count % PREDICT_EVERY == 0:
            last_score = det.predict(list(buf))

        # --- overlay ---
        h, w = frame.shape[:2]
        if last_score is not None:
            # colour: red (low) -> green (high)
            colour = (0, int(255 * last_score), int(255 * (1 - last_score)))
            cv2.putText(frame, "engagement: %.2f" % last_score, (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, colour, 2)
            # bar
            bar_w = int((w - 40) * last_score)
            cv2.rectangle(frame, (20, 55), (20 + bar_w, 75), colour, -1)
            cv2.rectangle(frame, (20, 55), (w - 20, 75), (200, 200, 200), 1)
        else:
            cv2.putText(frame, "filling window...", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (200, 200, 200), 2)
        cv2.putText(frame, tag, (20, h - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 1)

        cv2.imshow("Engagement demo (press q to quit)", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

        fps_n += 1
        if time.time() - fps_t0 >= 5:
            print("  ~%.1f fps, last score=%s" % (fps_n / (time.time() - fps_t0), last_score))
            fps_t0, fps_n = time.time(), 0

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true", help="headless: print a few scores and exit")
    ap.add_argument("--camera", type=int, default=0, help="camera index (default 0)")
    args = ap.parse_args()

    if args.selftest:
        run_selftest(args.camera)
    else:
        run_live(args.camera)
