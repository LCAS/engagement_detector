"""
Localhost HTTP service wrapping EngagementDetector (frames in -> score out).

Contract (consumed by the thesis app, reachy_mini_conversation_app):
  POST /score   body: {"frames": ["<base64 JPEG>", ... exactly 10, chronological]}
                -> 200 {"score": <float 0..1>}
                -> 400 {"error": "..."} on bad input
  GET  /health  -> 200 {"status": "ok"}

Design notes:
  * The model (ResNeXt50 + LSTM) is loaded ONCE, before the socket opens.
    /health answering at all therefore implies the model is ready; the
    contract's 503 "still loading" state cannot occur by construction.
  * Frames are decoded with cv2.imdecode -> BGR, matching exactly what the
    validated webcam demo feeds EngagementDetector.predict(). Do NOT switch
    to PIL (RGB): it would silently flip channels vs. the validated setup.
  * stdlib http.server handles requests serially -- intentional; predict()
    is CPU-heavy and the contract requires no concurrency.
  * Binds 127.0.0.1 only. Default port 8100 (7860/8765 taken by thesis app).
  * Refuses to serve stand-in (random-LSTM) scores unless --allow-standin.
"""
import argparse
import base64
import json
import sys
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import cv2
import numpy as np

from engagement import EngagementDetector, WINDOW_SIZE

DETECTOR = None  # set in main() before the server starts


def decode_frame(b64_string):
    """base64 JPEG -> HxWx3 uint8 BGR array, or None if undecodable."""
    try:
        raw = base64.b64decode(b64_string, validate=True)
    except Exception:
        return None
    return cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)


class Handler(BaseHTTPRequestHandler):

    def _send_json(self, status, payload):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        pass  # silence per-request stderr noise; we log our own line in do_POST

    def do_GET(self):
        if self.path == "/health":
            self._send_json(200, {"status": "ok"})
        else:
            self._send_json(404, {"error": "unknown path %s" % self.path})

    def do_POST(self):
        if self.path != "/score":
            self._send_json(404, {"error": "unknown path %s" % self.path})
            return

        t0 = time.time()
        try:
            length = int(self.headers.get("Content-Length", 0))
            payload = json.loads(self.rfile.read(length))
        except Exception:
            self._send_json(400, {"error": "body is not valid JSON"})
            return

        frames_b64 = payload.get("frames")
        if not isinstance(frames_b64, list) or len(frames_b64) != WINDOW_SIZE:
            self._send_json(400, {
                "error": "expected 'frames' as a list of exactly %d base64 JPEG strings"
                         % WINDOW_SIZE})
            return

        frames = []
        for i, s in enumerate(frames_b64):
            img = decode_frame(s)
            if img is None:
                self._send_json(400, {"error": "frame %d could not be decoded" % i})
                return
            frames.append(img)

        score = DETECTOR.predict(frames)
        latency_ms = (time.time() - t0) * 1000.0
        print("[score] frames=%d score=%.4f latency=%.0fms"
              % (len(frames), score, latency_ms), flush=True)
        self._send_json(200, {"score": score})


def main():
    global DETECTOR
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8100)
    ap.add_argument("--host", default="127.0.0.1",
                    help="bind address; default localhost-only. Use 0.0.0.0 to "
                         "serve LAN clients (e.g. the app running on the robot's Pi)")
    ap.add_argument("--allow-standin", action="store_true",
                    help="serve even without the real .h5 (testing only)")
    args = ap.parse_args()

    print("[startup] loading models (this takes a while)...", flush=True)
    DETECTOR = EngagementDetector()
    if not DETECTOR.using_real_weights:
        if not args.allow_standin:
            print("[startup] FATAL: real weights missing; refusing to serve "
                  "meaningless scores. Use --allow-standin to override for "
                  "plumbing tests.", flush=True)
            sys.exit(1)
        print("[startup] WARNING: serving STAND-IN scores (--allow-standin).", flush=True)

    server = HTTPServer((args.host, args.port), Handler)
    print("[startup] ready on http://%s:%d (GET /health, POST /score)"
          % (args.host, args.port), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[shutdown] bye", flush=True)


if __name__ == "__main__":
    main()
