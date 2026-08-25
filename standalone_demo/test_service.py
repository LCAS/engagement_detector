"""
Round-trip test for engagement_service.py.

Proves the HTTP layer adds no distortion: a score fetched over HTTP must equal
EngagementDetector.predict() called directly on the same (JPEG-decoded) frames.
Also exercises the contract's error paths (bad count, bad frame, bad path).

Run:  .venv/bin/python test_service.py
Starts its own service instance on a throwaway port (8199); needs no camera.
"""
import base64
import json
import subprocess
import sys
import time
import urllib.error
import urllib.request

import cv2
import numpy as np

PORT = 8199
BASE = "http://127.0.0.1:%d" % PORT


def http(method, path, payload=None):
    """Minimal JSON client. Returns (status, parsed_body)."""
    req = urllib.request.Request(BASE + path, method=method)
    data = None
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, data=data, timeout=120) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:  # 4xx/5xx also carry a JSON body
        return e.code, json.loads(e.read())


def main():
    # 1. Deterministic synthetic frames -> base64 JPEGs
    rng = np.random.RandomState(42)
    frames = [rng.randint(0, 256, size=(480, 640, 3)).astype(np.uint8)
              for _ in range(10)]
    b64 = []
    for f in frames:
        ok, jpg = cv2.imencode(".jpg", f)
        assert ok
        b64.append(base64.b64encode(jpg.tobytes()).decode())

    # 2. Expected score, computed in-process on the JPEG-decoded frames
    #    (JPEG is lossy; the service sees decoded frames, so compare on those).
    from engagement_service import decode_frame
    from engagement import EngagementDetector
    decoded = [decode_frame(s) for s in b64]
    assert all(d is not None for d in decoded)
    print("[test] computing expected score in-process (loads models once)...")
    expected = EngagementDetector().predict(decoded)
    print("[test] expected score: %.8f" % expected)

    # 3. Launch the real service and wait for /health
    print("[test] starting service on port %d ..." % PORT)
    proc = subprocess.Popen(["./run_service.sh", "--port", str(PORT)])
    try:
        deadline = time.time() + 120
        while True:
            try:
                status, _ = http("GET", "/health")
                if status == 200:
                    break
            except (urllib.error.URLError, ConnectionError):
                pass  # not up yet
            if time.time() > deadline:
                raise RuntimeError("service did not become healthy in 120s")
            time.sleep(1)
        print("[test] service healthy.")

        # 4. Assertions
        status, body = http("POST", "/score", {"frames": b64})
        assert status == 200, body
        got = body["score"]
        print("[test] service score:  %.8f  (diff %.2e)"
              % (got, abs(got - expected)))
        assert abs(got - expected) < 1e-6, "HTTP score deviates from direct predict!"

        status, body = http("POST", "/score", {"frames": b64[:9]})
        assert status == 400, (status, body)
        print("[test] 9 frames -> 400 OK:", body["error"])

        bad = list(b64)
        bad[3] = "definitely-not-a-jpeg"
        status, body = http("POST", "/score", {"frames": bad})
        assert status == 400 and "3" in body["error"], (status, body)
        print("[test] corrupt frame -> 400 OK:", body["error"])

        status, _ = http("GET", "/nonsense")
        assert status == 404
        print("[test] unknown path -> 404 OK")

        print("\nALL TESTS PASSED")
    finally:
        proc.terminate()
        proc.wait(timeout=10)
        print("[test] service stopped.")


if __name__ == "__main__":
    main()
