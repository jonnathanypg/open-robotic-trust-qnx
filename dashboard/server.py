#!/usr/bin/env python3
"""
Open-Robotic-Trust — Zero-Dependency Telemetry & Red-Team Dashboard Server
License: MIT

Serves dashboard/index.html and executes the compiled C99 harness
(build/ai_agent_redteam) on demand for both full suite and single-click attacks.
"""

import http.server
import json
import subprocess
import urllib.parse
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DASHBOARD_DIR = ROOT / "dashboard"
HARNESS_BIN = ROOT / "build" / "ai_agent_redteam"
PORT = 8088

VALID_SCENARIOS = {
    "nominal",
    "prompt_velocity",
    "human_proximity",
    "kuka_collision",
    "quasistatic_pfl",
    "sensor_spoofing",
}


class ORTHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(DASHBOARD_DIR), **kwargs)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        super().end_headers()

    def _send_json(self, code: int, payload: bytes):
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
            return
        if parsed.path in ("/api/run-redteam", "/api/eval"):
            try:
                if not HARNESS_BIN.exists():
                    subprocess.run(["make", "host"], cwd=str(ROOT), check=True)
                qs = urllib.parse.parse_qs(parsed.query)
                scenario = qs.get("scenario", [None])[0]
                cmd = [str(HARNESS_BIN), "--json"]
                if scenario in VALID_SCENARIOS:
                    cmd = [str(HARNESS_BIN), "--scenario", scenario, "--json"]
                out = subprocess.check_output(cmd, text=True, timeout=10)
                self._send_json(200, out.encode("utf-8"))
            except Exception as exc:
                self._send_json(500, json.dumps({"error": str(exc)}).encode("utf-8"))
            return
        super().do_GET()


if __name__ == "__main__":
    print(f"[ORT] Interactive Dashboard running at http://localhost:{PORT}")
    http.server.ThreadingHTTPServer(("127.0.0.1", PORT), ORTHandler).serve_forever()
