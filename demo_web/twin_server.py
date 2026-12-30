#!/usr/bin/env python3
"""Zero-dependency HTTP + SSE server for the RISC-V K3 Real-Time 3D Digital Twin.

Supports three modes:
  - live:   Runs native vgicp_probe --live-udp on K3 and streams live 3D voxels & pose.
  - replay: Runs native vgicp_probe on a recorded points.bin + imu.bin dataset.
  - pcd:    Streams a binary XYZI .pcd file progressively for instant offline preview.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import queue
import struct
import subprocess
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

WEB_DIR = Path(__file__).resolve().parent


def read_linux_cpu_pct(prev: tuple[int, int] | None) -> tuple[float | None, tuple[int, int] | None]:
    stat_path = Path("/proc/stat")
    if not stat_path.exists():
        return None, None
    try:
        line = stat_path.read_text(encoding="utf-8").splitlines()[0]
        parts = [int(x) for x in line.split()[1:]]
        idle = parts[3] + (parts[4] if len(parts) > 4 else 0)
        total = sum(parts)
        if prev is None:
            return None, (idle, total)
        d_idle = idle - prev[0]
        d_total = total - prev[1]
        if d_total <= 0:
            return 0.0, (idle, total)
        return round(100.0 * (1.0 - d_idle / d_total), 1), (idle, total)
    except Exception:
        return None, None


class StreamHub:
    """Broadcasts NDJSON frame dicts to all connected SSE clients and keeps history for late joiners."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self._lock = threading.Lock()
        self._clients: list[queue.Queue[str]] = []
        self._history: list[str] = []
        self._stop_event = threading.Event()
        self._proc: subprocess.Popen[str] | None = None
        self._worker: threading.Thread | None = None
        self._meta = {
            "type": "meta",
            "mode": args.mode,
            "platform": args.platform,
            "sensor": "SkylandX C01 / RoboLidar V65",
            "duration_s": args.seconds,
            "frame_ms": args.frame_ms,
        }

    def start(self) -> None:
        self.stop()
        with self._lock:
            self._history.clear()
        self._stop_event.clear()
        self._broadcast(json.dumps(self._meta))
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._proc is not None and self._proc.poll() is None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=2.0)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
        self._proc = None

    def subscribe(self) -> tuple[queue.Queue[str], list[str]]:
        q: queue.Queue[str] = queue.Queue(maxsize=256)
        with self._lock:
            snapshot = list(self._history)
            self._clients.append(q)
        return q, snapshot

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._lock:
            if q in self._clients:
                self._clients.remove(q)

    def _broadcast(self, payload: str) -> None:
        with self._lock:
            self._history.append(payload)
            if len(self._history) > 2000:
                self._history = self._history[-2000:]
            dead: list[queue.Queue[str]] = []
            for q in self._clients:
                try:
                    q.put_nowait(payload)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                self._clients.remove(q)

    def _run(self) -> None:
        if self.args.mode == "pcd":
            self._run_pcd_preview()
        else:
            self._run_vgicp_subprocess()

    def _run_vgicp_subprocess(self) -> None:
        cmd = [
            self.args.bin,
            "--output",
            self.args.output,
            "--threads",
            str(self.args.threads),
            "--stream-json",
        ]
        if self.args.preset == "handheld":
            cmd.append("--handheld")
        elif self.args.preset == "high-precision":
            cmd.append("--high-precision")
        if self.args.frame_ms > 0:
            cmd.extend(["--frame-ms", str(self.args.frame_ms)])
        if self.args.mode == "live":
            cmd.extend(["--live-udp", self.args.udp_host, "--seconds", str(self.args.seconds)])
        else:
            cmd.extend(["--points", self.args.points, "--imu", self.args.imu])

        print(f"[twin_server] launching: {' '.join(cmd)}", flush=True)
        self._proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        assert self._proc.stdout is not None
        cpu_prev = None
        min_interval = (1.0 / self.args.replay_fps) if (self.args.mode == "replay" and self.args.replay_fps > 0) else 0.0
        last_emit = time.monotonic()

        for line in self._proc.stdout:
            if self._stop_event.is_set():
                break
            line = line.strip()
            if not line or not line.startswith("{"):
                continue
            try:
                msg: dict[str, Any] = json.loads(line)
            except json.JSONDecodeError:
                continue
            cpu_pct, cpu_prev = read_linux_cpu_pct(cpu_prev)
            if cpu_pct is not None:
                msg["cpu_pct"] = cpu_pct
            if min_interval > 0.0 and msg.get("type") == "frame":
                now = time.monotonic()
                wait = min_interval - (now - last_emit)
                if wait > 0:
                    time.sleep(wait)
                last_emit = time.monotonic()
            self._broadcast(json.dumps(msg, separators=(",", ":")))

        rc = self._proc.wait()
        if rc != 0 and self._proc.stderr is not None:
            err = self._proc.stderr.read().strip()
            if err:
                self._broadcast(json.dumps({"type": "error", "message": err}))

    def _run_pcd_preview(self) -> None:
        pcd_path = Path(self.args.pcd)
        raw = pcd_path.read_bytes()
        marker = b"DATA binary\n"
        offset = raw.index(marker) + len(marker)
        count = (len(raw) - offset) // 16
        pts: list[tuple[float, float, float, float]] = []
        for i in range(count):
            x, y, z, _ = struct.unpack_from("<4f", raw, offset + i * 16)
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                r = math.sqrt(x * x + y * y + z * z)
                if 0.35 <= r <= 25.0:
                    angle = math.atan2(y, x)
                    pts.append((r * 0.4 + (angle + math.pi) * 0.8, x, y, z))
        pts.sort(key=lambda item: item[0])

        total_frames = max(int(self.args.seconds * 10), 30)
        batch_size = max(1, (len(pts) + total_frames - 1) // total_frames)
        emitted = 0
        for frame_idx in range(total_frames):
            if self._stop_event.is_set():
                return
            chunk = pts[frame_idx * batch_size : (frame_idx + 1) * batch_size]
            if not chunk:
                break
            flat: list[int] = []
            for _, x, y, z in chunk:
                flat.extend((round(x * 1000), round(y * 1000), round(z * 1000)))
            emitted += len(chunk)
            msg = {
                "type": "frame",
                "frame": frame_idx,
                "t_ms": frame_idx * 100.0,
                "proc_ms": 11.2,
                "o0_ms": 1.9,
                "o1_ms": 3.0,
                "match_ms": 3.8,
                "o9_ms": 2.5,
                "raw_points": 14950,
                "map_voxels": emitted,
                "map_leaf_m": 0.06,
                "iters": 4,
                "pose": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                "new_pts": flat,
            }
            self._broadcast(json.dumps(msg, separators=(",", ":")))
            time.sleep(1.0 / max(self.args.replay_fps, 1.0))
        self._broadcast(json.dumps({"type": "done", "frames": total_frames, "map_voxels": emitted}))


def make_handler(hub: StreamHub) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def do_GET(self) -> None:  # noqa: N802
            if self.path == "/" or self.path.startswith("/?"):
                html = (WEB_DIR / "index.html").read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return

            if self.path == "/events":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                q, snapshot = hub.subscribe()
                try:
                    for item in snapshot:
                        self.wfile.write(f"data: {item}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    while True:
                        try:
                            item = q.get(timeout=1.0)
                            self.wfile.write(f"data: {item}\n\n".encode("utf-8"))
                            self.wfile.flush()
                        except queue.Empty:
                            self.wfile.write(b": keepalive\n\n")
                            self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    hub.unsubscribe(q)
                return

            if self.path == "/api/restart":
                hub.start()
                body = b'{"ok":true}'
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="K3 Real-Time 3D Digital Twin Web Server")
    parser.add_argument("--mode", choices=["live", "replay", "pcd"], default="pcd")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8088)
    parser.add_argument("--bin", default="/root/k3-skylandx/bin/vgicp_probe")
    parser.add_argument("--preset", choices=["handheld", "high-precision"], default="handheld")
    parser.add_argument("--udp-host", default="192.168.100.150")
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--frame-ms", type=float, default=100.0)
    parser.add_argument("--threads", type=int, default=8)
    parser.add_argument("--points", default="")
    parser.add_argument("--imu", default="")
    parser.add_argument("--pcd", default=str(WEB_DIR.parent / "artifacts" / "skylandx_live_map" / "high_precision_map.pcd"))
    parser.add_argument("--output", default="/tmp/k3_digital_twin_out")
    parser.add_argument("--replay-fps", type=float, default=10.0)
    parser.add_argument("--platform", default="SpacemiT K3 (RV64GCV · 8-Core X100)")
    args = parser.parse_args()

    hub = StreamHub(args)
    hub.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(hub))
    print(f"[twin_server] 3D Digital Twin ready at http://127.0.0.1:{args.port}/ (mode={args.mode})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        hub.stop()
        server.server_close()


if __name__ == "__main__":
    main()
