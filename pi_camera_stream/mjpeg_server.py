#!/usr/bin/env python3
"""Dual-camera low-latency hardware HTTP MJPEG streaming server (nvjpegenc)."""

import argparse
from collections import deque
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import socket
import sys
import threading
import time

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst


@dataclass
class ServerConfig:
    """Configuration for the dual-camera MJPEG server."""

    front_cam_device: str = "/dev/v4l/by-path/platform-3610000.usb-usb-0:2.1:1.0-video-index0"
    rear_cam_device: str = "/dev/v4l/by-path/platform-3610000.usb-usb-0:2.2:1.0-video-index0"
    width: int = 640
    height: int = 480
    fps: int = 30
    quality: int = 80
    host: str = "0.0.0.0"
    port: int = 8081


def load_config(config_path: str | None) -> ServerConfig:
    """Load key=value settings from a shell-compatible config file."""
    cfg = ServerConfig()
    if not config_path:
        return cfg

    path = Path(config_path)
    if not path.is_file():
        raise FileNotFoundError(f"Config file not found: {config_path}")

    raw: dict[str, str] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or "=" not in stripped:
            continue
        key, value = stripped.split("=", 1)
        raw[key.strip()] = value.strip().strip('"').strip("'")

    if "FRONT_CAM_DEVICE" in raw:
        cfg.front_cam_device = raw["FRONT_CAM_DEVICE"]
    if "REAR_CAM_DEVICE" in raw:
        cfg.rear_cam_device = raw["REAR_CAM_DEVICE"]
    if "WIDTH" in raw:
        cfg.width = int(raw["WIDTH"])
    if "HEIGHT" in raw:
        cfg.height = int(raw["HEIGHT"])
    if "FPS" in raw:
        cfg.fps = int(raw["FPS"])
    if "QUALITY" in raw:
        cfg.quality = int(raw["QUALITY"])
    if "HOST" in raw:
        cfg.host = raw["HOST"]
    if "PORT" in raw:
        cfg.port = int(raw["PORT"])
    return cfg


class LatestFrameBuffer:
    """Thread-safe buffer keeping only the newest JPEG frame to avoid latency buildup."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._jpeg: bytes | None = None
        self._seq = 0
        self._stopped = False
        self._viewers = 0
        self._timestamps: deque[float] = deque(maxlen=60)

    def update(self, jpeg: bytes) -> None:
        now = time.monotonic()
        with self._cond:
            if self._stopped:
                return
            self._jpeg = jpeg
            self._seq += 1
            self._timestamps.append(now)
            self._cond.notify_all()

    def get_latest(self) -> bytes | None:
        with self._cond:
            return self._jpeg

    def add_viewer(self) -> None:
        with self._cond:
            self._viewers += 1

    def remove_viewer(self) -> None:
        with self._cond:
            self._viewers = max(0, self._viewers - 1)

    def wait_next(self, last_seq: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
        with self._cond:
            self._cond.wait_for(
                lambda: self._seq != last_seq or self._stopped,
                timeout=timeout,
            )
            if self._stopped:
                return self._seq, None
            if self._seq == last_seq:
                return last_seq, None
            return self._seq, self._jpeg

    def stats(self) -> tuple[int, int, float]:
        with self._cond:
            frames = self._seq
            viewers = self._viewers
            actual_fps = 0.0
            if len(self._timestamps) >= 2:
                span = self._timestamps[-1] - self._timestamps[0]
                if span > 0:
                    actual_fps = round((len(self._timestamps) - 1) / span, 2)
            return frames, viewers, actual_fps

    def stop(self) -> None:
        with self._cond:
            self._stopped = True
            self._cond.notify_all()

    @property
    def stopped(self) -> bool:
        with self._cond:
            return self._stopped


def check_bus_error(bus: Gst.Bus) -> str | None:
    """Return an error string if GStreamer posted an ERROR or EOS message."""
    msg = bus.pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
    if msg is None:
        return None
    if msg.type == Gst.MessageType.ERROR:
        err, _ = msg.parse_error()
        return err.message if err else "Unknown GStreamer error"
    return "GStreamer pipeline reached EOS"


class CameraStream:
    """Manages one hardware nvjpegenc GStreamer capture pipeline and its LatestFrameBuffer."""

    def __init__(self, name: str, device: str, width: int, height: int, fps: int, quality: int):
        self.name = name
        self.device = device
        self.resolved_device = os.path.realpath(device) if device else ""
        self.width = width
        self.height = height
        self.fps = fps
        self.quality = quality
        self.buffer = LatestFrameBuffer()
        self.error: str | None = None

        self._pipeline = None
        self._appsink = None
        self._bus = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if not self.device or not os.path.exists(self.resolved_device):
            self.error = f"Device not found: {self.device}"
            print(f"[{self.name}] WARNING: {self.error}", file=sys.stderr, flush=True)
            return

        pipeline_str = (
            f"v4l2src device={self.resolved_device} ! "
            f"video/x-raw,format=YUY2,width={self.width},height={self.height},framerate={self.fps}/1 ! "
            "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! "
            f"nvjpegenc quality={self.quality} ! "
            "appsink name=sink sync=false max-buffers=1 drop=true emit-signals=false"
        )
        print(f"[{self.name}] Starting pipeline: {pipeline_str}", flush=True)

        try:
            self._pipeline = Gst.parse_launch(pipeline_str)
            self._appsink = self._pipeline.get_by_name("sink")
            self._bus = self._pipeline.get_bus()
            if self._appsink is None or self._bus is None:
                raise RuntimeError("Failed to initialize GStreamer appsink or bus")

            ret = self._pipeline.set_state(Gst.State.PLAYING)
            if ret == Gst.StateChangeReturn.FAILURE:
                err_msg = check_bus_error(self._bus) or "Failed to set GStreamer pipeline to PLAYING"
                raise RuntimeError(err_msg)
        except Exception as exc:
            self.error = str(exc)
            print(f"[{self.name}] ERROR: {self.error}", file=sys.stderr, flush=True)
            self._cleanup_pipeline()
            return

        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self) -> None:
        try:
            while not self._stop_event.is_set():
                err_msg = check_bus_error(self._bus)
                if err_msg is not None:
                    self.error = err_msg
                    print(f"[{self.name}] ERROR: {err_msg}", file=sys.stderr, flush=True)
                    break

                sample = self._appsink.emit("try-pull-sample", 500_000_000)
                if sample is None:
                    continue

                buf = sample.get_buffer()
                ok, map_info = buf.map(Gst.MapFlags.READ)
                if ok:
                    try:
                        self.buffer.update(bytes(map_info.data))
                    finally:
                        buf.unmap(map_info)
        except Exception as exc:
            self.error = str(exc)
            print(f"[{self.name}] ERROR: {self.error}", file=sys.stderr, flush=True)
        finally:
            self.buffer.stop()

    def _cleanup_pipeline(self) -> None:
        if self._pipeline is not None:
            self._pipeline.set_state(Gst.State.NULL)
            self._pipeline = None
        self._appsink = None
        self._bus = None

    def stop(self) -> None:
        self._stop_event.set()
        self.buffer.stop()
        self._cleanup_pipeline()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def health_dict(self) -> dict:
        frames, viewers, actual_fps = self.buffer.stats()
        if self.error:
            status = "error"
        elif frames > 0:
            status = "ok"
        else:
            status = "starting"
        return {
            "status": status,
            "device": self.device,
            "resolved_device": self.resolved_device,
            "width": self.width,
            "height": self.height,
            "target_fps": self.fps,
            "actual_fps": actual_fps,
            "quality": self.quality,
            "viewers": viewers,
            "frames": frames,
            "error": self.error,
        }


class LowLatencyHTTPServer(ThreadingHTTPServer):
    """Threaded HTTP server with socket reuse and TCP_NODELAY enabled."""

    daemon_threads = True
    allow_reuse_address = True

    def finish_request(self, request, client_address) -> None:
        try:
            request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        super().finish_request(request, client_address)


def make_handler(cameras: dict[str, CameraStream]):
    """Build an HTTP request handler serving /frontCam, /rearCam, snapshots, and /health."""

    class MjpegHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]

            if path in ("/", "/index.html"):
                body = (
                    "<!doctype html><html><head><meta charset='utf-8'>"
                    "<title>Dual MJPEG Stream (frontCam / rearCam)</title>"
                    "<style>body{margin:0;padding:16px;background:#111;color:#eee;"
                    "font-family:sans-serif;display:flex;flex-wrap:wrap;gap:16px;"
                    "justify-content:center;align-items:flex-start}"
                    ".cam{display:flex;flex-direction:column;align-items:center}"
                    "img{max-width:100%;height:auto;border:1px solid #333}</style></head>"
                    "<body>"
                    "<div class='cam'><h3>frontCam (/frontCam)</h3>"
                    "<img src='/frontCam' alt='frontCam'></div>"
                    "<div class='cam'><h3>rearCam (/rearCam)</h3>"
                    "<img src='/rearCam' alt='rearCam'></div>"
                    "</body></html>"
                ).encode("utf-8")
                self._send_bytes(200, "text/html; charset=utf-8", body)
                return

            if path == "/health":
                cam_health = {name: cam.health_dict() for name, cam in cameras.items()}
                any_ok = any(info["status"] == "ok" for info in cam_health.values())
                all_err = all(info["status"] == "error" for info in cam_health.values())
                overall = "ok" if any_ok else ("error" if all_err else "starting")
                payload = json.dumps({"status": overall, "cameras": cam_health}).encode("utf-8")
                self._send_bytes(200, "application/json", payload)
                return

            for name, cam in cameras.items():
                if path == f"/{name}/snapshot.jpg":
                    self._handle_snapshot(cam)
                    return
                if path in (f"/{name}", f"/{name}/stream"):
                    self._handle_stream(cam)
                    return

            self._send_bytes(404, "text/plain; charset=utf-8", b"Not Found\n")

        def _handle_snapshot(self, cam: CameraStream) -> None:
            if cam.error:
                self._send_bytes(503, "text/plain; charset=utf-8", f"{cam.name}: {cam.error}\n".encode("utf-8"))
                return
            jpeg = cam.buffer.get_latest()
            if jpeg is None:
                self._send_bytes(503, "text/plain; charset=utf-8", b"No frame available yet\n")
                return
            self._send_bytes(200, "image/jpeg", jpeg, no_cache=True)

        def _handle_stream(self, cam: CameraStream) -> None:
            if cam.error or cam.buffer.stopped:
                msg = cam.error or "Camera stream stopped"
                self._send_bytes(503, "text/plain; charset=utf-8", f"{cam.name}: {msg}\n".encode("utf-8"))
                return

            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("Connection", "close")
            self.end_headers()

            cam.buffer.add_viewer()
            last_seq = 0
            try:
                while not cam.buffer.stopped:
                    new_seq, jpeg = cam.buffer.wait_next(last_seq, timeout=1.0)
                    if cam.buffer.stopped:
                        break
                    if jpeg is None:
                        continue
                    last_seq = new_seq
                    part_hdr = (
                        f"--frame\r\nContent-Type: image/jpeg\r\n"
                        f"Content-Length: {len(jpeg)}\r\n\r\n"
                    ).encode("ascii")
                    self.wfile.write(part_hdr)
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass
            finally:
                cam.buffer.remove_viewer()

        def _send_bytes(
            self, status: int, content_type: str, body: bytes, no_cache: bool = False
        ) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Connection", "close")
            if no_cache:
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.send_header("Pragma", "no-cache")
            self.end_headers()
            try:
                self.wfile.write(body)
                self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass

        def log_message(self, format: str, *args) -> None:
            return

    return MjpegHandler


def parse_args() -> ServerConfig:
    parser = argparse.ArgumentParser(description="Dual-camera nvjpegenc HTTP MJPEG server")
    parser.add_argument("--config", default=None, help="Path to mjpeg.conf")
    parser.add_argument("--front-device", default=None)
    parser.add_argument("--rear-device", default=None)
    parser.add_argument("--width", type=int, default=None)
    parser.add_argument("--height", type=int, default=None)
    parser.add_argument("--fps", type=int, default=None)
    parser.add_argument("--quality", type=int, default=None)
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    args = parser.parse_args()

    cfg = load_config(args.config)
    if args.front_device is not None:
        cfg.front_cam_device = args.front_device
    if args.rear_device is not None:
        cfg.rear_cam_device = args.rear_device
    if args.width is not None:
        cfg.width = args.width
    if args.height is not None:
        cfg.height = args.height
    if args.fps is not None:
        cfg.fps = args.fps
    if args.quality is not None:
        cfg.quality = args.quality
    if args.host is not None:
        cfg.host = args.host
    if args.port is not None:
        cfg.port = args.port

    if not 1 <= cfg.quality <= 100:
        raise ValueError("QUALITY must be between 1 and 100")
    if not 1 <= cfg.port <= 65535:
        raise ValueError("PORT must be between 1 and 65535")
    return cfg


def main() -> int:
    cfg = parse_args()
    Gst.init(None)

    cameras = {
        "frontCam": CameraStream(
            "frontCam", cfg.front_cam_device, cfg.width, cfg.height, cfg.fps, cfg.quality
        ),
        "rearCam": CameraStream(
            "rearCam", cfg.rear_cam_device, cfg.width, cfg.height, cfg.fps, cfg.quality
        ),
    }

    for cam in cameras.values():
        cam.start()

    if all(cam.error is not None for cam in cameras.values()):
        for cam in cameras.values():
            cam.stop()
        print("ERROR: No configured camera could be started.", file=sys.stderr, flush=True)
        return 1

    server = LowLatencyHTTPServer((cfg.host, cfg.port), make_handler(cameras))
    stop_event = threading.Event()

    def handle_signal(signum, _frame) -> None:
        print(f"Received signal {signum}, shutting down...", flush=True)
        stop_event.set()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    print(
        f"Dual MJPEG server listening on http://{cfg.host}:{cfg.port}/ "
        f"(/frontCam, /rearCam, {cfg.width}x{cfg.height}@{cfg.fps}fps, quality={cfg.quality})",
        flush=True,
    )

    exit_code = 0
    try:
        while not stop_event.is_set():
            if all(cam.error is not None for cam in cameras.values()):
                print("ERROR: All camera pipelines stopped.", file=sys.stderr, flush=True)
                exit_code = 1
                break
            stop_event.wait(0.5)
    finally:
        for cam in cameras.values():
            cam.stop()
        server.shutdown()
        server.server_close()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
