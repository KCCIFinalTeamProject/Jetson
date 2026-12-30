#!/usr/bin/env python3
"""Standalone Jetson Orin Nano Pan/Tilt 270-deg servo + solenoid bridge (spec v1.2).

Independent of ROS2:
  Raspberry Pi --(UDP JSON :5005, 30~50 Hz)--> Jetson --(UART1 /dev/ttyTHS1 115200 8N1, 12B Binary, 50 Hz)--> STM32F767ZI
"""

import argparse
from dataclasses import dataclass
import json
import selectors
import signal
import socket
import sys
import threading
import time
from typing import List, Optional, Tuple

try:
    import serial
except ImportError:
    serial = None

from protocol import (
    DEFAULT_DEADZONE,
    FIRE_MODE_TO_BITS,
    FLAG_CENTER,
    FLAG_ENABLE,
    FLAG_ESTOP,
    FLAG_FIRE,
    FLAG_FIRE_MODE_SHIFT,
    MODE_ANGLE,
    MODE_VEL,
    STAT_OK,
    VEL_MAX,
    VEL_MIN,
    FrameStreamParser,
    ServoStat,
    apply_deadzone,
    clamp,
    is_newer_seq,
    pack_servo_cmd,
    parse_pi_udp_json,
)


@dataclass
class BridgeConfig:
    udp_host: str = "0.0.0.0"
    udp_port: int = 5005
    send_ack: bool = True

    serial_port: str = "/dev/ttyTHS1"
    baudrate: int = 115200
    dry_run: bool = False
    serial_retry_s: float = 2.0

    tx_rate_hz: float = 50.0
    uart_mode: str = "angle"  # "angle" or "direct"

    deadzone: float = DEFAULT_DEADZONE
    pi_timeout_s: float = 0.300
    stm_timeout_s: float = 0.500
    seq_reset_timeout_s: float = 1.0

    pan_min_deg: float = 0.0
    pan_max_deg: float = 270.0
    tilt_min_deg: float = 0.0
    tilt_max_deg: float = 270.0
    pan_center_deg: float = 135.0
    tilt_center_deg: float = 135.0
    max_speed_dps: float = 135.0

    invert_pan: bool = False
    invert_tilt: bool = False

    log_interval_s: float = 2.0
    verbose: bool = False


class ServoBridge:
    """Core state machine bridging Pi UDP JSON commands and STM32 12B UART frames."""

    def __init__(self, config: BridgeConfig) -> None:
        self.cfg = config
        self.parser = FrameStreamParser()

        self.target_pan_deg = clamp(config.pan_center_deg, config.pan_min_deg, config.pan_max_deg)
        self.target_tilt_deg = clamp(config.tilt_center_deg, config.tilt_min_deg, config.tilt_max_deg)

        self.pi_mode = "vel"
        self.pi_x = 0.0
        self.pi_y = 0.0
        self.pi_center = False
        self.pi_fire = False
        self.pi_fire_mode = "single"
        self.estop = False

        self.last_pi_seq: Optional[int] = None
        self.last_pi_rx_mono: Optional[float] = None
        self.last_pi_addr: Optional[Tuple[str, int]] = None

        self.last_stm_rx_mono: Optional[float] = None
        self.last_stm_stat: Optional[ServoStat] = None

        self.tx_seq = 0
        self.last_tx_mode = MODE_ANGLE

        # Counters for diagnostics
        self.pi_rx_ok = 0
        self.pi_rx_stale = 0
        self.pi_rx_invalid = 0
        self.stm_tx_frames = 0
        self.stm_rx_frames = 0

    def stm_ok(self, now: float) -> bool:
        if self.last_stm_rx_mono is None:
            return False
        return (now - self.last_stm_rx_mono) <= self.cfg.stm_timeout_s

    def _map_abs_angle(self, norm_val: float, vmin: float, vmax: float) -> float:
        return clamp(vmin + (norm_val + 1.0) * 0.5 * (vmax - vmin), vmin, vmax)

    def _build_ack(self, ack_seq: int, now: float) -> dict:
        ok = self.stm_ok(now)
        if ok and self.last_stm_stat is not None:
            pan_deg = self.last_stm_stat.pan_deg
            tilt_deg = self.last_stm_stat.tilt_deg
        else:
            pan_deg = self.target_pan_deg
            tilt_deg = self.target_tilt_deg
        return {
            "ack_seq": ack_seq,
            "pan_deg": round(pan_deg, 1),
            "tilt_deg": round(tilt_deg, 1),
            "stm_ok": ok,
            "estop": self.estop,
        }

    def handle_pi_packet(self, raw: bytes, now: float) -> Optional[dict]:
        """Process one UDP datagram from Raspberry Pi.

        Returns an ACK dict to send back to Pi, or None if packet was dropped/invalid.
        """
        cmd, err = parse_pi_udp_json(raw)
        if cmd is None:
            self.pi_rx_invalid += 1
            if self.cfg.verbose:
                print(f"[WARN] Invalid Pi UDP packet: {err}", file=sys.stderr, flush=True)
            return None

        elapsed = (
            float("inf") if self.last_pi_rx_mono is None else (now - self.last_pi_rx_mono)
        )
        if not is_newer_seq(
            cmd.seq, self.last_pi_seq, elapsed, self.cfg.seq_reset_timeout_s
        ):
            self.pi_rx_stale += 1
            if self.cfg.verbose:
                print(
                    f"[DEBUG] Dropped stale/duplicate Pi seq={cmd.seq} (last={self.last_pi_seq})",
                    flush=True,
                )
            return None

        self.last_pi_seq = cmd.seq
        self.last_pi_rx_mono = now
        self.pi_rx_ok += 1

        raw_x = cmd.x
        raw_y = cmd.y
        x = apply_deadzone(raw_x, self.cfg.deadzone)
        y = apply_deadzone(raw_y, self.cfg.deadzone)
        if self.cfg.invert_pan:
            x = -x
        if self.cfg.invert_tilt:
            y = -y

        # E-STOP latching rule (§5.4 / v1.2):
        # Latch immediately on estop=True; release only when estop=False, stick is neutral,
        # and solenoid fire trigger is released.
        if cmd.estop:
            if not self.estop:
                print("[WARN] E-STOP ENGAGED by Pi command", flush=True)
            self.estop = True
            self.pi_x = 0.0
            self.pi_y = 0.0
            self.pi_center = False
            self.pi_fire = False
            self.pi_fire_mode = cmd.fire_mode
        elif self.estop:
            if (
                abs(raw_x) < self.cfg.deadzone
                and abs(raw_y) < self.cfg.deadzone
                and not cmd.fire
            ):
                self.estop = False
                print("[INFO] E-STOP RELEASED (neutral & trigger released confirmed)", flush=True)
            self.pi_x = 0.0
            self.pi_y = 0.0
            self.pi_center = False
            self.pi_fire = False
            self.pi_fire_mode = cmd.fire_mode
        else:
            self.pi_mode = cmd.mode
            self.pi_x = x
            self.pi_y = y
            self.pi_center = cmd.center
            self.pi_fire = cmd.fire
            self.pi_fire_mode = cmd.fire_mode
            if cmd.center:
                self.target_pan_deg = clamp(
                    self.cfg.pan_center_deg, self.cfg.pan_min_deg, self.cfg.pan_max_deg
                )
                self.target_tilt_deg = clamp(
                    self.cfg.tilt_center_deg, self.cfg.tilt_min_deg, self.cfg.tilt_max_deg
                )

        return self._build_ack(cmd.seq, now)

    def handle_stm_bytes(self, data: bytes, now: float) -> List[ServoStat]:
        """Parse incoming raw bytes from STM32 UART1 and update cached state."""
        stats = self.parser.feed(data)
        for st in stats:
            self.last_stm_rx_mono = now
            self.last_stm_stat = st
            self.stm_rx_frames += 1
            if self.cfg.verbose or st.status != STAT_OK:
                print(
                    f"[STM] ack_seq={st.ack_seq} status={st.status_name} "
                    f"flags=0x{st.flags:02X} fire={st.fire_active} "
                    f"pan={st.pan_deg:.1f} tilt={st.tilt_deg:.1f}",
                    flush=True,
                )
        return stats

    def step(self, dt: float, now: float) -> bytes:
        """Advance control state by dt seconds and return next 12B UART CMD frame."""
        dt = max(0.0, min(dt, 0.2))

        pi_alive = (
            self.last_pi_rx_mono is not None
            and (now - self.last_pi_rx_mono) <= self.cfg.pi_timeout_s
        )
        eff_x = self.pi_x if (pi_alive and not self.estop) else 0.0
        eff_y = self.pi_y if (pi_alive and not self.estop) else 0.0
        eff_center = self.pi_center if (pi_alive and not self.estop) else False
        eff_fire = self.pi_fire if (pi_alive and not self.estop) else False

        seq = self.tx_seq
        self.tx_seq = (self.tx_seq + 1) & 0xFF

        if self.estop:
            self.last_tx_mode = MODE_ANGLE
            frame = pack_servo_cmd(
                seq,
                MODE_ANGLE,
                FLAG_ESTOP,
                int(round(self.target_pan_deg * 10.0)),
                int(round(self.target_tilt_deg * 10.0)),
            )
            self.stm_tx_frames += 1
            return frame

        fire_mode_bits = (
            FIRE_MODE_TO_BITS.get(self.pi_fire_mode, 0) & 0x03
        ) << FLAG_FIRE_MODE_SHIFT
        flags = (
            FLAG_ENABLE
            | (FLAG_CENTER if eff_center else 0)
            | (FLAG_FIRE if eff_fire else 0)
            | fire_mode_bits
        )

        if self.cfg.uart_mode == "direct" and self.pi_mode == "vel" and not eff_center:
            pan_vel = int(clamp(round(eff_x * 1000.0), VEL_MIN, VEL_MAX))
            tilt_vel = int(clamp(round(eff_y * 1000.0), VEL_MIN, VEL_MAX))
            self.last_tx_mode = MODE_VEL
            frame = pack_servo_cmd(seq, MODE_VEL, flags, pan_vel, tilt_vel)
        else:
            if eff_center:
                self.target_pan_deg = clamp(
                    self.cfg.pan_center_deg, self.cfg.pan_min_deg, self.cfg.pan_max_deg
                )
                self.target_tilt_deg = clamp(
                    self.cfg.tilt_center_deg, self.cfg.tilt_min_deg, self.cfg.tilt_max_deg
                )
            elif self.pi_mode == "abs":
                self.target_pan_deg = self._map_abs_angle(
                    eff_x, self.cfg.pan_min_deg, self.cfg.pan_max_deg
                )
                self.target_tilt_deg = self._map_abs_angle(
                    eff_y, self.cfg.tilt_min_deg, self.cfg.tilt_max_deg
                )
            else:
                self.target_pan_deg = clamp(
                    self.target_pan_deg + eff_x * self.cfg.max_speed_dps * dt,
                    self.cfg.pan_min_deg,
                    self.cfg.pan_max_deg,
                )
                self.target_tilt_deg = clamp(
                    self.target_tilt_deg + eff_y * self.cfg.max_speed_dps * dt,
                    self.cfg.tilt_min_deg,
                    self.cfg.tilt_max_deg,
                )

            self.last_tx_mode = MODE_ANGLE
            frame = pack_servo_cmd(
                seq,
                MODE_ANGLE,
                flags,
                int(round(self.target_pan_deg * 10.0)),
                int(round(self.target_tilt_deg * 10.0)),
            )

        self.stm_tx_frames += 1
        return frame

    def build_safe_shutdown_frame(self) -> bytes:
        """Build a safe hold/stop frame sent once on clean shutdown."""
        seq = self.tx_seq
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        if self.estop:
            return pack_servo_cmd(
                seq,
                MODE_ANGLE,
                FLAG_ESTOP,
                int(round(self.target_pan_deg * 10.0)),
                int(round(self.target_tilt_deg * 10.0)),
            )
        if self.last_tx_mode == MODE_VEL:
            return pack_servo_cmd(seq, MODE_VEL, FLAG_ENABLE, 0, 0)
        return pack_servo_cmd(
            seq,
            MODE_ANGLE,
            FLAG_ENABLE,
            int(round(self.target_pan_deg * 10.0)),
            int(round(self.target_tilt_deg * 10.0)),
        )


class BridgeRunner:
    """I/O event loop binding a non-blocking UDP socket and UART1 serial port."""

    def __init__(self, config: BridgeConfig) -> None:
        self.cfg = config
        self.bridge = ServoBridge(config)
        self._stop = False
        self._ser = None
        self._last_serial_try = 0.0

    def _request_stop(self, _signum, _frame) -> None:
        self._stop = True

    def _open_serial(self, now: float) -> None:
        if self.cfg.dry_run or self._ser is not None:
            return
        if (now - self._last_serial_try) < self.cfg.serial_retry_s:
            return
        self._last_serial_try = now

        if serial is None:
            print(
                "[ERROR] pyserial is not installed (python3-serial). Use --dry-run to test UDP only.",
                file=sys.stderr,
                flush=True,
            )
            return

        try:
            self._ser = serial.Serial(
                port=self.cfg.serial_port,
                baudrate=self.cfg.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0,
                write_timeout=0.05,
                rtscts=False,
                dsrdtr=False,
                xonxoff=False,
            )
            self._ser.reset_input_buffer()
            print(
                f"[INFO] Opened UART {self.cfg.serial_port} @ {self.cfg.baudrate} 8N1",
                flush=True,
            )
        except Exception as exc:
            print(
                f"[WARN] Failed to open {self.cfg.serial_port}: {exc} (retrying every {self.cfg.serial_retry_s:.1f}s)",
                file=sys.stderr,
                flush=True,
            )
            self._ser = None

    def _close_serial(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _drain_serial_rx(self, now: float) -> None:
        if self._ser is None:
            return
        try:
            waiting = self._ser.in_waiting
            if waiting > 0:
                chunk = self._ser.read(waiting)
                if chunk:
                    self.bridge.handle_stm_bytes(chunk, now)
        except Exception as exc:
            print(f"[WARN] UART RX error: {exc}", file=sys.stderr, flush=True)
            self._close_serial()

    def _write_serial(self, frame: bytes) -> None:
        if self.cfg.dry_run:
            if self.cfg.verbose:
                print(
                    f"[DRY] TX {frame.hex(' ').upper()}",
                    flush=True,
                )
            return
        if self._ser is None:
            return
        try:
            self._ser.write(frame)
            if self.cfg.verbose:
                print(f"[TX] {frame.hex(' ').upper()}", flush=True)
        except Exception as exc:
            print(f"[WARN] UART TX error: {exc}", file=sys.stderr, flush=True)
            self._close_serial()

    def run(self) -> int:
        if threading.current_thread() is threading.main_thread():
            signal.signal(signal.SIGINT, self._request_stop)
            signal.signal(signal.SIGTERM, self._request_stop)

        udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        udp_sock.bind((self.cfg.udp_host, self.cfg.udp_port))
        udp_sock.setblocking(False)

        sel = selectors.DefaultSelector()
        sel.register(udp_sock, selectors.EVENT_READ, data="udp")

        tick_period = 1.0 / max(self.cfg.tx_rate_hz, 1.0)
        now = time.monotonic()
        self._last_serial_try = now - self.cfg.serial_retry_s
        self._open_serial(now)

        last_tick = now
        next_tick = now + tick_period
        last_log = now

        print(
            f"[INFO] ServoBridge v1.2 started | UDP {self.cfg.udp_host}:{self.cfg.udp_port} -> "
            f"{'DRY-RUN' if self.cfg.dry_run else self.cfg.serial_port} "
            f"@{self.cfg.baudrate} | {self.cfg.tx_rate_hz:.1f} Hz | uart_mode={self.cfg.uart_mode}",
            flush=True,
        )

        try:
            while not self._stop:
                now = time.monotonic()
                wait_s = max(0.0, next_tick - now)
                if self._ser is not None:
                    wait_s = min(wait_s, 0.005)

                events = sel.select(timeout=wait_s)
                now = time.monotonic()

                for key, _ in events:
                    if key.data == "udp":
                        while True:
                            try:
                                data, addr = udp_sock.recvfrom(4096)
                            except BlockingIOError:
                                break
                            except OSError:
                                break
                            ack = self.bridge.handle_pi_packet(data, now)
                            if ack is not None and self.cfg.send_ack:
                                try:
                                    udp_sock.sendto(
                                        json.dumps(ack).encode("utf-8"), addr
                                    )
                                except OSError:
                                    pass

                self._drain_serial_rx(now)

                if now >= next_tick:
                    dt = now - last_tick
                    last_tick = now
                    next_tick += tick_period
                    if next_tick < now:
                        next_tick = now + tick_period

                    if self._ser is None and not self.cfg.dry_run:
                        self._open_serial(now)

                    frame = self.bridge.step(dt, now)
                    self._write_serial(frame)

                if self.cfg.log_interval_s > 0 and (now - last_log) >= self.cfg.log_interval_s:
                    last_log = now
                    ok = self.bridge.stm_ok(now)
                    print(
                        f"[STAT] pi_ok={self.bridge.pi_rx_ok} stale={self.bridge.pi_rx_stale} "
                        f"inv={self.bridge.pi_rx_invalid} | tx={self.bridge.stm_tx_frames} "
                        f"rx={self.bridge.stm_rx_frames} crc_err={self.bridge.parser.crc_errors} "
                        f"stm_ok={ok} estop={self.bridge.estop} "
                        f"fire={int(self.bridge.pi_fire)}/{self.bridge.pi_fire_mode} "
                        f"target=({self.bridge.target_pan_deg:.1f}, {self.bridge.target_tilt_deg:.1f})",
                        flush=True,
                    )
        finally:
            if self._ser is not None and not self.cfg.dry_run:
                self._write_serial(self.bridge.build_safe_shutdown_frame())
            self._close_serial()
            try:
                sel.unregister(udp_sock)
            except Exception:
                pass
            sel.close()
            udp_sock.close()
            print("[INFO] ServoBridge stopped.", flush=True)

        return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Standalone Jetson Orin Nano Pan/Tilt 270-deg servo + solenoid bridge (protocol v1.2)"
    )
    p.add_argument("--udp-host", default="0.0.0.0", help="UDP bind host (default: 0.0.0.0)")
    p.add_argument("--udp-port", type=int, default=5005, help="UDP bind port (default: 5005)")
    p.add_argument("--no-ack", action="store_true", help="Disable UDP JSON ACK back to Pi")

    p.add_argument("--serial-port", default="/dev/ttyTHS1", help="UART device (default: /dev/ttyTHS1)")
    p.add_argument("--baudrate", type=int, default=115200, help="UART baudrate (default: 115200)")
    p.add_argument("--dry-run", action="store_true", help="Do not open serial port (UDP/logic test)")
    p.add_argument("--tx-rate", type=float, default=50.0, help="UART TX rate in Hz (default: 50.0)")
    p.add_argument(
        "--uart-mode",
        choices=("angle", "direct"),
        default="angle",
        help="angle: Jetson sends MODE_ANGLE (0..2700); direct: sends MODE_VEL for Pi vel mode",
    )

    p.add_argument("--deadzone", type=float, default=DEFAULT_DEADZONE, help="Joystick deadzone (default: 0.08)")
    p.add_argument("--pi-timeout-ms", type=float, default=300.0, help="Pi watchdog timeout ms (default: 300)")
    p.add_argument("--stm-timeout-ms", type=float, default=500.0, help="STM32 watchdog timeout ms (default: 500)")

    p.add_argument("--pan-min", type=float, default=0.0, help="Pan min deg (default: 0.0)")
    p.add_argument("--pan-max", type=float, default=270.0, help="Pan max deg (default: 270.0)")
    p.add_argument("--tilt-min", type=float, default=0.0, help="Tilt min deg (default: 0.0)")
    p.add_argument("--tilt-max", type=float, default=270.0, help="Tilt max deg (default: 270.0)")
    p.add_argument("--pan-center", type=float, default=135.0, help="Pan center deg (default: 135.0)")
    p.add_argument("--tilt-center", type=float, default=135.0, help="Tilt center deg (default: 135.0)")
    p.add_argument("--max-speed-dps", type=float, default=135.0, help="Vel mode max deg/s (default: 135.0)")

    p.add_argument("--invert-pan", action="store_true", help="Invert Pan (x) direction")
    p.add_argument("--invert-tilt", action="store_true", help="Invert Tilt (y) direction")

    p.add_argument("--log-interval", type=float, default=2.0, help="Status log interval seconds (0=off)")
    p.add_argument("--verbose", action="store_true", help="Print TX/RX frames and dropped packets")
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    cfg = BridgeConfig(
        udp_host=args.udp_host,
        udp_port=args.udp_port,
        send_ack=not args.no_ack,
        serial_port=args.serial_port,
        baudrate=args.baudrate,
        dry_run=args.dry_run,
        tx_rate_hz=args.tx_rate,
        uart_mode=args.uart_mode,
        deadzone=args.deadzone,
        pi_timeout_s=args.pi_timeout_ms / 1000.0,
        stm_timeout_s=args.stm_timeout_ms / 1000.0,
        pan_min_deg=args.pan_min,
        pan_max_deg=args.pan_max,
        tilt_min_deg=args.tilt_min,
        tilt_max_deg=args.tilt_max,
        pan_center_deg=args.pan_center,
        tilt_center_deg=args.tilt_center,
        max_speed_dps=args.max_speed_dps,
        invert_pan=args.invert_pan,
        invert_tilt=args.invert_tilt,
        log_interval_s=args.log_interval,
        verbose=args.verbose,
    )
    return BridgeRunner(cfg).run()


if __name__ == "__main__":
    raise SystemExit(main())
