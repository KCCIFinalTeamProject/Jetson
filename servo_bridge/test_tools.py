#!/usr/bin/env python3
"""CLI test tools for Jetson Pan/Tilt 270-deg servo bridge (protocol v1.1).

Modes:
  loopback       Send a v1.1 12B CMD frame on UART1 and verify exact echo (Pin 8 <-> Pin 10)
  stm32-vectors  Send v1.1 test vectors (center, vel, estop, bad CRC) and decode STAT replies
  fake-pi        Send a short UDP JSON sequence to the local/remote bridge and print ACKs
  keyboard       Interactive WASD controller sending 30 Hz UDP JSON to the bridge
"""

import argparse
import json
import select
import socket
import sys
import termios
import time
import tty

try:
    import serial
except ImportError:
    serial = None

from protocol import (
    ANGLE_CENTER_DEG10,
    FLAG_ENABLE,
    FLAG_ESTOP,
    MODE_ANGLE,
    MODE_VEL,
    FrameStreamParser,
    pack_servo_cmd,
)


def _open_uart(port: str, baudrate: int, timeout: float = 0.2):
    if serial is None:
        raise RuntimeError("pyserial is not installed (python3-serial)")
    return serial.Serial(
        port=port,
        baudrate=baudrate,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=timeout,
        rtscts=False,
        dsrdtr=False,
        xonxoff=False,
    )


def run_loopback(port: str, baudrate: int) -> int:
    tx = pack_servo_cmd(1, MODE_ANGLE, FLAG_ENABLE, ANGLE_CENTER_DEG10, ANGLE_CENTER_DEG10)
    with _open_uart(port, baudrate, timeout=0.5) as ser:
        ser.reset_input_buffer()
        ser.write(tx)
        ser.flush()
        time.sleep(0.05)
        rx = ser.read(len(tx))
    print(f"TX ({len(tx)}B): {tx.hex(' ').upper()}")
    print(f"RX ({len(rx)}B): {rx.hex(' ').upper() if rx else '<empty>'}")
    if rx == tx:
        print("RESULT: PASS (UART1 loopback matches v1.1 center frame)")
        return 0
    print("RESULT: FAIL (check J12 Pin 8 <-> Pin 10 jumper or PIO mode overlay)")
    return 1


def run_stm32_vectors(port: str, baudrate: int) -> int:
    valid_center = pack_servo_cmd(1, MODE_ANGLE, FLAG_ENABLE, 1350, 1350)
    valid_vel = pack_servo_cmd(2, MODE_VEL, FLAG_ENABLE, 500, 1000)
    valid_estop = pack_servo_cmd(3, MODE_ANGLE, FLAG_ESTOP, 1350, 1350)
    corrupted = bytearray(valid_center)
    corrupted[10] ^= 0xFF

    cases = [
        ("Center 135.0 deg", valid_center),
        ("Vel right-up (500,1000)", valid_vel),
        ("E-STOP 135.0 deg", valid_estop),
        ("Corrupted CRC (expect CRC_ERR or drop)", bytes(corrupted)),
    ]

    parser = FrameStreamParser()
    with _open_uart(port, baudrate, timeout=0.1) as ser:
        ser.reset_input_buffer()
        for name, frame in cases:
            print(f"\n--- {name} ---")
            print(f"TX: {frame.hex(' ').upper()}")
            ser.write(frame)
            ser.flush()
            deadline = time.monotonic() + 0.25
            got = []
            while time.monotonic() < deadline:
                chunk = ser.read(64)
                if chunk:
                    got.extend(parser.feed(chunk))
                    if got:
                        break
            if got:
                for st in got:
                    print(
                        f"RX STAT: ack_seq={st.ack_seq} status={st.status_name} "
                        f"flags=0x{st.flags:02X} pan={st.pan_deg:.1f} tilt={st.tilt_deg:.1f}"
                    )
            else:
                print("RX STAT: <none>")
    return 0


def _udp_send_and_recv(sock: socket.socket, target, payload: dict, wait_ack: bool = True):
    data = json.dumps(payload).encode("utf-8")
    sock.sendto(data, target)
    if not wait_ack:
        return None
    try:
        resp, _ = sock.recvfrom(2048)
        return resp.decode("utf-8", errors="replace")
    except socket.timeout:
        return None


def run_fake_pi(host: str, port: int) -> int:
    target = (host, port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.15)
    seq = 1

    steps = [
        ("vel right-up (0.5, 1.0) x10", {"x": 0.5, "y": 1.0, "mode": "vel", "center": False, "estop": False}, 10),
        ("vel stop (0.0, 0.0) x3", {"x": 0.0, "y": 0.0, "mode": "vel", "center": False, "estop": False}, 3),
        ("abs (-0.5, 0.5) x3", {"x": -0.5, "y": 0.5, "mode": "abs", "center": False, "estop": False}, 3),
        ("center reset x3", {"x": 0.0, "y": 0.0, "mode": "vel", "center": True, "estop": False}, 3),
        ("estop engage x2", {"x": 0.0, "y": 0.0, "mode": "vel", "center": False, "estop": True}, 2),
        ("estop release (neutral) x2", {"x": 0.0, "y": 0.0, "mode": "vel", "center": False, "estop": False}, 2),
    ]

    try:
        for label, fields, count in steps:
            print(f"\n--- {label} ---")
            last_ack = None
            for _ in range(count):
                payload = {"seq": seq, **fields}
                seq += 1
                last_ack = _udp_send_and_recv(sock, target, payload)
                time.sleep(0.025)
            print(f"Last ACK: {last_ack if last_ack is not None else '<none>'}")
    finally:
        sock.close()
    return 0


def run_keyboard(host: str, port: int) -> int:
    target = (host, port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.0)

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    mode = "vel"
    estop = False
    center = False
    x = 0.0
    y = 0.0
    seq = 0
    key_hold_until = 0.0

    print(
        "Keyboard controller -> UDP "
        f"{host}:{port}\n"
        "  W/S: Tilt Up/Down   A/D: Pan Left/Right\n"
        "  C  : Center (135°)  M  : Toggle vel/abs   Space: E-STOP toggle\n"
        "  Q  : Quit"
    )

    try:
        tty.setcbreak(fd)
        period = 1.0 / 30.0
        next_tx = time.monotonic()

        while True:
            now = time.monotonic()
            timeout = max(0.0, next_tx - now)
            ready, _, _ = select.select([sys.stdin], [], [], timeout)

            if ready:
                ch = sys.stdin.read(1).lower()
                if ch == "q":
                    break
                elif ch == "w":
                    x, y, center = 0.0, 1.0, False
                    key_hold_until = time.monotonic() + 0.18
                elif ch == "s":
                    x, y, center = 0.0, -1.0, False
                    key_hold_until = time.monotonic() + 0.18
                elif ch == "a":
                    x, y, center = -1.0, 0.0, False
                    key_hold_until = time.monotonic() + 0.18
                elif ch == "d":
                    x, y, center = 1.0, 0.0, False
                    key_hold_until = time.monotonic() + 0.18
                elif ch == "c":
                    x, y, center = 0.0, 0.0, True
                    key_hold_until = time.monotonic() + 0.18
                elif ch == "m":
                    mode = "abs" if mode == "vel" else "vel"
                    print(f"\r[MODE] {mode}        ", end="", flush=True)
                elif ch == " ":
                    estop = not estop
                    x, y, center = 0.0, 0.0, False
                    print(f"\r[ESTOP] {estop}      ", end="", flush=True)

            now = time.monotonic()
            if now >= key_hold_until:
                x, y, center = 0.0, 0.0, False

            if now >= next_tx:
                next_tx = now + period
                payload = {
                    "seq": seq,
                    "x": x,
                    "y": y,
                    "mode": mode,
                    "center": center,
                    "estop": estop,
                }
                seq = (seq + 1) & 0xFFFFFFFF
                sock.sendto(json.dumps(payload).encode("utf-8"), target)

                # Print latest ACK if available
                ack_text = None
                while True:
                    try:
                        resp, _ = sock.recvfrom(2048)
                        ack_text = resp.decode("utf-8", errors="replace")
                    except (BlockingIOError, OSError):
                        break
                if ack_text is not None:
                    print(f"\rACK {ack_text}   ", end="", flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        # Send neutral stop on exit
        payload = {
            "seq": seq,
            "x": 0.0,
            "y": 0.0,
            "mode": mode,
            "center": False,
            "estop": estop,
        }
        try:
            sock.sendto(json.dumps(payload).encode("utf-8"), target)
        except OSError:
            pass
        sock.close()
        print("\nExited keyboard controller.")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Test utilities for Jetson Pan/Tilt 270-deg servo protocol v1.1"
    )
    p.add_argument(
        "--mode",
        required=True,
        choices=("loopback", "stm32-vectors", "fake-pi", "keyboard"),
        help="Test mode to execute",
    )
    p.add_argument("--port", default="/dev/ttyTHS1", help="UART device for loopback/stm32-vectors")
    p.add_argument("--baudrate", type=int, default=115200, help="UART baudrate (default: 115200)")
    p.add_argument("--host", default="127.0.0.1", help="Bridge UDP host for fake-pi/keyboard")
    p.add_argument("--udp-port", type=int, default=5005, help="Bridge UDP port (default: 5005)")
    return p


def main() -> int:
    args = build_arg_parser().parse_args()
    if args.mode == "loopback":
        return run_loopback(args.port, args.baudrate)
    if args.mode == "stm32-vectors":
        return run_stm32_vectors(args.port, args.baudrate)
    if args.mode == "fake-pi":
        return run_fake_pi(args.host, args.udp_port)
    if args.mode == "keyboard":
        return run_keyboard(args.host, args.udp_port)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
