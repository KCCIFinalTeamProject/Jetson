"""Standalone Pan/Tilt 270-deg servo + solenoid protocol implementation (spec v1.2).

Independent of ROS2. Implements:
- CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, no reflect, xorout=0x0000)
- 12-byte little-endian UART1 binary frames (Jetson <-> STM32F767ZI USART2)
- Pi -> Jetson UDP JSON parsing/validation (v1.1 + v1.2 solenoid fire/fire_mode)
- Stream frame resynchronization parser for UART RX
"""

from dataclasses import dataclass
import json
import math
import struct
from typing import List, Optional, Tuple

SOF = b"\xAA\x55"
FRAME_SIZE = 12

MSG_CMD = 0x01
MSG_STAT = 0x81

MODE_VEL = 0x00
MODE_ANGLE = 0x01
MODE_PWM = 0x02

FLAG_ENABLE = 0x01
FLAG_ESTOP = 0x02
FLAG_CENTER = 0x04
FLAG_FIRE = 0x08
FLAG_FIRE_MODE_MASK = 0x30
FLAG_FIRE_MODE_SHIFT = 4

FIRE_MODE_SINGLE = 0
FIRE_MODE_BURST = 1
FIRE_MODE_AUTO = 2

FIRE_MODE_TO_BITS = {
    "single": FIRE_MODE_SINGLE,
    "burst": FIRE_MODE_BURST,
    "auto": FIRE_MODE_AUTO,
}
BITS_TO_FIRE_MODE = {v: k for k, v in FIRE_MODE_TO_BITS.items()}

STAT_OK = 0x00
STAT_CRC_ERR = 0x01
STAT_CLAMPED = 0x02
STAT_TIMEOUT = 0x03
STAT_ESTOP = 0x04

STATUS_NAMES = {
    STAT_OK: "OK",
    STAT_CRC_ERR: "CRC_ERR",
    STAT_CLAMPED: "CLAMPED",
    STAT_TIMEOUT: "WATCHDOG_TIMEOUT",
    STAT_ESTOP: "ESTOP",
}

ANGLE_MIN_DEG10 = 0
ANGLE_MAX_DEG10 = 2700
ANGLE_CENTER_DEG10 = 1350

VEL_MIN = -1000
VEL_MAX = 1000

PWM_MIN_US = 500
PWM_MAX_US = 2500

DEFAULT_DEADZONE = 0.08

_BODY_STRUCT = struct.Struct("<BBBBhh")
_CRC_STRUCT = struct.Struct("<H")
_REQUIRED_PI_KEYS = ("seq", "x", "y", "mode", "center", "estop")


@dataclass(frozen=True)
class PiCommand:
    seq: int
    x: float
    y: float
    mode: str
    center: bool
    estop: bool
    fire: bool = False
    fire_mode: str = "single"


@dataclass(frozen=True)
class ServoCmd:
    seq: int
    mode: int
    flags: int
    pan: int
    tilt: int

    @property
    def fire_active(self) -> bool:
        return bool(self.flags & FLAG_FIRE)

    @property
    def fire_mode_bits(self) -> int:
        return (self.flags & FLAG_FIRE_MODE_MASK) >> FLAG_FIRE_MODE_SHIFT

    @property
    def fire_mode(self) -> str:
        return BITS_TO_FIRE_MODE.get(self.fire_mode_bits, "single")


@dataclass(frozen=True)
class ServoStat:
    ack_seq: int
    status: int
    flags: int
    cur_pan: int
    cur_tilt: int

    @property
    def pan_deg(self) -> float:
        return self.cur_pan / 10.0

    @property
    def tilt_deg(self) -> float:
        return self.cur_tilt / 10.0

    @property
    def pwm_enabled(self) -> bool:
        return bool(self.flags & FLAG_ENABLE)

    @property
    def estop_active(self) -> bool:
        return bool(self.flags & FLAG_ESTOP)

    @property
    def fire_active(self) -> bool:
        return bool(self.flags & FLAG_FIRE)

    @property
    def status_name(self) -> str:
        return STATUS_NAMES.get(self.status, f"UNKNOWN(0x{self.status:02X})")


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def crc16_ccitt(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE over data."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_servo_cmd(seq: int, mode: int, flags: int, pan: int, tilt: int) -> bytes:
    """Pack a 12-byte Jetson -> STM32 CMD frame."""
    body = _BODY_STRUCT.pack(
        MSG_CMD,
        int(seq) & 0xFF,
        int(mode) & 0xFF,
        int(flags) & 0xFF,
        max(-32768, min(32767, int(pan))),
        max(-32768, min(32767, int(tilt))),
    )
    return SOF + body + _CRC_STRUCT.pack(crc16_ccitt(body))


def pack_servo_stat(
    ack_seq: int, status: int, flags: int, cur_pan: int, cur_tilt: int
) -> bytes:
    """Pack a 12-byte STM32 -> Jetson STAT/ACK frame."""
    body = _BODY_STRUCT.pack(
        MSG_STAT,
        int(ack_seq) & 0xFF,
        int(status) & 0xFF,
        int(flags) & 0xFF,
        max(-32768, min(32767, int(cur_pan))),
        max(-32768, min(32767, int(cur_tilt))),
    )
    return SOF + body + _CRC_STRUCT.pack(crc16_ccitt(body))


def unpack_servo_cmd(frame: bytes) -> Optional[ServoCmd]:
    """Validate and unpack a 12-byte CMD (0x01) frame."""
    if len(frame) != FRAME_SIZE or frame[:2] != SOF:
        return None
    body = frame[2:10]
    (rx_crc,) = _CRC_STRUCT.unpack(frame[10:12])
    if crc16_ccitt(body) != rx_crc:
        return None
    msg_id, seq, mode, flags, pan, tilt = _BODY_STRUCT.unpack(body)
    if msg_id != MSG_CMD:
        return None
    return ServoCmd(seq=seq, mode=mode, flags=flags, pan=pan, tilt=tilt)


def unpack_servo_stat(frame: bytes) -> Optional[ServoStat]:
    """Validate and unpack a 12-byte STAT (0x81) frame."""
    if len(frame) != FRAME_SIZE or frame[:2] != SOF:
        return None
    body = frame[2:10]
    (rx_crc,) = _CRC_STRUCT.unpack(frame[10:12])
    if crc16_ccitt(body) != rx_crc:
        return None
    msg_id, ack_seq, status, flags, cur_pan, cur_tilt = _BODY_STRUCT.unpack(body)
    if msg_id != MSG_STAT:
        return None
    return ServoStat(
        ack_seq=ack_seq,
        status=status,
        flags=flags,
        cur_pan=cur_pan,
        cur_tilt=cur_tilt,
    )


def parse_pi_udp_json(raw: bytes) -> Tuple[Optional[PiCommand], Optional[str]]:
    """Parse and validate a UTF-8 JSON UDP datagram from Raspberry Pi.

    Returns (PiCommand, None) on success, or (None, error_message) on failure.
    """
    try:
        text = raw.decode("utf-8").strip()
    except UnicodeDecodeError as exc:
        return None, f"invalid_utf8: {exc}"

    if not text:
        return None, "empty_payload"

    try:
        obj = json.loads(text)
    except json.JSONDecodeError as exc:
        return None, f"invalid_json: {exc}"

    if not isinstance(obj, dict):
        return None, "json_must_be_object"

    missing = [k for k in _REQUIRED_PI_KEYS if k not in obj]
    if missing:
        return None, f"missing_keys: {','.join(missing)}"

    seq_raw = obj["seq"]
    if isinstance(seq_raw, bool) or not isinstance(seq_raw, int) or seq_raw < 0:
        return None, "invalid_seq"
    seq = seq_raw & 0xFFFFFFFF

    x_raw = obj["x"]
    y_raw = obj["y"]
    if (
        isinstance(x_raw, bool)
        or isinstance(y_raw, bool)
        or not isinstance(x_raw, (int, float))
        or not isinstance(y_raw, (int, float))
    ):
        return None, "invalid_xy_type"

    x = float(x_raw)
    y = float(y_raw)
    if not (math.isfinite(x) and math.isfinite(y)):
        return None, "non_finite_xy"
    x = clamp(x, -1.0, 1.0)
    y = clamp(y, -1.0, 1.0)

    mode = obj["mode"]
    if not isinstance(mode, str) or mode not in ("vel", "abs"):
        return None, "invalid_mode"

    center = obj["center"]
    estop = obj["estop"]
    if not isinstance(center, bool) or not isinstance(estop, bool):
        return None, "invalid_bool_flag"

    raw_fire = obj.get("fire", False)
    fire = raw_fire if isinstance(raw_fire, bool) else False

    raw_fire_mode = obj.get("fire_mode", "single")
    if not isinstance(raw_fire_mode, str) or raw_fire_mode not in FIRE_MODE_TO_BITS:
        fire_mode = "single"
    else:
        fire_mode = raw_fire_mode

    return (
        PiCommand(
            seq=seq,
            x=x,
            y=y,
            mode=mode,
            center=center,
            estop=estop,
            fire=fire,
            fire_mode=fire_mode,
        ),
        None,
    )


def apply_deadzone(value: float, deadzone: float = DEFAULT_DEADZONE) -> float:
    """Zero out joystick noise within +/-deadzone."""
    if abs(value) < deadzone:
        return 0.0
    return value


def is_newer_seq(
    new_seq: int,
    last_seq: Optional[int],
    elapsed_since_last: float,
    reset_timeout: float = 1.0,
) -> bool:
    """Return True if new_seq should be accepted (handles uint32 wrap and Pi restart)."""
    if last_seq is None or elapsed_since_last >= reset_timeout:
        return True
    diff = (new_seq - last_seq) & 0xFFFFFFFF
    return 0 < diff < 0x80000000


class FrameStreamParser:
    """Incremental SOF + CRC-16 resynchronizing parser for incoming STM32 STAT frames."""

    def __init__(self, max_buffer_bytes: int = 4096) -> None:
        self._buf = bytearray()
        self._max_buffer_bytes = max_buffer_bytes
        self.crc_errors = 0
        self.valid_frames = 0

    def feed(self, data: bytes) -> List[ServoStat]:
        frames: List[ServoStat] = []
        if not data:
            return frames

        self._buf.extend(data)

        while len(self._buf) >= FRAME_SIZE:
            sof_idx = self._buf.find(SOF)
            if sof_idx < 0:
                # Keep at most 1 trailing byte in case it is SOF[0] (0xAA).
                if self._buf and self._buf[-1] == SOF[0]:
                    self._buf = bytearray([SOF[0]])
                else:
                    self._buf.clear()
                break

            if sof_idx > 0:
                del self._buf[:sof_idx]

            if len(self._buf) < FRAME_SIZE:
                break

            candidate = bytes(self._buf[:FRAME_SIZE])
            body = candidate[2:10]
            (rx_crc,) = _CRC_STRUCT.unpack(candidate[10:12])
            if crc16_ccitt(body) != rx_crc:
                self.crc_errors += 1
                del self._buf[:1]
                continue

            msg_id, ack_seq, status, flags, cur_pan, cur_tilt = _BODY_STRUCT.unpack(body)
            if msg_id != MSG_STAT:
                # Advance by 1 so an embedded 0xAA 0x55 is never skipped.
                del self._buf[:1]
                continue

            del self._buf[:FRAME_SIZE]
            self.valid_frames += 1
            frames.append(
                ServoStat(
                    ack_seq=ack_seq,
                    status=status,
                    flags=flags,
                    cur_pan=cur_pan,
                    cur_tilt=cur_tilt,
                )
            )

        if len(self._buf) > self._max_buffer_bytes:
            del self._buf[: len(self._buf) - self._max_buffer_bytes]

        return frames
