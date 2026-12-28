"""Unit and end-to-end tests for Jetson Pan/Tilt 270-deg servo bridge (spec v1.1)."""

import json
import os
import socket
import threading
import time
import unittest

from bridge import BridgeConfig, BridgeRunner, ServoBridge
from protocol import (
    FLAG_CENTER,
    FLAG_ENABLE,
    FLAG_ESTOP,
    MODE_ANGLE,
    MODE_VEL,
    STAT_CLAMPED,
    STAT_OK,
    FrameStreamParser,
    crc16_ccitt,
    is_newer_seq,
    pack_servo_cmd,
    pack_servo_stat,
    parse_pi_udp_json,
    unpack_servo_cmd,
    unpack_servo_stat,
)


def _pi_bytes(seq, x=0.0, y=0.0, mode="vel", center=False, estop=False) -> bytes:
    return json.dumps(
        {
            "seq": seq,
            "x": x,
            "y": y,
            "mode": mode,
            "center": center,
            "estop": estop,
        }
    ).encode("utf-8")


class TestProtocolVectors(unittest.TestCase):
    def test_v11_test_vectors(self):
        # 1. Center angle command (135.0 deg)
        f1 = pack_servo_cmd(1, MODE_ANGLE, FLAG_ENABLE, 1350, 1350)
        self.assertEqual(f1.hex(" ").upper(), "AA 55 01 01 01 01 46 05 46 05 47 74")
        self.assertEqual(crc16_ccitt(f1[2:10]), 0x7447)
        c1 = unpack_servo_cmd(f1)
        self.assertIsNotNone(c1)
        self.assertEqual((c1.seq, c1.mode, c1.flags, c1.pan, c1.tilt), (1, 1, 1, 1350, 1350))

        # 2. Joystick velocity command (right-up)
        f2 = pack_servo_cmd(2, MODE_VEL, FLAG_ENABLE, 500, 1000)
        self.assertEqual(f2.hex(" ").upper(), "AA 55 01 02 00 01 F4 01 E8 03 AB 77")
        self.assertEqual(crc16_ccitt(f2[2:10]), 0x77AB)

        # 3. E-STOP command (135.0 deg)
        f3 = pack_servo_cmd(3, MODE_ANGLE, FLAG_ESTOP, 1350, 1350)
        self.assertEqual(f3.hex(" ").upper(), "AA 55 01 03 01 02 46 05 46 05 76 FA")
        self.assertEqual(crc16_ccitt(f3[2:10]), 0xFA76)

        # 4. STM32 Status/ACK reply (135.0 deg)
        f4 = pack_servo_stat(1, STAT_OK, FLAG_ENABLE, 1350, 1350)
        self.assertEqual(f4.hex(" ").upper(), "AA 55 81 01 00 01 46 05 46 05 66 CC")
        self.assertEqual(crc16_ccitt(f4[2:10]), 0xCC66)
        s4 = unpack_servo_stat(f4)
        self.assertIsNotNone(s4)
        self.assertEqual(s4.ack_seq, 1)
        self.assertEqual(s4.status, STAT_OK)
        self.assertAlmostEqual(s4.pan_deg, 135.0)
        self.assertAlmostEqual(s4.tilt_deg, 135.0)
        self.assertTrue(s4.pwm_enabled)
        self.assertFalse(s4.estop_active)

    def test_stream_parser_resync_and_split(self):
        parser = FrameStreamParser()
        s1 = pack_servo_stat(10, STAT_OK, FLAG_ENABLE, 1350, 1200)
        s2 = pack_servo_stat(11, STAT_CLAMPED, FLAG_ENABLE, 2700, 0)

        # Leading noise + corrupted header with embedded valid SOF + two frames split mid-way
        bad_prefix = b"\x00\xFF\xAA" + b"\xAA\x55\x81\x01\x00"  # false SOF before real s1
        stream = bad_prefix + s1 + b"\x12\x34" + s2

        out = []
        for i in range(0, len(stream), 3):
            out.extend(parser.feed(stream[i : i + 3]))

        self.assertEqual(len(out), 2)
        self.assertEqual(out[0].ack_seq, 10)
        self.assertEqual((out[0].cur_pan, out[0].cur_tilt), (1350, 1200))
        self.assertEqual(out[1].ack_seq, 11)
        self.assertEqual(out[1].status, STAT_CLAMPED)
        self.assertEqual((out[1].cur_pan, out[1].cur_tilt), (2700, 0))
        self.assertGreaterEqual(parser.crc_errors, 1)
        self.assertEqual(parser.valid_frames, 2)

    def test_parse_pi_udp_json_validation(self):
        cmd, err = parse_pi_udp_json(_pi_bytes(7, x=1.5, y=-2.0, mode="abs", center=True, estop=False))
        self.assertIsNone(err)
        self.assertEqual(cmd.seq, 7)
        self.assertEqual(cmd.x, 1.0)
        self.assertEqual(cmd.y, -1.0)
        self.assertEqual(cmd.mode, "abs")
        self.assertTrue(cmd.center)
        self.assertFalse(cmd.estop)

        for bad in (
            b"",
            b"{not-json",
            b"[]",
            b'{"seq": 1}',
            b'{"seq": -1, "x": 0, "y": 0, "mode": "vel", "center": false, "estop": false}',
            b'{"seq": 1, "x": 0, "y": 0, "mode": "pwm", "center": false, "estop": false}',
            b'{"seq": 1, "x": "bad", "y": 0, "mode": "vel", "center": false, "estop": false}',
            b'{"seq": 1, "x": NaN, "y": 0, "mode": "vel", "center": false, "estop": false}',
            b'{"seq": 1, "x": 0, "y": 0, "mode": "vel", "center": 1, "estop": false}',
        ):
            parsed, err = parse_pi_udp_json(bad)
            self.assertIsNone(parsed, f"Expected failure for {bad!r}")
            self.assertIsNotNone(err)

    def test_is_newer_seq(self):
        self.assertTrue(is_newer_seq(0, None, 0.0))
        self.assertTrue(is_newer_seq(5, 4, 0.02))
        self.assertFalse(is_newer_seq(4, 4, 0.02))  # duplicate
        self.assertFalse(is_newer_seq(3, 4, 0.02))  # stale
        self.assertTrue(is_newer_seq(0, 0xFFFFFFFF, 0.02))  # uint32 wrap
        self.assertTrue(is_newer_seq(1, 500, 1.5, reset_timeout=1.0))  # restart reset


class TestServoBridgeLogic(unittest.TestCase):
    def test_deadzone_and_vel_integration_and_clamping(self):
        bridge = ServoBridge(BridgeConfig(max_speed_dps=135.0, deadzone=0.08))
        t = 10.0

        # Inside deadzone -> stays at 135.0, 135.0
        ack = bridge.handle_pi_packet(_pi_bytes(1, x=0.05, y=-0.07, mode="vel"), t)
        self.assertIsNotNone(ack)
        frame = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual((frame.mode, frame.flags, frame.pan, frame.tilt), (MODE_ANGLE, FLAG_ENABLE, 1350, 1350))

        # Full right-up for 20 ms -> +2.7 deg each
        t += 0.02
        bridge.handle_pi_packet(_pi_bytes(2, x=1.0, y=1.0, mode="vel"), t)
        frame = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual((frame.pan, frame.tilt), (1377, 1377))

        # Run past 270 deg -> clamped to 2700
        for i in range(60):
            t += 0.02
            bridge.handle_pi_packet(_pi_bytes(3 + i, x=1.0, y=-1.0, mode="vel"), t)
            frame = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual((frame.pan, frame.tilt), (2700, 0))

    def test_abs_mode_and_center_reset(self):
        bridge = ServoBridge(BridgeConfig())
        t = 1.0
        bridge.handle_pi_packet(_pi_bytes(1, x=-1.0, y=1.0, mode="abs"), t)
        f = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual((f.mode, f.pan, f.tilt), (MODE_ANGLE, 0, 2700))

        t += 0.02
        bridge.handle_pi_packet(_pi_bytes(2, x=0.0, y=0.0, mode="abs"), t)
        f = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual((f.pan, f.tilt), (1350, 1350))

        # Move away, then center reset
        t += 0.02
        bridge.handle_pi_packet(_pi_bytes(3, x=0.5, y=-0.5, mode="abs"), t)
        bridge.step(0.02, t)
        t += 0.02
        bridge.handle_pi_packet(_pi_bytes(4, x=0.0, y=0.0, mode="vel", center=True), t)
        f = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual((f.flags, f.pan, f.tilt), (FLAG_ENABLE | FLAG_CENTER, 1350, 1350))

    def test_estop_latch_and_neutral_release(self):
        bridge = ServoBridge(BridgeConfig())
        t = 1.0

        # Engage E-STOP
        bridge.handle_pi_packet(_pi_bytes(1, x=0.8, y=0.8, mode="vel", estop=True), t)
        self.assertTrue(bridge.estop)
        f = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual(f.flags, FLAG_ESTOP)

        # Attempt release while joystick is NOT neutral -> stays latched!
        t += 0.02
        bridge.handle_pi_packet(_pi_bytes(2, x=0.5, y=0.0, mode="vel", estop=False), t)
        self.assertTrue(bridge.estop)
        f = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual(f.flags, FLAG_ESTOP)

        # Release with neutral joystick -> unlocked
        t += 0.02
        bridge.handle_pi_packet(_pi_bytes(3, x=0.0, y=0.0, mode="vel", estop=False), t)
        self.assertFalse(bridge.estop)
        f = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual(f.flags, FLAG_ENABLE)

    def test_pi_and_stm_watchdogs(self):
        bridge = ServoBridge(BridgeConfig(pi_timeout_s=0.300, stm_timeout_s=0.500))
        t = 5.0

        # Start moving + receive STM32 STAT
        bridge.handle_pi_packet(_pi_bytes(1, x=1.0, y=0.0, mode="vel"), t)
        bridge.handle_stm_bytes(pack_servo_stat(1, STAT_OK, FLAG_ENABLE, 1400, 1350), t)
        self.assertTrue(bridge.stm_ok(t))
        f1 = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual(f1.pan, 1377)

        # After 350 ms without Pi packet -> holds angle; STM still ok (<500 ms)
        t += 0.35
        self.assertTrue(bridge.stm_ok(t))
        f2 = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual(f2.pan, 1377)

        # After 550 ms without STM32 STAT -> stm_ok is False
        t += 0.20
        self.assertFalse(bridge.stm_ok(t))

    def test_direct_mode_vel_output(self):
        bridge = ServoBridge(BridgeConfig(uart_mode="direct"))
        t = 1.0
        bridge.handle_pi_packet(_pi_bytes(1, x=0.5, y=-1.0, mode="vel"), t)
        f = unpack_servo_cmd(bridge.step(0.02, t))
        self.assertEqual((f.mode, f.flags, f.pan, f.tilt), (MODE_VEL, FLAG_ENABLE, 500, -1000))

        # Shutdown frame in direct vel mode stops velocity safely
        sd = unpack_servo_cmd(bridge.build_safe_shutdown_frame())
        self.assertEqual((sd.mode, sd.pan, sd.tilt), (MODE_VEL, 0, 0))


class TestEndToEndPTY(unittest.TestCase):
    def test_udp_to_pty_mock_stm32_roundtrip(self):
        master_fd, slave_fd = os.openpty()
        slave_path = os.ttyname(slave_fd)

        # Pick an ephemeral UDP port
        tmp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        tmp_sock.bind(("127.0.0.1", 0))
        udp_port = tmp_sock.getsockname()[1]
        tmp_sock.close()

        cfg = BridgeConfig(
            udp_host="127.0.0.1",
            udp_port=udp_port,
            serial_port=slave_path,
            baudrate=115200,
            tx_rate_hz=50.0,
            log_interval_s=0.0,
        )
        runner = BridgeRunner(cfg)
        bridge_thread = threading.Thread(target=runner.run, daemon=True)
        bridge_thread.start()

        stop_mock = threading.Event()
        received_cmds = []

        def mock_stm32():
            buf = bytearray()
            while not stop_mock.is_set():
                try:
                    chunk = os.read(master_fd, 64)
                except BlockingIOError:
                    time.sleep(0.005)
                    continue
                except OSError:
                    break
                if not chunk:
                    time.sleep(0.005)
                    continue
                buf.extend(chunk)
                while len(buf) >= 12:
                    idx = buf.find(b"\xAA\x55")
                    if idx < 0:
                        buf.clear()
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < 12:
                        break
                    frame = bytes(buf[:12])
                    cmd = unpack_servo_cmd(frame)
                    if cmd is None:
                        del buf[:1]
                        continue
                    del buf[:12]
                    received_cmds.append(cmd)
                    stat = pack_servo_stat(
                        cmd.seq, STAT_OK, FLAG_ENABLE, cmd.pan, cmd.tilt
                    )
                    os.write(master_fd, stat)

        os.set_blocking(master_fd, False)
        mock_thread = threading.Thread(target=mock_stm32, daemon=True)
        mock_thread.start()

        pi_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        pi_sock.settimeout(0.5)
        try:
            time.sleep(0.15)  # wait for bridge socket + serial open
            # Send absolute angle command: pan=202.5° (x=0.5), tilt=67.5° (y=-0.5)
            pi_sock.sendto(
                _pi_bytes(10, x=0.5, y=-0.5, mode="abs"), ("127.0.0.1", udp_port)
            )
            ack1 = json.loads(pi_sock.recvfrom(1024)[0].decode("utf-8"))
            self.assertEqual(ack1["ack_seq"], 10)

            # Allow a couple of 20 ms ticks for mock STM32 to receive & echo STAT
            time.sleep(0.15)

            pi_sock.sendto(
                _pi_bytes(11, x=0.5, y=-0.5, mode="abs"), ("127.0.0.1", udp_port)
            )
            ack2 = json.loads(pi_sock.recvfrom(1024)[0].decode("utf-8"))
            self.assertEqual(ack2["ack_seq"], 11)
            self.assertTrue(ack2["stm_ok"])
            self.assertAlmostEqual(ack2["pan_deg"], 202.5, places=1)
            self.assertAlmostEqual(ack2["tilt_deg"], 67.5, places=1)
            self.assertFalse(ack2["estop"])
            self.assertTrue(any(c.pan == 2025 and c.tilt == 675 for c in received_cmds))
        finally:
            pi_sock.close()
            runner._stop = True
            stop_mock.set()
            bridge_thread.join(timeout=2.0)
            mock_thread.join(timeout=2.0)
            os.close(master_fd)
            os.close(slave_fd)


if __name__ == "__main__":
    unittest.main()
