import json
import selectors
import socket
import threading
import time
from typing import Dict, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class RemoteCmdBridgeNode(Node):
    """Receive wireless controller commands over Wi-Fi (UDP and/or TCP).

    Publishes:
      - `/cmd_vel_remote` (geometry_msgs/msg/Twist) -> routed through twist_mux (priority 100)
      - `/e_stop`         (std_msgs/msg/Bool)       -> twist_mux lock (priority 255)

    Supported payload formats (UTF-8, newline optional for UDP):
      1. JSON:
         {"vx": 0.15, "wz": -0.30}
         {"linear": 0.15, "angular": -0.30}
         {"estop": true} / {"estop": false}
         {"cmd": "stop" | "estop" | "release"}
      2. Text / CSV:
         0.15,-0.30
         CMD,0.15,-0.30
         V,0.15,-0.30
         STOP | ESTOP | RELEASE
         W | S | A | D  (direction shortcuts using default speeds)
    """

    def __init__(self) -> None:
        super().__init__('remote_cmd_bridge')

        self.declare_parameter('protocol', 'both')
        self.declare_parameter('bind_host', '0.0.0.0')
        self.declare_parameter('udp_port', 9000)
        self.declare_parameter('tcp_port', 9001)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_remote')
        self.declare_parameter('estop_topic', '/e_stop')
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('max_linear_vel', 0.26)
        self.declare_parameter('max_angular_vel', 1.82)
        self.declare_parameter('default_linear_vel', 0.15)
        self.declare_parameter('default_angular_vel', 1.00)
        self.declare_parameter('send_ack', True)

        self.protocol = str(self.get_parameter('protocol').value).lower()
        self.bind_host = str(self.get_parameter('bind_host').value)
        self.udp_port = int(self.get_parameter('udp_port').value)
        self.tcp_port = int(self.get_parameter('tcp_port').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.estop_topic = str(self.get_parameter('estop_topic').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        publish_rate = max(float(self.get_parameter('publish_rate').value), 1.0)
        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.default_linear_vel = float(self.get_parameter('default_linear_vel').value)
        self.default_angular_vel = float(self.get_parameter('default_angular_vel').value)
        self.send_ack = bool(self.get_parameter('send_ack').value)

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.estop_pub = self.create_publisher(Bool, self.estop_topic, 10)

        self._lock = threading.Lock()
        self._vx = 0.0
        self._wz = 0.0
        self._estop = False
        self._active = False
        self._need_zero_flush = False
        self._last_cmd_mono = 0.0

        self._stop_evt = threading.Event()
        self._sel = selectors.DefaultSelector()
        self._tcp_buffers: Dict[socket.socket, bytes] = {}
        self._sockets_to_close = []

        self._setup_sockets()
        self._net_thread = threading.Thread(target=self._network_loop, daemon=True)
        self._net_thread.start()

        self._timer = self.create_timer(1.0 / publish_rate, self._on_timer)

        self.get_logger().info(
            f'RemoteCmdBridge ready (proto={self.protocol}, bind={self.bind_host}, '
            f'udp={self.udp_port}, tcp={self.tcp_port}) -> {self.cmd_vel_topic}, {self.estop_topic}'
        )

    def _setup_sockets(self) -> None:
        if self.protocol in ('udp', 'both'):
            udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            udp_sock.bind((self.bind_host, self.udp_port))
            udp_sock.setblocking(False)
            self._sel.register(udp_sock, selectors.EVENT_READ, data='udp')
            self._sockets_to_close.append(udp_sock)

        if self.protocol in ('tcp', 'both'):
            tcp_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            tcp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            tcp_sock.bind((self.bind_host, self.tcp_port))
            tcp_sock.listen(8)
            tcp_sock.setblocking(False)
            self._sel.register(tcp_sock, selectors.EVENT_READ, data='tcp_accept')
            self._sockets_to_close.append(tcp_sock)

    def _network_loop(self) -> None:
        while not self._stop_evt.is_set():
            try:
                events = self._sel.select(timeout=0.1)
            except (OSError, ValueError):
                break

            for key, _ in events:
                sock = key.fileobj
                tag = key.data
                if tag == 'udp':
                    self._handle_udp(sock)
                elif tag == 'tcp_accept':
                    self._accept_tcp(sock)
                elif tag == 'tcp_client':
                    self._handle_tcp_client(sock)

    def _handle_udp(self, sock: socket.socket) -> None:
        try:
            data, addr = sock.recvfrom(4096)
        except OSError:
            return
        text = data.decode('utf-8', errors='ignore').strip()
        if not text:
            return
        ack = self._process_payload(text, source=f'udp:{addr[0]}:{addr[1]}')
        if self.send_ack:
            try:
                sock.sendto((json.dumps(ack) + '\n').encode('utf-8'), addr)
            except OSError:
                pass

    def _accept_tcp(self, server_sock: socket.socket) -> None:
        try:
            conn, addr = server_sock.accept()
        except OSError:
            return
        conn.setblocking(False)
        self._tcp_buffers[conn] = b''
        self._sel.register(conn, selectors.EVENT_READ, data='tcp_client')
        self.get_logger().info(f'TCP controller connected: {addr[0]}:{addr[1]}')

    def _handle_tcp_client(self, conn: socket.socket) -> None:
        try:
            chunk = conn.recv(4096)
        except OSError:
            chunk = b''

        if not chunk:
            self._close_tcp_client(conn)
            return

        buf = self._tcp_buffers.get(conn, b'') + chunk
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            text = line.decode('utf-8', errors='ignore').strip()
            if not text:
                continue
            ack = self._process_payload(text, source='tcp')
            if self.send_ack:
                try:
                    conn.sendall((json.dumps(ack) + '\n').encode('utf-8'))
                except OSError:
                    self._close_tcp_client(conn)
                    return

        # Keep buffer bounded if client sends malformed data without newline
        if len(buf) > 4096:
            buf = b''
        self._tcp_buffers[conn] = buf

    def _close_tcp_client(self, conn: socket.socket) -> None:
        try:
            self._sel.unregister(conn)
        except Exception:
            pass
        self._tcp_buffers.pop(conn, None)
        try:
            conn.close()
        except OSError:
            pass
        self.get_logger().info('TCP controller disconnected')

    def _parse_message(self, text: str) -> Tuple[bool, Optional[str], Optional[float], Optional[float], Optional[bool]]:
        """Parse JSON or text payload.

        Returns: (ok, error_or_none, vx_or_none, wz_or_none, estop_or_none)
        """
        if text.startswith('{'):
            try:
                obj = json.loads(text)
            except json.JSONDecodeError as exc:
                return False, f'invalid_json: {exc}', None, None, None
            if not isinstance(obj, dict):
                return False, 'json_must_be_object', None, None, None

            estop = None
            if 'estop' in obj:
                estop = bool(obj['estop'])

            cmd = str(obj.get('cmd', '')).strip().lower()
            if cmd == 'estop':
                return True, None, 0.0, 0.0, True
            if cmd == 'release':
                return True, None, 0.0, 0.0, False
            if cmd == 'stop':
                return True, None, 0.0, 0.0, estop

            vx_raw = obj.get('vx', obj.get('linear', None))
            wz_raw = obj.get('wz', obj.get('angular', None))
            if vx_raw is None and wz_raw is None:
                if estop is not None:
                    return True, None, 0.0 if estop else None, 0.0 if estop else None, estop
                return False, 'missing_vx_wz_or_cmd', None, None, None

            try:
                vx = float(vx_raw) if vx_raw is not None else 0.0
                wz = float(wz_raw) if wz_raw is not None else 0.0
            except (TypeError, ValueError):
                return False, 'invalid_numeric_velocity', None, None, None
            return True, None, vx, wz, estop

        upper = text.upper()
        if upper in ('STOP', 'X', ' '):
            return True, None, 0.0, 0.0, None
        if upper == 'ESTOP':
            return True, None, 0.0, 0.0, True
        if upper == 'RELEASE':
            return True, None, 0.0, 0.0, False
        if upper == 'W':
            return True, None, self.default_linear_vel, 0.0, None
        if upper == 'S':
            return True, None, -self.default_linear_vel, 0.0, None
        if upper == 'A':
            return True, None, 0.0, self.default_angular_vel, None
        if upper == 'D':
            return True, None, 0.0, -self.default_angular_vel, None

        parts = [p.strip() for p in text.split(',')]
        if parts[0].upper() in ('CMD', 'V') and len(parts) == 3:
            parts = parts[1:]
        if len(parts) == 2:
            try:
                return True, None, float(parts[0]), float(parts[1]), None
            except ValueError:
                return False, 'invalid_csv_velocity', None, None, None

        return False, f'unrecognized_command: {text}', None, None, None

    def _process_payload(self, text: str, source: str) -> dict:
        ok, err, vx, wz, estop = self._parse_message(text)
        if not ok:
            self.get_logger().warn(f'Ignored payload from {source}: {err}')
            return {'ok': False, 'error': err}

        publish_estop_val: Optional[bool] = None
        now = time.monotonic()

        with self._lock:
            if estop is not None and estop != self._estop:
                self._estop = estop
                publish_estop_val = estop
                self.get_logger().warn(f'E-STOP {"ENGAGED" if estop else "RELEASED"} by {source}')
            elif estop is not None:
                publish_estop_val = estop

            if self._estop:
                self._vx = 0.0
                self._wz = 0.0
                self._active = False
                self._need_zero_flush = True
            elif vx is not None and wz is not None:
                clamped_vx = _clamp(vx, -self.max_linear_vel, self.max_linear_vel)
                clamped_wz = _clamp(wz, -self.max_angular_vel, self.max_angular_vel)
                self._vx = clamped_vx
                self._wz = clamped_wz
                self._last_cmd_mono = now
                if clamped_vx == 0.0 and clamped_wz == 0.0:
                    self._active = False
                    self._need_zero_flush = True
                else:
                    self._active = True
                    self._need_zero_flush = False

            resp = {
                'ok': True,
                'vx': round(self._vx, 4),
                'wz': round(self._wz, 4),
                'estop': self._estop,
            }

        if publish_estop_val is not None:
            msg = Bool()
            msg.data = publish_estop_val
            self.estop_pub.publish(msg)

        return resp

    def _publish_twist(self, vx: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def _on_timer(self) -> None:
        now = time.monotonic()
        to_publish: Optional[Tuple[float, float]] = None

        with self._lock:
            if self._active:
                if (now - self._last_cmd_mono) > self.cmd_timeout:
                    self._vx = 0.0
                    self._wz = 0.0
                    self._active = False
                    to_publish = (0.0, 0.0)
                else:
                    to_publish = (self._vx, self._wz)
            elif self._need_zero_flush:
                self._need_zero_flush = False
                to_publish = (0.0, 0.0)

        if to_publish is not None:
            self._publish_twist(to_publish[0], to_publish[1])

    def destroy_node(self) -> bool:
        self._stop_evt.set()
        try:
            self._publish_twist(0.0, 0.0)
        except Exception:
            pass
        if self._net_thread.is_alive():
            self._net_thread.join(timeout=1.0)
        for conn in list(self._tcp_buffers.keys()):
            self._close_tcp_client(conn)
        for sock in self._sockets_to_close:
            try:
                self._sel.unregister(sock)
            except Exception:
                pass
            try:
                sock.close()
            except OSError:
                pass
        self._sel.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RemoteCmdBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
