# Raspberry Pi ↔ Jetson 듀얼 조이스틱(컨트롤러 1개) 통합 통신 프로토콜 (방식 A: 2프로세스 분리)

- **문서 버전**: `v1.0`
- **작성일**: `2026-12-24`
- **적용 대상**: Raspberry Pi 담당자 (컨트롤러 1개: 조이스틱 2개 — 주행 + 270° 서보) / Jetson 담당자
- **구성 방식**: **방식 A (Jetson 2프로세스 분리 — 권장)**
  - **주행 채널**: ROS2 `remote_cmd_bridge` (`UDP :9000` / `TCP :9001`)
  - **서보 채널**: Non-ROS2 `servo_bridge_now/bridge.py` (`UDP :5005`, `v1.1` 270° 서보)
- **상세 서보 UART1 명세**: [servo_comm_protocol.md](file:///home/jetson/shared/servo_comm_protocol.md)

---

## 1. 개요 및 전체 통신 구조

Raspberry Pi에서는 **하나의 프로그램**에서 **컨트롤러 1개의 조이스틱 2개**(조이스틱 1: 주행용 + 조이스틱 2: 270° 서보용) 입력을 읽어 UDP 소켓 1개로 Jetson의 두 포트(`:9000`, `:5005`)에 각각 송신합니다.  
Jetson은 장애 격리와 실시간성 보장을 위해 주행(ROS2)과 서보(Non-ROS2)를 **별도 프로세스**로 분리하여 실행합니다. *(ROS2/SLAM이 재시작돼도 서보 제어는 끊기지 않습니다.)*

```mermaid
flowchart LR
    subgraph PI["Raspberry Pi (컨트롤러 1개)"]
        C1["조이스틱 1 (주행)"]
        C2["조이스틱 2 (서보)"]
        ES["공통 E-STOP"]
    end

    subgraph JET["Jetson Orin Nano (2프로세스 분리)"]
        R["ROS2 remote_cmd_bridge\n(UDP :9000 / TCP :9001)"]
        M["twist_mux\n(e_stop=255 > remote=100\n> teleop=80 > nav=10)"]
        S["Non-ROS2 servo_bridge\n(UDP :5005, 50 Hz)"]
    end

    BASE["OpenCR (현재)\nSTM32 CAN can0 (추후)"]
    STM["STM32F767ZI USART2\n(270° Pan/Tilt 서보)"]

    C1 -->|"UDP :9000 JSON"| R
    ES -->|"estop=true/false 동시 송신"| R
    R -->|"/cmd_vel_remote, /e_stop"| M
    M -->|"/cmd_vel"| BASE

    C2 -->|"UDP :5005 JSON"| S
    ES -->|"estop=true/false 동시 송신"| S
    S -->|"UART1 /dev/ttyTHS1\n12B Binary + CRC16"| STM
```

### 네트워크 및 포트 요약

| 항목 | 주행 채널 (Drive) | 서보 채널 (Pan/Tilt 270°) |
| :--- | :--- | :--- |
| **Jetson IP** | `10.10.16.134` (유선/LAN) / `10.42.0.1` (AP) | 동일 |
| **프로토콜 / 포트** | **`UDP :9000`** *(선택: `TCP :9001`)* | **`UDP :5005`** |
| **Jetson 담당 프로세스** | ROS2 `remote_cmd_bridge` | Non-ROS2 `servo_bridge_now/bridge.py` |
| **Pi 권장 송신 주기** | `20 Hz` (`50 ms`) | `30 ~ 50 Hz` (`20 ~ 33 ms`) |
| **Jetson 통신 타임아웃** | **`500 ms`** (자동 정지) | **`300 ms`** (속도 0 / 각도 홀드) |
| **응답(ACK) 형식** | JSON + `\n` (`{"ok": ..., "vx": ..., "wz": ..., "estop": ...}\n`) | JSON (`{"ack_seq": ..., "pan_deg": ..., "tilt_deg": ..., "stm_ok": ..., "estop": ...}`) |

---

## 2. 채널 1: 주행 제어 (Pi → Jetson `UDP :9000`)

Jetson의 [remote_cmd_bridge_node.py](file:///home/jetson/lidar_nav_ws_now/src/robot_base/robot_base/remote_cmd_bridge_node.py) 및 [remote_cmd_params.yaml](file:///home/jetson/lidar_nav_ws_now/src/robot_base/config/remote_cmd_params.yaml) 규격과 정확히 일치합니다.

### 2.1 지원 포맷 (UTF-8)

#### A. JSON (권장)

- **속도 명령** (선택적으로 `estop` 포함 가능)
```json
{"vx": 0.15, "wz": -0.30}
```
```json
{"vx": 0.15, "wz": -0.30, "estop": false}
```
- **정지 / 비상정지 / 해제**
```json
{"cmd": "stop"}
{"cmd": "estop"}
{"cmd": "release"}
{"estop": true}
{"estop": false}
```
*(키 이름 `linear`/`angular`도 `vx`/`wz`의 별칭으로 허용됩니다.)*

#### B. 텍스트 / WASD 단축 명령 (디버깅용)

| 텍스트 | 동작 |
| :--- | :--- |
| `W` | 전진 (`vx = +0.15 m/s`, `wz = 0.0`) |
| `S` | 후진 (`vx = -0.15 m/s`, `wz = 0.0`) |
| `A` | 좌회전 (`vx = 0.0`, `wz = +1.00 rad/s`) |
| `D` | 우회전 (`vx = 0.0`, `wz = -1.00 rad/s`) |
| `STOP` / `X` | 즉시 정지 (`vx = 0.0`, `wz = 0.0`) |
| `ESTOP` | 비상정지 활성화 (`/e_stop = true`) |
| `RELEASE` | 비상정지 해제 (`/e_stop = false`) |
| `CMD,<vx>,<wz>` 또는 `<vx>,<wz>` | CSV 속도 명령 (예: `CMD,0.15,-0.30`) |

### 2.2 조이스틱 → `(vx, wz)` 매핑 및 부호 규칙

> **주의 (ROS2 회전 부호)**: ROS2 표준(오른손 법칙)에서는 **좌회전이 `+wz`**, **우회전이 `-wz`**입니다!  
> 조이스틱 오른쪽 입력이 `+1.0`이라면 반드시 **`wz = -drive_x * max_angular_vel`**처럼 **부호를 반전**해야 합니다.

| 조이스틱 입력 | 방향 | ROS2 주행 값 | Jetson 허용 최대치 | 기본 단축키 속도 |
| :--- | :--- | :--- | :---: | :---: |
| `drive_y = +1.0` | 위 (전진) | `vx > 0` | `+0.26 m/s` | `+0.15 m/s` |
| `drive_y = -1.0` | 아래 (후진) | `vx < 0` | `-0.26 m/s` | `-0.15 m/s` |
| `drive_x = -1.0` | 왼쪽 (좌회전) | **`wz > 0`** (CCW) | `+1.82 rad/s` | `+1.00 rad/s` |
| `drive_x = +1.0` | 오른쪽 (우회전) | **`wz < 0`** (CW) | `-1.82 rad/s` | `-1.00 rad/s` |
| `|v| < 0.08` | 데드존 (중립) | `0.0` | — | — |

### 2.3 타임아웃, `twist_mux` 우선순위 및 ACK

- **우선순위 (`twist_mux.yaml`)**: `e_stop` (`255`, Lock) > `remote` (`100`, `:9000`) > `teleop` (`80`, 로컬 WASD) > `navigation` (`10`, Nav2)
- **타임아웃**: `0.5 s` 동안 UDP 명령이 오지 않으면 `remote_cmd_bridge`가 `(0, 0)`으로 정지합니다.
- **ACK 응답 (Jetson → Pi)**: `{"ok": true, "vx": 0.15, "wz": -0.3, "estop": false}\n` *(오류 시 `{"ok": false, "error": "..."}\n`)*

---

## 3. 채널 2: 270° Pan/Tilt 서보 제어 (Pi → Jetson `UDP :5005`, `v1.1`)

Jetson의 [protocol.py](file:///home/jetson/servo_bridge_now/protocol.py) 및 [servo_comm_protocol.md](file:///home/jetson/shared/servo_comm_protocol.md) (`v1.1`) 규격과 정확히 일치합니다.

### 3.1 요청 JSON 스키마 (필수 키 6개 모두 포함)

```json
{"seq": 1024, "x": 0.50, "y": 1.00, "mode": "vel", "center": false, "estop": false}
```

| 필드 | 타입 | 범위 / 허용 값 | 설명 |
| :--- | :---: | :--- | :--- |
| `seq` | `uint32` | `0 ~ 4294967295` | 패킷 순번 (매 전송마다 `+1`, 역전·중복 패킷은 Jetson이 무시) |
| `x` | `float` | `-1.0 ~ +1.0` | 좌(`-1.0`) / 중앙(`0.0`) / 우(`+1.0`) → Pan 서보 |
| `y` | `float` | `-1.0 ~ +1.0` | 하(`-1.0`) / 중앙(`0.0`) / 상(`+1.0`) → Tilt 서보 |
| `mode` | `string` | `"vel"` \| `"abs"` | `"vel"`: 증분/속도 제어(권장 기본), `"abs"`: 절대각(`0~270°`) 제어 |
| `center` | `bool` | `true` \| `false` | `true` 시 Pan/Tilt 중앙(`135.0°`, `135.0°`) 복귀 |
| `estop` | `bool` | `true` \| `false` | `true` 시 비상정지 래치 |

> **참고**: 270° 서보 범위는 `0.0° ~ 270.0°` (중앙 `135.0°`)입니다. Pi는 `seq`, `x`, `y`, `mode`, `center`, `estop` **6개 키를 모두 정확한 타입**(`bool`을 `0/1` 정수로 보내지 않음)으로 보내야 합니다.

### 3.2 타임아웃, E-STOP 해제 조건 및 ACK

- **Pi 워치독**: `300 ms` 이상 UDP 미수신 시 Jetson이 조이스틱 입력을 `(0.0, 0.0)`으로 강제 처리(현재 각도 홀드)
- **STM32 워치독**: `500 ms` 이상 UART 미수신 시 STM32가 `WATCHDOG_TIMEOUT (0x03)`으로 홀드
- **E-STOP 해제 조건**: `estop: false` **그리고** 스틱 중립(`|x| < 0.08` 및 `|y| < 0.08`)이 확인되어야 해제됨
- **ACK 응답 (Jetson → Pi)**: `{"ack_seq": 1024, "pan_deg": 147.5, "tilt_deg": 124.0, "stm_ok": true, "estop": false}` *(줄바꿈 없음)*

---

## 4. 공통 비상정지(E-STOP) 동기화 규약

방식 A에서는 주행과 서보가 별도 포트로 수신하므로, **Pi에서 E-STOP 버튼 상태를 두 포트에 동시에 전달**해야 합니다.

1. **E-STOP 활성화**:
   - `:9000` (주행) → `{"vx": 0.0, "wz": 0.0, "estop": true}` 전송
   - `:5005` (서보) → `{"seq": <n>, "x": 0.0, "y": 0.0, "mode": "vel", "center": false, "estop": true}` 전송
2. **E-STOP 해제**:
   - **조이스틱 2개(주행·서보)가 모두 중립(`|v| < 0.08`)인지 Pi에서 먼저 확인**
   - `:9000` (주행) → `{"vx": 0.0, "wz": 0.0, "estop": false}` 전송
   - `:5005` (서보) → `{"seq": <n>, "x": 0.0, "y": 0.0, "mode": "vel", "center": false, "estop": false}` 전송
3. **E-STOP 중에는** 주행/서보 주기 송신 시에도 `estop: true`와 `(0, 0)` 속도를 유지해 두 프로세스 모두 래치 상태를 유지합니다.

---

## 5. Raspberry Pi 단일 통합 송신 레퍼런스 코드 (Python)

단일 UDP 소켓으로 `:9000`(주행 20 Hz)과 `:5005`(서보 50 Hz)를 동시에 송신하고 ACK를 논블로킹으로 수집하는 예제입니다.

```python
import json
import socket
import time
from typing import Optional, Tuple


def _clamp(v: float, low: float, high: float) -> float:
    return max(low, min(high, v))


def _deadzone(v: float, dz: float = 0.08) -> float:
    return 0.0 if abs(v) < dz else v


class DualJoystickSender:
    """Single-process Raspberry Pi sender for 1 controller (2 joysticks) -> Jetson Way A (Drive :9000 + Servo :5005)."""

    def __init__(
        self,
        jetson_ip: str = "10.10.16.134",
        drive_port: int = 9000,
        servo_port: int = 5005,
        max_linear_vel: float = 0.20,
        max_angular_vel: float = 1.20,
        deadzone: float = 0.08,
    ) -> None:
        self.drive_addr = (jetson_ip, drive_port)
        self.servo_addr = (jetson_ip, servo_port)
        self.max_linear_vel = max_linear_vel
        self.max_angular_vel = max_angular_vel
        self.deadzone = deadzone

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

        self.servo_seq = 0
        self.estop = False
        self.last_drive_ack: Optional[dict] = None
        self.last_servo_ack: Optional[dict] = None

    def set_estop(self, engage: bool, drive_xy: Tuple[float, float] = (0.0, 0.0), servo_xy: Tuple[float, float] = (0.0, 0.0)) -> bool:
        """Engage E-STOP immediately; release only when both sticks are neutral."""
        if engage:
            self.estop = True
        else:
            dx, dy = drive_xy
            sx, sy = servo_xy
            if (
                abs(dx) < self.deadzone
                and abs(dy) < self.deadzone
                and abs(sx) < self.deadzone
                and abs(sy) < self.deadzone
            ):
                self.estop = False
        # Push synchronized state immediately to both ports
        self.send_drive(0.0, 0.0)
        self.send_servo(0.0, 0.0, mode="vel", center=False)
        return self.estop

    def send_drive(self, drive_x: float, drive_y: float) -> dict:
        """drive_x: Left(-1)..Right(+1), drive_y: Back(-1)..Forward(+1)."""
        if self.estop:
            payload = {"vx": 0.0, "wz": 0.0, "estop": True}
        else:
            fx = _deadzone(_clamp(float(drive_x), -1.0, 1.0), self.deadzone)
            fy = _deadzone(_clamp(float(drive_y), -1.0, 1.0), self.deadzone)
            vx = round(fy * self.max_linear_vel, 4)
            # ROS2 convention: Left = +wz (CCW), Right = -wz (CW)
            wz = round(-fx * self.max_angular_vel, 4)
            payload = {"vx": vx, "wz": wz, "estop": False}

        self.sock.sendto(json.dumps(payload).encode("utf-8"), self.drive_addr)
        return payload

    def send_servo(
        self,
        servo_x: float,
        servo_y: float,
        mode: str = "vel",
        center: bool = False,
    ) -> dict:
        """servo_x: Left(-1)..Right(+1), servo_y: Down(-1)..Up(+1)."""
        if mode not in ("vel", "abs"):
            raise ValueError(f"Invalid servo mode: {mode}")

        if self.estop:
            sx, sy, eff_center = 0.0, 0.0, False
        else:
            sx = _deadzone(_clamp(float(servo_x), -1.0, 1.0), self.deadzone)
            sy = _deadzone(_clamp(float(servo_y), -1.0, 1.0), self.deadzone)
            eff_center = bool(center)

        payload = {
            "seq": self.servo_seq,
            "x": round(sx, 4),
            "y": round(sy, 4),
            "mode": mode,
            "center": eff_center,
            "estop": self.estop,
        }
        self.servo_seq = (self.servo_seq + 1) & 0xFFFFFFFF
        self.sock.sendto(json.dumps(payload).encode("utf-8"), self.servo_addr)
        return payload

    def poll_acks(self) -> None:
        """Drain any pending UDP ACKs from Jetson ports :9000 and :5005."""
        while True:
            try:
                data, addr = self.sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                break
            try:
                msg = json.loads(data.decode("utf-8").strip())
            except Exception:
                continue
            if addr[1] == self.drive_addr[1]:
                self.last_drive_ack = msg
            elif addr[1] == self.servo_addr[1]:
                self.last_servo_ack = msg

    def close(self) -> None:
        try:
            self.send_drive(0.0, 0.0)
            self.send_servo(0.0, 0.0, mode="vel", center=False)
        except OSError:
            pass
        self.sock.close()


if __name__ == "__main__":
    sender = DualJoystickSender(jetson_ip="10.10.16.134")
    drive_period = 1.0 / 20.0   # 20 Hz
    servo_period = 1.0 / 50.0   # 50 Hz
    next_drive = time.monotonic()
    next_servo = next_drive
    end_time = next_drive + 2.0

    try:
        while time.monotonic() < end_time:
            now = time.monotonic()
            # Replace with real joystick reads:
            drive_x, drive_y = 0.0, 0.0
            servo_x, servo_y = 0.0, 0.0

            if now >= next_drive:
                sender.send_drive(drive_x, drive_y)
                next_drive = now + drive_period
            if now >= next_servo:
                sender.send_servo(servo_x, servo_y, mode="vel", center=False)
                next_servo = now + servo_period

            sender.poll_acks()
            time.sleep(0.002)
    finally:
        sender.close()
        print("Drive ACK:", sender.last_drive_ack)
        print("Servo ACK:", sender.last_servo_ack)
```

---

## 6. Jetson 실행 및 통합 검증 체크리스트

### 6.1 Jetson 실행 명령

```bash
# 두 프로세스 상태 한눈에 보기 (주행 :9000 + 서보 :5005)
/home/jetson/servo_bridge_now/status.sh

# 서보 브리지만 단독 제어
/home/jetson/servo_bridge_now/start_servo.sh
/home/jetson/servo_bridge_now/stop_servo.sh

# 방식 A 원커맨드 통합 실행 (servo_bridge 자동 기동 + base.launch.py)
/home/jetson/servo_bridge_now/start_all_remote.sh

# 전체 SLAM/LiDAR bringup까지 함께 실행하려면
/home/jetson/servo_bridge_now/start_all_remote.sh --bringup slam:=true
```

### 6.2 통합 검증 체크리스트

1. **포트 리스닝 확인**:
   ```bash
   ss -ulnp | grep -E '9000|5005'
   ```
   - `0.0.0.0:9000` (`remote_cmd_bridge`), `0.0.0.0:5005` (`bridge.py`) 모두 표시되어야 합니다.
2. **주행 단독 테스트**: `drive_y=+1.0` → 전진(`+vx`), `drive_x=-1.0` → 좌회전(`+wz`), `drive_x=+1.0` → 우회전(`-wz`) 확인
3. **서보 단독 테스트**: `servo_x` 좌/우(Pan), `servo_y` 하/상(Tilt), `center: true` → `135.0°`, ACK `stm_ok: true` 확인
4. **동시 조작 테스트**: 주행하면서 Pan/Tilt 동시 조작 시 두 채널 모두 지연/끊김 없음 확인
5. **공통 E-STOP 테스트**: `estop: true` 전송 시 바퀴 정지 + 서보 E-STOP 상태 동시 진입, 중립 복귀 후 `estop: false`로 동시 해제 확인
6. **통신 두절 워치독 테스트**: Pi 프로그램 강제 종료 후 `300 ms` 이내 서보 정지, `500 ms` 이내 주행 정지 확인
