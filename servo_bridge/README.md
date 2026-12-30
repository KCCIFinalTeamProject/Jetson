# Jetson Orin Nano Pan/Tilt 270° 서보 + 솔레노이드 브리지 (`v1.2`)

ROS2와 완전히 독립된(Non-ROS2) standalone 브리지입니다.  
- 서보 UART1 명세서: [servo_comm_protocol.md](../docs/servo_comm_protocol.md)
- **Pi ↔ Jetson 듀얼 조이스틱(컨트롤러 1개) 통합 명세서 (방식 A)**: [pi_jetson_dual_controller_protocol.md](../docs/pi_jetson_dual_controller_protocol.md)

```text
Raspberry Pi --(UDP :9000, JSON)--> ROS2 remote_cmd_bridge (주행, twist_mux 100) --> OpenCR / STM32 CAN
Raspberry Pi --(UDP :5005, JSON)--> Non-ROS2 Jetson/servo_bridge/bridge.py (서보+솔레노이드) --> UART1 /dev/ttyTHS1 --> STM32F767ZI
```

## 파일 구성

- `protocol.py` — CRC-16/CCITT-FALSE, 12바이트 CMD/STAT 패킹·언패킹, Pi UDP JSON 검증, UART 스트림 재동기화 파서 (`FrameStreamParser`)
- `bridge.py` — 메인 UDP ↔ UART1 브리지 (`BridgeConfig`, `ServoBridge`, `BridgeRunner`)
- `start_servo.sh` / `stop_servo.sh` — 서보 브리지 백그라운드 시작/정상 종료 (`servo_bridge.pid`, `servo_bridge.log`)
- `status.sh` — 방식 A 두 프로세스(주행 `:9000` + 서보 `:5005`) 및 포트/시리얼 상태 확인
- `start_all_remote.sh` — 방식 A 원커맨드 실행 (`servo_bridge` 자동 기동 + ROS2 `base.launch.py` 또는 `--bringup`)
- `test_tools.py` — UART1 루프백, STM32 `v1.1` 테스트 벡터 송신, 가상 Pi UDP 시퀀스, 키보드(WASD) 제어기
- `test_protocol.py` — 단위 테스트 + UDP 소켓/PTY 가상 STM32 종단 간(E2E) 통합 테스트

## 방식 A 통합 운영 (주행 `:9000` + 서보 `:5005`)

```bash
# 두 프로세스 상태 한눈에 확인
/home/jetson/Jetson/servo_bridge/status.sh

# 서보 브리지만 단독 시작/종료
/home/jetson/Jetson/servo_bridge/start_servo.sh
/home/jetson/Jetson/servo_bridge/stop_servo.sh

# 방식 A 원커맨드 실행 (servo_bridge + ROS2 base.launch.py)
/home/jetson/Jetson/servo_bridge/start_all_remote.sh

# LiDAR/SLAM 포함 전체 bringup으로 실행
/home/jetson/Jetson/servo_bridge/start_all_remote.sh --bringup slam:=true
```

## 포그라운드 실행 방법 (디버깅)

### 1) 기본 실행 (권장: Jetson이 목표 각도 `0.0° ~ 270.0°` 계산 후 `MODE_ANGLE` 전송)

```bash
cd /home/jetson/Jetson/servo_bridge
python3 bridge.py
```

### 2) `direct` 모드 (Pi가 `"vel"`일 때 STM32에 `MODE_VEL` `-1000..+1000` 직접 전달)

```bash
python3 bridge.py --uart-mode direct
```

### 3) 시리얼 없이 UDP/로직만 드라이런

```bash
python3 bridge.py --dry-run --verbose
```

## 주요 CLI 옵션

| 옵션 | 기본값 | 설명 |
| --- | --- | --- |
| `--udp-host` / `--udp-port` | `0.0.0.0` / `5005` | Pi UDP 수신 바인드 주소/포트 |
| `--no-ack` | off | Pi로 UDP JSON 상태 응답 비활성화 |
| `--serial-port` / `--baudrate` | `/dev/ttyTHS1` / `115200` | STM32 연결 UART1 설정 |
| `--tx-rate` | `50.0` | STM32 송신 주기 (Hz) |
| `--uart-mode` | `angle` | `angle`: `MODE_ANGLE (0..2700)` / `direct`: `vel` 시 `MODE_VEL (-1000..1000)` |
| `--deadzone` | `0.08` | 조이스틱 데드존 |
| `--pi-timeout-ms` | `300` | Pi 패킷 두절 워치독 (ms) |
| `--stm-timeout-ms` | `500` | STM32 응답 두절 판단 시간 (ms) |
| `--pan-min` / `--pan-max` | `0.0` / `270.0` | Pan 각도 한계 (°) |
| `--tilt-min` / `--tilt-max` | `0.0` / `270.0` | Tilt 각도 한계 (°) |
| `--pan-center` / `--tilt-center` | `135.0` / `135.0` | 중앙 복귀 각도 (°) |
| `--max-speed-dps` | `135.0` | `vel` 모드 최대 각속도 (°/s, 20 ms당 2.7°) |
| `--invert-pan` / `--invert-tilt` | off | 방향 반전 (기구 조립 반대일 때) |
| `--verbose` | off | TX/RX 프레임 HEX 및 드롭 로그 출력 |

## 테스트 명령

```bash
cd /home/jetson/Jetson/servo_bridge

# 1. 단위 + E2E 통합 테스트
python3 -m unittest discover -v

# 2. UART1 루프백 테스트 (J12 Pin 8 <-> Pin 10 점퍼 연결)
python3 test_tools.py --mode loopback

# 3. STM32 테스트 벡터 송신 (v1.1 270° 기준 + CRC 변조 테스트)
python3 test_tools.py --mode stm32-vectors

# 4. 가상 Pi UDP 시퀀스 전송 (다른 터미널에서 bridge.py 실행 중일 때)
python3 test_tools.py --mode fake-pi --host 127.0.0.1

# 5. Jetson 키보드로 직접 조종 (W/S/A/D, C=중앙, Space=E-STOP, M=vel/abs)
python3 test_tools.py --mode keyboard --host 127.0.0.1
```
