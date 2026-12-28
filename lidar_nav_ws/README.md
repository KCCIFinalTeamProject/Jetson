# `/home/jetson/lidar_nav_ws_now` — 모듈형 ROS 2 Jazzy 자율주행 워크스페이스

무선 컨트롤러(Wi-Fi UDP/TCP) 명령을 **`twist_mux` 우선순위 중재**를 거쳐 현재는 **OpenCR**로, 추후에는 **STM32H767ZI(SocketCAN `can0`)**로 내보낼 수 있도록 구성된 모듈형 워크스페이스입니다.

모든 하드웨어 조합이 **동일한 ROS 2 인터페이스**를 유지합니다:
- `/scan` (`sensor_msgs/msg/LaserScan`, `frame_id: laser`)
- `/cmd_vel` (`geometry_msgs/msg/Twist`, `twist_mux` 최종 출력)
- `/odom` (`nav_msgs/msg/Odometry`, `odom -> base_footprint` TF)
- `/joint_states` (`wheel_left_joint`, `wheel_right_joint`)

---

## 1. 제어 명령 흐름 및 `twist_mux` 우선순위

```text
[무선 컨트롤러 (Wi-Fi)] --UDP:9000 / TCP:9001--> remote_cmd_bridge --/cmd_vel_remote (100)--+
                                                                     --/e_stop (lock 255)----+
[로컬 WASD 키보드]      --wasd_teleop-------------------------------/cmd_vel_teleop (80)----+--> twist_mux --> /cmd_vel --> OpenCR (현재)
[Nav2 자율주행]         --collision_monitor-------------------------/cmd_vel_nav (10)--------+                           --> STM32 CAN (추후)
```

| 입력 이름 | 토픽 | 타임아웃 | 우선순위 | 비고 |
| :--- | :--- | :--- | :--- | :--- |
| `e_stop` (Lock) | `/e_stop` (`std_msgs/Bool`) | `0.0` | **255** | 비상정지 시 모든 주행 명령 차단 |
| `remote` | `/cmd_vel_remote` (`Twist`) | `0.5 s` | **100** | 무선 수동 조작 (자율주행보다 최우선) |
| `teleop` | `/cmd_vel_teleop` (`Twist`) | `0.5 s` | **80** | 로컬 `wasd_teleop` |
| `navigation` | `/cmd_vel_nav` (`Twist`) | `0.5 s` | **10** | Nav2 자율주행 |

> **참고**: ROS 2 Jazzy `twist_mux` 4.5.0은 `use_stamped` 기본값이 `true`이므로 `src/robot_base/config/twist_mux.yaml`에 **`use_stamped: false`**를 명시해 일반 `Twist`로 통일해 두었습니다.

---

## 2. 하드웨어 전환 매트릭스 및 udev 고정 포트

규칙 파일: `/etc/udev/rules.d/99-robot-devices.rules` (USB 포트 위치와 무관하게 고정)

| 구분 | 런치 인자 | 현재 (임시) | 추후 (최종) |
| :--- | :--- | :--- | :--- |
| **라이다** | `lidar_type` | `lds01` (`/dev/lds01`, CP2102 serial `0001`) | `c1m1_r2` (`/dev/rplidar`, CP2102N serial `787fb3374270f011a61c90301045c30f`, `460800`) |
| **메인 MCU** | `base_mode` | `opencr` (`/dev/opencr`, ROBOTIS OpenCR, DXL2 ID `200`, `1000000`) | `stm32` (`can0`, SocketCAN `500 kbps`) |
| **기타 모드** | `base_mode` | `rf2o` (스캔 오도메트리) / `dummy` (가상 적분) / `stm32_serial` (시리얼 예비) | — |

---

## 3. 무선 컨트롤러 프로토콜 (Wi-Fi UDP 9000 / TCP 9001)

`remote_cmd_bridge`는 `0.0.0.0`의 **UDP `9000`**, **TCP `9001`**을 동시에 수신하며, JSON ACK(`{"ok": true, "vx": ..., "wz": ..., "estop": ...}\n`)를 응답합니다.

### 지원 포맷
- **JSON**:
  - `{"vx": 0.15, "wz": -0.30}` *(또는 `linear`/`angular`)*
  - `{"cmd": "stop"}`, `{"cmd": "estop"}` *(또는 `{"estop": true}`)*, `{"cmd": "release"}` *(또는 `{"estop": false}`)*
- **텍스트 / CSV**:
  - `0.15,-0.30` / `CMD,0.15,-0.30` / `V,0.15,-0.30`
  - `STOP` / `ESTOP` / `RELEASE`
  - `W` / `S` / `A` / `D` *(기본 속도 단축 명령)*

### 테스트 예시
```bash
# UDP JSON 전송 (전진 0.15 m/s, 좌회전 0.30 rad/s)
echo '{"vx":0.15,"wz":0.30}' | nc -u -w1 <JETSON_IP> 9000

# 비상정지 / 해제
echo 'ESTOP'   | nc -u -w1 <JETSON_IP> 9000
echo 'RELEASE' | nc -u -w1 <JETSON_IP> 9000

# TCP CSV 전송
printf 'CMD,0.10,-0.20\n' | nc -w1 <JETSON_IP> 9001
```
*(명령이 `0.5 s` 동안 들어오지 않으면 자동 정지하며, `twist_mux` 타임아웃 후 하위 우선순위로 넘어갑니다.)*

---

## 4. 현재 실행 방법 (LDS-01 + OpenCR + 무선 수신 + `twist_mux`)

> 같은 LAN의 기본 `ROS_DOMAIN_ID=0` 간섭을 피하기 위해 모든 터미널에 `export ROS_DOMAIN_ID=42`를 설정하는 것을 권장합니다.

### 터미널 1 — Jetson 메인 실행
```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
source /home/jetson/lidar_nav_ws_now/install/setup.bash

# SSH에서 실행 시 (RViz2 별도 실행)
ros2 launch robot_navigation bringup.launch.py slam:=true

# Jetson 모니터/VNC(:0)에서 RViz2까지 함께 띄울 때
export DISPLAY=:0
export XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority
ros2 launch robot_navigation bringup.launch.py slam:=true rviz:=true
```

### 터미널 2 — 로컬 WASD 키보드 조작 (선택)
```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
source /home/jetson/lidar_nav_ws_now/install/setup.bash

ros2 run robot_base wasd_teleop
```
- `W`/`S`/`A`/`D` 이동, `Space`/`X` 즉시 정지, `+`/`-`/`↑`/`↓` 직진 속도, `]`/`[`/`→`/`←` 회전 속도, `1`/`2`/`3` 프리셋
- 기본 발행 토픽은 `/cmd_vel_teleop`(우선순위 80)이므로 무선 명령(`/cmd_vel_remote`, 우선순위 100)이 들어오면 무선이 우선합니다.

---

## 5. 추후 RPLIDAR C1M1-R2 + STM32H767ZI (CAN)로 전환하기

### 5-1. Jetson `can0` 활성화 (500 kbps 기본)
```bash
/home/jetson/lidar_nav_ws_now/scripts/setup_can0.sh can0 500000
```

### 5-2. STM32H767ZI CAN 프레임 기본 규격 (`stm32_can_node.py`)
프로토콜이 확정되면 `src/robot_base/robot_base/stm32_can_node.py`의 두 메서드만 수정하면 됩니다.
- **TX `0x101` (Jetson → STM32, `<hhBBBB`)**: `vx_mm_s (int16)`, `wz_mrad_s (int16)`, `flags (bit0=enable, bit1=estop)`, 예약 3바이트
- **RX `0x201` (STM32 → Jetson, `<ii`)**: `left_ticks (int32)`, `right_ticks (int32)`
- 치수·엔코더 분해능 설정: `src/robot_base/config/stm32_can_params.yaml`

### 5-3. 전환 실행 (한 줄)
```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
source /home/jetson/lidar_nav_ws_now/install/setup.bash

ros2 launch robot_navigation bringup.launch.py \
  lidar_type:=c1m1_r2 base_mode:=stm32 can_interface:=can0 slam:=true
```
*(오프라인 CAN 테스트용 임시 `vcan0`가 남아 있다면 `sudo ip link del vcan0`으로 정리할 수 있습니다.)*
