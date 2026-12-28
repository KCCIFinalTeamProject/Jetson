# SLAMTEC LiDAR + ROS 2 Jazzy 자율주행 구현 작업 순서

> **워크스페이스 경로**: `/home/jetson/lidar_nav_ws`  
> **ROS 2 배포판**: ROS 2 Jazzy (`/opt/ros/jazzy`)  
> **확인된 장치**: `Silicon Labs CP210x UART Bridge` (`/dev/ttyUSB0`)

---

## 1. 전체 시스템 아키텍처 및 데이터 흐름

ROS 2 기반 2D 라이다 자율주행은 크게 **센서/베이스 연동 → TF 및 오도메트리 구성 → SLAM 지도 작성 → Nav2 자율주행** 순서로 진행됩니다.

```mermaid
flowchart LR
    subgraph Hardware["하드웨어 및 드라이버"]
        LIDAR["SLAMTEC LiDAR\n(sllidar_ros2)"]
        BASE["모터/엔코더 제어기\n(Base Driver)"]
        IMU["IMU (선택)"]
    end

    subgraph Core["로봇 상태 및 TF"]
        URDF["URDF / Xacro\n(robot_state_publisher)"]
        EKF["robot_localization\n(EKF, 선택)"]
    end

    subgraph Mapping["Phase A: 지도 작성"]
        SLAM["slam_toolbox"]
        MAPFILE["저장된 지도\n(.yaml / .pgm)"]
    end

    subgraph Navigation["Phase B: 자율주행 (Nav2)"]
        MAPSRV["map_server"]
        AMCL["AMCL (위치 추정)"]
        NAV2["Nav2 Stack\n(Costmap / Planner / Controller)"]
    end

    LIDAR -->|"/scan"| SLAM
    LIDAR -->|"/scan"| AMCL
    LIDAR -->|"/scan"| NAV2
    BASE -->|"/odom"| EKF
    IMU -->|"/imu/data"| EKF
    EKF -->|"/odometry/filtered & TF"| SLAM
    EKF -->|"/odometry/filtered & TF"| AMCL
    EKF -->|"/odometry/filtered & TF"| NAV2
    URDF -->|"/tf_static"| SLAM
    URDF -->|"/tf_static"| NAV2
    SLAM -->|"map_saver_cli"| MAPFILE
    MAPFILE --> MAPSRV
    MAPSRV -->|"/map"| AMCL
    MAPSRV -->|"/map"| NAV2
    AMCL -->|"TF: map -> odom"| NAV2
    NAV2 -->|"/cmd_vel"| BASE
```

---

## 2. 단계별 작업 순서

### Step 0. 환경 준비 및 USB 포트 고정 (udev 규칙)

현재 Jetson에 SLAMTEC 라이다의 USB-UART 어댑터(`10c4:ea60`, CP210x)가 `/dev/ttyUSB0`으로 인식되어 있습니다. 재부팅이나 다른 USB 장치 연결 시 포트 번호가 바뀌지 않도록 고정합니다.

1. **시리얼 접근 권한 확인 및 추가**
   ```bash
   sudo usermod -aG dialout $USER
   # 적용을 위해 재로그인 또는 재부팅 필요
   ```

2. **udev 규칙 등록 (`/dev/rplidar` 심볼릭 링크 생성)**
   ```bash
   echo 'KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", SYMLINK+="rplidar"' \
     | sudo tee /etc/udev/rules.d/99-rplidar.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ls -l /dev/rplidar
   ```

3. **필수 ROS 2 패키지 설치**
   ```bash
   sudo apt update
   sudo apt install -y \
     ros-jazzy-slam-toolbox \
     ros-jazzy-navigation2 \
     ros-jazzy-nav2-bringup \
     ros-jazzy-robot-localization \
     ros-jazzy-xacro \
     ros-jazzy-tf2-tools \
     ros-jazzy-teleop-twist-keyboard
   ```

---

### Step 1. SLAMTEC 라이다 드라이버 설치 및 `/scan` 검증

SLAMTEC 공식 ROS 2 드라이버인 `sllidar_ros2`를 워크스페이스에 빌드합니다.

1. **드라이버 클론 및 빌드**
   ```bash
   cd /home/jetson/lidar_nav_ws/src
   git clone https://github.com/Slamtec/sllidar_ros2.git
   cd /home/jetson/lidar_nav_ws
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

2. **모델별 실행 파라미터 확인**
   SLAMTEC 모델에 따라 통신 속도(Baudrate)와 Launch 파일이 다릅니다.

   | 모델 | 권장 Launch 파일 | 기본 Baudrate |
   | :--- | :--- | :--- |
   | **RPLIDAR A1 / A2M8** | `sllidar_a1_launch.py` / `sllidar_a2m8_launch.py` | `115200` |
   | **RPLIDAR A2M12 / A3 / S1** | `sllidar_a2m12_launch.py` / `sllidar_a3_launch.py` / `sllidar_s1_launch.py` | `256000` |
   | **RPLIDAR C1** | `sllidar_c1_launch.py` | `460800` |
   | **RPLIDAR S2 / S3** | `sllidar_s2_launch.py` / `sllidar_s3_launch.py` | `1000000` |

   실행 예시 (A1 기준):
   ```bash
   ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/rplidar frame_id:=laser
   ```

3. **데이터 정상 수신 확인**
   - 토픽 발행 주기 확인 (보통 5~15 Hz):
     ```bash
     ros2 topic hz /scan
     ```
   - 메시지 1프레임 구조 확인 (`angle_min`, `angle_max`, `range_min`, `range_max`, `ranges`):
     ```bash
     ros2 topic echo /scan --once
     ```
   - RViz2에서 Fixed Frame을 `laser`로 두고 `LaserScan` 디스플레이(`/scan`)를 추가해 주변 벽면 형상이 정상적으로 찍히는지 확인합니다.

---

### Step 2. 로봇 모델(URDF/Xacro) 및 TF 트리 구성

Nav2와 SLAM은 센서 데이터가 로봇 중심(`base_link`)으로부터 어디에 위치하는지 정확히 알아야 합니다.

1. **표준 TF 트리 구조**
   ```text
   map
    └── odom              (AMCL 또는 slam_toolbox가 발행)
         └── base_footprint (베이스 드라이버 또는 EKF가 발행)
              └── base_link  (URDF 고정 변환)
                   ├── laser (URDF 고정 변환: 라이다 장착 위치/각도)
                   └── imu_link (선택)
   ```

2. **라이다 장착 오프셋 측정 및 URDF 반영**
   - `base_link` 중심에서 라이다 중심까지의 `(x, y, z)` 거리(m 단위)를 측정합니다.
   - 라이다의 0도 방향이 로봇의 정면(`+X`)과 일치하는지 확인하고, 회전 장착되어 있다면 `rpy`의 `yaw` 값을 라디안 단위로 입력합니다 (예: 180도 반대 장착 시 `3.14159`).
   - 로봇 차체 외곽 치수(바퀴 간격, 폭, 길이)를 정의합니다.

3. **TF 트리 검증**
   ```bash
   ros2 run tf2_tools view_frames
   ```
   생성된 PDF/그래프에서 끊어진 링크나 순환 참조가 없는지 확인합니다.

---

### Step 3. 주행계(Odometry) 및 베이스 제어기 연동

자율주행을 위해서는 로봇이 **얼마나 이동했는지(`/odom`)**와 **어떻게 움직일지(`/cmd_vel`)**를 처리하는 베이스 노드가 필요합니다.

1. **모터/엔코더 베이스 드라이버 구성**
   - **구독**: `/cmd_vel` (`geometry_msgs/msg/Twist`) → 좌/우 바퀴 목표 속도(또는 조향각+속도)로 변환하여 모터 구동
   - **발행**: `/odom` (`nav_msgs/msg/Odometry`) 및 `odom -> base_footprint` TF 브로드캐스트
   - *(참고)* 만약 초기 테스트 단계에서 휠 엔코더가 없다면, 임시로 `rf2o_laser_odometry` 같은 2D 라이다 오도메트리 패키지로 `/odom`을 생성할 수 있습니다. (단, 실주행 안정성을 위해 휠 엔코더 + IMU 조합을 강력히 권장합니다.)

2. **센서 퓨전 (선택, 권장)**
   - IMU가 있다면 `robot_localization`의 `ekf_node`를 사용해 휠 오도메트리와 IMU 각속도/자세를 융합하면 회전 시 맵 틀어짐이 크게 줄어듭니다.

3. **오도메트리 캘리브레이션 (필수 검증)**
   - **직진 테스트**: 로봇을 실제로 정확히 1.0 m 직진시킨 뒤 `/odom`의 `x` 변화량과 비교 (오차 2% 이내로 바퀴 반지름 튜닝).
   - **회전 테스트**: 로봇을 제자리에서 정확히 360도 회전시킨 뒤 `/odom`의 `yaw` 변화량과 비교 (오차 2% 이내로 윤거 `wheel_separation` 튜닝).
   - **RViz2 검증**: Fixed Frame을 `odom`으로 두고 LaserScan의 Decay Time을 10~20초로 설정한 상태에서 로봇을 회전시켰을 때 벽면 잔상이 겹쳐지지 않고 깔끔하게 유지되어야 합니다.

---

### Step 4. 2D SLAM으로 지도 작성 (Mapping)

라이다(`/scan`), TF, 오도메트리(`/odom`)가 모두 정상 동작하면 지도를 작성합니다.

1. **SLAM Toolbox 실행**
   ```bash
   ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
   ```

2. **수동 주행(Teleop)으로 공간 스캔**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```
   - **주행 팁**: 급가속/급회전을 피하고 천천히 주행합니다. 특히 회전 속도를 낮추면 스캔 매칭 정확도가 올라갑니다.
   - 출발 지점으로 다시 돌아오는 **루프 클로저(Loop Closure)**를 한 번 이상 수행하면 전체 지도 뒤틀림이 보정됩니다.

3. **지도 저장**
   ```bash
   mkdir -p /home/jetson/lidar_nav_ws/maps
   ros2 run nav2_map_server map_saver_cli -f /home/jetson/lidar_nav_ws/maps/my_map
   ```
   - 결과물: `my_map.yaml` (해상도, 원점 좌표 등 메타데이터) + `my_map.pgm` (점유 격자 이미지)

---

### Step 5. Nav2 자율주행 스택 구성 및 파라미터 튜닝

저장된 지도를 기반으로 목표 지점까지 장애물을 회피하며 주행하는 **Nav2**를 구성합니다.

1. **Nav2 핵심 구성 요소**
   - **Map Server**: 저장된 `.yaml`/`.pgm` 지도를 `/map` 토픽으로 제공
   - **AMCL**: 파티클 필터 기반으로 라이다 스캔과 지도를 대조해 로봇의 전역 위치(`map -> odom`) 추정
   - **Global / Local Costmap**: 정적 지도 + 실시간 `/scan` 장애물을 비용 지도로 변환
   - **Planner Server**: 시작점 → 목표점까지의 전역 경로 생성 (`NavFn` 또는 `SmacPlanner2D`)
   - **Controller Server**: 전역 경로를 따라 장애물을 피하며 `/cmd_vel` 생성 (`RegulatedPurePursuit`, `DWB`, 또는 `MPPI`)
   - **Behavior Server**: 경로가 막혔을 때 제자리 회전, 후진, 대기 등 복구 동작 수행

2. **`nav2_params.yaml` 주요 튜닝 항목**
   - **로봇 크기**: `robot_radius` (원형 로봇) 또는 `footprint` (사각형 로봇의 꼭짓점 좌표)를 실제 차체보다 약간의 여유(2~5 cm)를 두고 설정
   - **Inflation Layer**: `inflation_radius`, `cost_scaling_factor` (장애물로부터 얼마나 떨어져 주행할지 결정)
   - **속도 및 가속도 제한**: `max_vel_x`, `max_vel_theta`, `acc_lim_x`, `acc_lim_theta`를 실제 모터 성능에 맞게 보수적으로 시작
   - **AMCL**: `scan_topic: /scan`, `base_frame_id: base_footprint`, `odom_frame_id: odom` 등 TF 프레임 이름 일치 확인
   - **라이다 범위 필터링**: 로봇 차체 일부(기둥 등)가 라이다에 찍힌다면 `laser_filters`로 해당 각도 구간이나 근거리(`range_min`)를 마스킹 처리

3. **Nav2 실행**
   ```bash
   ros2 launch nav2_bringup bringup_launch.py \
     use_sim_time:=false \
     map:=/home/jetson/lidar_nav_ws/maps/my_map.yaml \
     params_file:=/home/jetson/lidar_nav_ws/src/robot_navigation/config/nav2_params.yaml
   ```

---

### Step 6. 자율주행 통합 테스트 및 검증 체크리스트

1. **초기 위치 추정 (2D Pose Estimate)**
   - RViz2에서 `2D Pose Estimate` 도구로 로봇의 현재 위치와 방향을 지도 위에 지정합니다.
   - 라이다 스캔 점들이 지도의 벽면과 정확히 겹쳐지는지 확인합니다.

2. **목표 지점 주행 (Nav2 Goal)**
   - 가까운 직선 거리(1~2 m)부터 시작해 `Nav2 Goal`로 목표를 지정합니다.
   - `/cmd_vel` 출력과 실제 로봇의 주행 안정성을 확인합니다.

3. **장애물 회피 및 복구 동작 테스트**
   - 주행 경로 중간에 지도에 없던 장애물(박스 등)을 두어 Local Costmap에 즉시 반영되고 우회 경로를 생성하는지 확인합니다.
   - 경로를 완전히 막았을 때 정지 및 Recovery Behavior가 안전하게 작동하는지 확인합니다.

4. **Jetson Orin Nano 최적화 체크**
   - CPU 부하가 높다면 Local Costmap의 `update_frequency` / `publish_frequency` (예: 5 Hz)와 `resolution` (예: 0.05 m)을 조정합니다.
   - RViz2는 가능하면 Jetson 본체가 아닌 동일 네트워크의 개발 PC에서 원격 실행(`ROS_DOMAIN_ID` 동일 설정)하여 Jetson 연산 자원을 절약합니다.

---

## 3. 권장 워크스페이스 구조 (`/home/jetson/lidar_nav_ws`)

앞으로 작업할 패키지들은 아래와 같이 역할별로 분리하는 것을 권장합니다.

```text
/home/jetson/lidar_nav_ws/
├── docs/
│   └── autonomous_navigation_workflow.md   # 현재 작업 가이드 문서
├── maps/                                   # SLAM으로 저장한 지도 (.yaml, .pgm)
└── src/
    ├── sllidar_ros2/                       # SLAMTEC 공식 라이다 드라이버
    ├── robot_description/                  # URDF/Xacro 모델 및 TF 설정
    ├── robot_base/                         # 모터 제어(/cmd_vel) 및 오도메트리(/odom) 노드
    └── robot_navigation/                   # SLAM, Nav2, 통합 launch 및 config(.yaml)
```
