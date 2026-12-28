# 듀얼 카메라 저지연 하드웨어 MJPEG 스트리밍 관리 폴더 (`nvjpegenc`)

Qt 등 H.264 미지원 클라이언트에서 최소 지연으로 수신할 수 있도록 Jetson 하드웨어 JPEG 인코더(`nvjpegenc`) 기반 **HTTP MJPEG** 서버로 구성되어 있습니다. 두 대의 USB 카메라를 물리 USB 포트 고정 경로(`/dev/v4l/by-path/...`)로 매핑해 `/frontCam`과 `/rearCam`을 동시에 송출합니다.

부팅 시 자동 실행은 꺼져 있으며(`disabled`), 원할 때만 수동으로 켜고 끌 수 있습니다.

## 폴더 구성
- `mjpeg.conf` : `FRONT_CAM_DEVICE`, `REAR_CAM_DEVICE`, 해상도, FPS, JPEG 화질, 포트(`8081`) 설정 (`sudo` 없이 편집 가능)
- `mjpeg_server.py` : GStreamer(`nvvidconv` + `nvjpegenc`) + 초저지연 듀얼 HTTP MJPEG 서버 (`TCP_NODELAY`, 최신 프레임만 전송)
- `start.sh` / `stop.sh` / `restart.sh` : 스트리밍 서버 시작·중지·재시작
- `status.sh` / `logs.sh` : 카메라 인식, 상태, 접속 URL, 실시간 로그 확인
- `verify_stream.sh` : `/health`, `/frontCam/snapshot.jpg`, `/rearCam/snapshot.jpg`, 동시 스트림 FPS 및 CPU/메모리 검증
- `mjpeg-stream.service` : systemd 유닛 파일 링크 (`/etc/systemd/system/mjpeg-stream.service`)
- `mediamtx.yml` : 기존 RTSP/WebRTC(MediaMTX) 설정 백업

## 빠른 사용법 (어느 경로에서든 `cam-stream` 실행 가능)
```bash
cam-stream start            # 듀얼 HTTP MJPEG 스트리밍 시작
cam-stream stop             # 스트리밍 중지
cam-stream restart          # 설정 변경 후 재시작
cam-stream status           # 카메라·서비스 상태 및 HTTP URL 확인
cam-stream logs             # 실시간 로그 확인
cam-stream verify           # 스냅샷, frontCam/rearCam 동시 FPS, CPU/RAM 검증
cam-stream edit             # mjpeg.conf 편집 (앞/뒤 카메라 교체 등)
cam-stream autoboot on|off  # 부팅 자동 실행 켜기/끄기 (기본: off)
```

## 접속 주소 (포트 `8081`, `Detecting_Person`의 `:8080`과 분리)
- **전면 카메라 (MJPEG)**: `http://<Jetson_IP>:8081/frontCam` *(스냅샷: `/frontCam/snapshot.jpg`)*
- **후면 카메라 (MJPEG)**: `http://<Jetson_IP>:8081/rearCam` *(스냅샷: `/rearCam/snapshot.jpg`)*
- **상태 JSON**: `http://<Jetson_IP>:8081/health`
- **웹 브라우저 동시 프리뷰**: `http://<Jetson_IP>:8081/`

## 앞/뒤 카메라가 바뀌었을 때
1. `cam-stream edit`으로 [mjpeg.conf](file:///home/jetson/Jetson/pi_camera_stream/mjpeg.conf)에서 `FRONT_CAM_DEVICE`와 `REAR_CAM_DEVICE` 값을 서로 바꿉니다.
2. `cam-stream restart`로 반영합니다.
