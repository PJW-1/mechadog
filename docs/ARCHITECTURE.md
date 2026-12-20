# 시스템 아키텍처

> 이 문서는 MechDog 순찰 로봇이 어떤 장치로 이루어지고, 판단을 어디에 두며, 코드가 어디에 있는지를 설명한다.
> 결정의 원문은 [DECISIONS](DECISIONS.md), 통신 규약은 [PROTOCOL](PROTOCOL.md), 기능별 판단 흐름은 [FEATURES](FEATURES.md) 에 있다.

## 1. 장치 구성과 스타 구조

![시스템 구성도 — Host PC 를 가운데 두고 카메라·구동·LiDAR 중계 노드와 관제 브라우저가 무선으로 연결된다](img/system-architecture.svg)

| 장치 | 하드웨어 | 하는 일 | 코드 |
| :--- | :--- | :--- | :--- |
| 구동 노드 | Hiwonder MechDog · ESP32 메인보드 · 서보 8개 · IMU · 초음파 · MP3 모듈 | 보행, 온보드 안전 정지, 텔레메트리 송신, 경고 문장 재생 | `firmware/mechdog_motion/` |
| 카메라 노드 | Seeed XIAO ESP32S3 Sense · OV3660 카메라 · PDM 마이크 | MJPEG 영상(포트 81)과 PCM 음성(포트 82)을 HTTP 로 내보낸다. 추론은 하지 않는다 | `firmware/xiao_vision/` |
| LiDAR 중계 노드 | LD19 2D LiDAR · ESP32 DevKit (시연 기체 `mechdog-02` 에 장착) | LD19 의 UART 스캔을 받아 Wi-Fi UDP 로 중계한다 | `firmware/lidar_relay/` |
| Host PC | Windows 11 + WSL2 · RTX 3080 10GB · i7-10700K · RAM 32GB | 검출, 행동 판단, 측위, 장면 판독, 관제 서버를 모두 맡는다 | `host/` |
| 관제 브라우저 | 같은 PC 의 웹 브라우저 | WebSocket 으로 상태를 받고 순찰·정지·확인 명령을 보낸다 | `host/dashboard/` |

로봇 위의 장치끼리는 선으로 잇지 않는다. 카메라 노드와 LiDAR 중계 노드는 각자 보조배터리로 켜지고, 모든 장치는 Wi-Fi 로 Host PC 와만 통신한다.
Host PC 가 바큇살의 중심처럼 모든 연결을 받으므로 이 구조를 스타 구조라고 부른다([ADR-2](DECISIONS.md#adr-2)).

| 얻는 것 | 내용 |
| :--- | :--- |
| 고장 격리 | 카메라가 고장 나도 로봇은 계속 걷고 온보드 안전 정지도 그대로 동작한다 |
| 본체 무개조 | 로봇 본체에 배선을 추가하지 않고 노드를 얹기만 한다 |
| 독립 개발 | 카메라·구동·LiDAR 담당이 서로의 작업을 기다리지 않는다 |
| 교체 용이성 | 규약만 지키면 노드의 보드를 바꿔도 Host 코드는 그대로 쓴다 |

## 2. 3-Tier: 늦으면 위험한 정도로 판단을 나눈다

판단을 어디에 둘지는 «늦으면 얼마나 위험한가» 로 정한다. 벽 앞에서 멈추는 판단은 로봇 안에 두고, 사람을 보고 다음 행동을 정하는 판단은 Host PC 에 둔다.
장면 전체를 해석하는 무거운 판단은 Host PC 안에서도 제어 루프와 분리한 판독 스레드에 둔다. 그래서 판독이 늦거나 실패해도 주행과 안전 정지는 막히지 않는다.

| 계층 | 위치 | 맡는 판단 | 목표 지연 | 통신이 끊기면 |
| :--- | :--- | :--- | :--- | :--- |
| Tier 1 · 반사 | MechDog ESP32 (온보드) | 초음파 근접 정지(`safety.obstacle_stop_cm` 7cm), 명령 타임아웃 래치(`safety.cmd_timeout_ms` 600ms), 저전압 래치(`safety.battery_shutdown_v` 6.6V), 비상정지 래치 | 50ms 미만 | 혼자 동작한다 |
| Tier 2 · 판단 | Host PC 운용 루프·추론 워커 | 사람 검출·추적, PPE 판정, 행동 상태 머신, 순찰 경로와 LiDAR 측위 | 100\~200ms | Tier 1 이 로봇을 세운다 |
| Tier 3 · 해석 | Host PC VLM 판독 스레드 | 쓰러짐 확정, 화기 위험물 판독, 통로 막힘 원인 판독 | 판독마다 상한 `vision.vlm.budget_ms` 3000ms | 판독 기능만 빠지고 주행은 계속된다 |

> **불변 규칙** — 안전에 직결되는 판단은 Tier 2·3 으로 올리지 않는다. Host PC 가 꺼져도 로봇은 600ms 안에 스스로 멈추고 래치한다.

## 3. 통신 링크

| 링크 | 방향 | 전송 · 포트 | 주기 | 끊기면 |
| :--- | :--- | :--- | :--- | :--- |
| 명령 | Host → MechDog | UDP 한 줄 JSON · 5001 (`network.cmd_port`) | 10Hz (`network.cmd_rate_hz`) | 유효한 명령이 600ms 없으면 로봇이 보행을 멈추고 안전 래치를 건다. Host 는 래치 보고(`safety_latched`)를 받아 `FAILSAFE` 로 따라간다 |
| 텔레메트리·ACK | MechDog → Host | UDP 한 줄 JSON · 5101 (`network.telemetry_port`) | 10Hz | Host 가 3000ms(`safety.link_loss_failsafe_ms`) 동안 텔레메트리도 명령 ACK 도 받지 못하면 `FAILSAFE` 로 간다([ADR-47](DECISIONS.md#adr-47)) |
| 영상 | XIAO → Host | HTTP MJPEG · 81 | 상한 25fps (`vision.stream_fps_limit`) | 2000ms(`vision.stall_timeout_ms`) 동안 프레임이 없으면 비전 저하(`degraded`)만 표시하고 순찰은 계속한다. 재연결은 `vision.reconnect_backoff_s` 간격으로 다시 시도한다 |
| 음성 | XIAO → 음성 프로세스 | HTTP PCM16LE 16kHz 모노 · 82 | 연속 | 음성 명령·암구호 입력만 멈춘다. 포트 81 의 영상은 계속 나간다 |
| LiDAR 스캔 | 중계 노드 → Host | UDP · 5201 (`lidar.scan_port`) | 한 바퀴씩 | 1500ms(`lidar.scan_stall_timeout_ms`) 동안 스캔이 없으면 측위 상실로 보고 `LOST` 로 간다 |
| ROS2 전달 | Host ↔ ROS2 컨테이너 | UDP · 5203 스캔, 5204 오도메트리, 5205 지도 자세 | 스캔마다 · 10Hz | 전달이 실패해도 LiDAR 위험 판정과 Host 측위는 그대로 동작한다 |
| 관제 | Host ↔ 브라우저 | HTTP·WebSocket · `127.0.0.1` 전용 | 이벤트마다 | 런타임과 이력 기록은 관제 화면과 무관하게 계속된다 |

규약의 필드와 명령 목록은 [PROTOCOL](PROTOCOL.md) 에 있다. 텔레메트리의 `state` 는 Host 가 보낸 값의 반향일 수 있으므로 안전 판단에는 `safety_latched` 같은 플래그만 쓴다([ADR-22](DECISIONS.md#adr-22)).

## 4. 호스트 프로세스 구성

운용은 `python -m host.runtime` 한 프로세스가 맡고, 음성 처리와 ROS2 는 별도 프로세스로 돈다. 운용 루프는 송신 마감까지 텔레메트리 소켓을 기다렸다가 한 틱을 처리한다.
무거운 일(영상 수신, 추론, VLM 판독, LiDAR 수신)은 각자 스레드에서 돌고, 결과는 최신값 한 칸에 놓인다. 운용 루프는 틱마다 그 칸을 꺼내 쓰므로 다른 스레드가 느려도 틱 간격이 흔들리지 않는다.

| 실행 단위 | 스레드 이름 | 하는 일 | 코드 |
| :--- | :--- | :--- | :--- |
| 운용 루프 | 주 스레드 | 텔레메트리 수신 → 사건 → 상태 머신 → 명령 송신을 10Hz 로 돈다. 순찰 경로 계획과 LiDAR 측위도 이 루프가 한다 | `host/runtime.py` 의 `Runtime.serve`·`Runtime.step` |
| 영상 수신 | `vision-recv` | MJPEG 을 받아 최신 프레임만 남긴다 | `host/vision/worker.py` 의 `VisionWorker` |
| 추론 워커 | `vision-infer` | 검출·추적·PPE·위험물·쓰러짐 규칙을 `vision.inference_fps`(25) 상한으로 돌리고 결과 칸을 갱신한다 | `host/vision/worker.py` 의 `VisionWorker` |
| VLM 적재·판독 | `vlm-load`·`vlm-read` | 기동 때 VLM 을 한 번 올리고, 판독 요청마다 스레드 하나로 답을 만든다. 판독 중에 온 요청은 거절한다 | `host/vision/vlm_worker.py` 의 `VlmWorker` |
| LiDAR 수신 | `lidar-feed` | 패킷마다 전방 위험거리를 보고 즉시 비상정지를 보내며, 한 바퀴를 모아 측위에 넘기고 ROS2 로 복사한다 | `host/telemetry/lidar_feed.py` 의 `LidarFeed` |
| 전역 재측위 | `patrol-global-match` | 측위를 잃었을 때 지도 전체에서 자세를 다시 찾는다 | `host/behavior/reloc_worker.py` 의 `GlobalMatchWorker` |
| 관제 서버 | `dashboard` | FastAPI·uvicorn 으로 관제 화면, 명령 API, `/ws/events`·`/ws/vision` 을 제공한다 | `host/dashboard/server.py` 의 `EventHub` |
| 관제 방송 | `broadcast-tts` | Piper 로 사건 문장을 합성해 PC 스피커로 낸다 | `host/cloud/broadcast.py` 의 `Broadcaster` |
| 세션 기록 | `session-recorder` | 받은 텔레메트리 원문을 재생용으로 남긴다 | `host/telemetry/session_recorder.py` 의 `SessionRecorder` |
| 음성 프로세스 | 별도 프로세스 | XIAO 음성을 faster-whisper 로 인식하고 규칙과 대조하며, 관제 사건을 폴링해 경고 문장을 로봇 MP3 트랙으로 낸다 | `experiments/wonderecho-audio/voice_pipeline.py` |
| ROS2 Jazzy | Docker 컨테이너 | `slam_toolbox` 로 지도를 관측하고 rviz2 로 시각화한다. rviz2 화면만 WSLg 를 거친다 | `docker/ros2/` |

| 모델 | 실행 장치 | 용도 |
| :--- | :--- | :--- |
| ONNX 검출 모델 3종 — 범용 YOLOX-S, PPE `ppe-v5`(YOLOX-S), 위험물 검출기 | onnxruntime DirectML, 없으면 CPU (`vision.providers`) | 사람·보호구·위험물 검출 |
| Qwen2-VL-2B-Instruct | PyTorch CUDA | 장면 판독(쓰러짐·위험물·통로 막힘) |
| faster-whisper | CUDA float16 | 한국어 음성 인식 |

운용 측위는 Host Python 의 스캔 정합(`host/slam/scan_match.py`, `host/behavior/localization.py` 의 `LocalizationTrust`)이 맡는다. `slam_toolbox` 는 같은 스캔으로 지도를 관측하고 시각화하는 데 쓴다([ADR-9](DECISIONS.md#adr-9) · [ADR-17](DECISIONS.md#adr-17)).
모델 파일과 설치 절차는 [models/README.md](../models/README.md), 컨테이너 기동 절차는 [docker/ros2/README.md](../docker/ros2/README.md) 에 있다.

## 5. 상태 머신과 운용 모드

### 5.1 상태 그림

상태는 13개다. 아래 그림은 핵심 흐름만 그리고, `SCAN`·`AVOID` 와 `HAZARD_DISPATCH`·`HAZARD_SCAN` 은 한 칸으로 묶었다. 빠짐없는 전이는 5.2 의 표에 있다.

```mermaid
flowchart LR
    IDLE -->|순찰 시작| PATROL
    PATROL <-->|스캔 주기 · 근접 정지| SA["SCAN · AVOID"]
    PATROL -->|구역 도착| ZI[ZONE_INSPECT]
    ZI -->|점검 완료| PATROL
    PATROL -->|사람 확인 · 쓰러짐 의심| ALERT
    ZI -->|사람 · 위험 확정| ALERT
    ALERT <-->|조준 · 정렬| TRACK
    ALERT -->|미인증 지속| AUTH[AUTH_WAIT]
    AUTH -->|인증 성공| PATROL
    ALERT -->|대상 상실 · 판정 종료 · 확인| PATROL
    ANY(["어느 상태든"]) -->|링크 두절 · 저전압 · E-Stop| FAILSAFE
    FAILSAFE -->|수동 리셋 + 래치 해제 보고| IDLE
```

어느 상태에서든 수동 조작은 `MANUAL` 로, 측위 자세 미갱신은 `LOST` 로, 위험구역 알람은 `HAZARD_DISPATCH` 로 간다. 다만 `FAILSAFE` 는 리셋 확인 외의 사건을 받지 않는다.

### 5.2 행동 상태 전이표

상태 머신은 Host PC(Tier 2)에서 돌고, 전이는 `host/behavior/fsm.py` 의 `TRANSITIONS` 데이터로 정의한다. 이 표와 코드의 전이 쌍이 다르면 CI 가 실패한다.
«전이표에 없다» 로 표시한 행은 호스트 상태 전이가 아니므로 대조에서 뺀다.

| 현재 상태 | 트리거 | 다음 상태 | 액션 |
| :--- | :--- | :--- | :--- |
| `IDLE` | 순찰 시작 (`START_PATROL`) | `PATROL` | 보행을 시작한다 |
| `PATROL` | 순찰 타이머 만료 (`fsm.patrol_scan_interval_s`) | `SCAN` | 멈춰서 `fsm.scan_pitch_deg`(-15°)로 고개를 들고 `fsm.scan_duration_s`(3초) 동안 본다 |
| `SCAN` | 스캔 완료 | `PATROL` | 순찰을 재개한다 |
| `PATROL` | 초음파 근접 정지 보고 (`safety.obstacle_stop_cm`) | `AVOID` | 온보드가 먼저 멈추고, Host 가 후진·선회 회피를 이어 간다 |
| `AVOID` | 회피 완료 · 전방 비어 있음 | `PATROL` | 순찰을 재개한다 |
| `PATROL` / `SCAN` / `AVOID` / `LOST` | 지도 이동 목표 도달 불가 (`GOAL_UNREACHABLE`) | `IDLE` | 멈추고 실패 결과와 관제 사건을 남긴다. 안전 래치는 건드리지 않는다 |
| `PATROL` | 사람 확인 — `vision.detect_window_ms`(300ms) 안에 3회 검출 | `ALERT` | 멈추고 경계 자세(`fsm.alert_pitch_deg` -15°)를 잡고 스냅샷을 남긴다 |
| `ALERT` | 대상의 가로 편차가 데드존(`fsm.track_deadzone_px`)을 넘음 | `TRACK` | 선회 보행이나 제자리 회전으로 대상을 화면 중앙에 맞춘다([ADR-40](DECISIONS.md#adr-40)) |
| `TRACK` | 대상이 중앙에 정렬됨 | `ALERT` | 경계 자세를 유지한다 |
| `ALERT` / `TRACK` | 대상 미검출 지속 (`fsm.target_lost_timeout_s` 5초) | `PATROL` | 고개를 중립으로 내리고 순찰에 복귀한다 |
| `ALERT` | 미인증 지속 · 경비 모드 | `AUTH_WAIT` | 단계 L2 로 올리고 사원증·암구호 인증을 요구한다 |
| `AUTH_WAIT` | 인증 성공 (기본 `auth.require_both: true`: 암구호 확인 뒤 새로 제시한 사원증까지) | `PATROL` | 단계 L0 으로 내리고 순찰에 복귀한다 |
| `AUTH_WAIT` | 인증 2회 실패 또는 30초 초과 | `ALERT` | 단계 L3 경보를 올린다 |
| `PATROL` | 구역 도착 | `ZONE_INSPECT` | 멈추고 방향을 맞춘 뒤 VLM 장면 판독을 건다. 위험구역에서는 위험물 검출기도 돈다 |
| `ZONE_INSPECT` | 점검 완료 · 위험 없음 | `PATROL` | 다음 구역으로 간다 |
| `ZONE_INSPECT` | 구역 위험 확정 (`ZONE_CHANGED`) · 공장 모드 | `ALERT` | 넘어짐·무너짐이 같은 방문의 VLM 2회 연속 «예» 로 확정되면 L3 경보와 판독 리포트를 낸다([ADR-44](DECISIONS.md#adr-44)) |
| `ZONE_INSPECT` | 사람 확인 · 공장 모드 | `ALERT` | 점검을 멈추고 사람 대응으로 넘긴다. 단계는 L0 그대로다 |
| `ALERT` | 구역 경보를 사람이 확인 (`ZONE_ALARM_CONFIRMED`) · 공장 모드 | `PATROL` | 단계 L0 으로 내리고 순찰을 재개한다 |
| `TRACK` | PPE 위반 검출 · 공장 모드 | `ALERT` | 단계 L3 경고와 경고 방송을 낸다. `escalation.ppe_warning_hold_ms`(5000ms) 뒤 L0 으로 자동 복귀한다 |
| `ALERT` | PPE 위반 검출 · 공장 모드 | (상태 유지) | 단계만 L3 로 올린다. 상태가 바뀌지 않으므로 전이표에 없다 |
| `ALERT` | 보호구 판정 종료 (`PPE_SETTLED`) · 공장 모드 | `PATROL` | 단계 L0 으로 내리고 순찰을 재개한다 |
| `PATROL` / `ZONE_INSPECT` | 쓰러짐 의심 (`FALL_SUSPECTED`) · 공장 모드 | `ALERT` | 단계 L1 로 올리고 사람 박스가 있으면 방향을 맞춘다 |
| `ALERT` / `TRACK` | 쓰러짐 해제 (`FALL_RESOLVED`) · 공장 모드 | `PATROL` | 단계 L0 으로 내리고 순찰을 재개한다 |
| `ALERT` / `TRACK` / `AUTH_WAIT` | 래치 경보 확인 (`ALARM_CONFIRMED`) | `PATROL` | 경보 동안 보류한 임무를 재개한다 |
| *ANY* | 관제 수동 조작 (`MANUAL_ON`) | `MANUAL` | 조이스틱 명령을 그대로 보낸다. 온보드 반사 정지는 유지된다 |
| `MANUAL` | 수동 조작 종료 | `IDLE` | 멈추고 대기한다 |
| *ANY* | 명령 타임아웃 600ms (온보드) | (온보드 래치) | 로봇이 스스로 멈추고 래치한다. Host 는 래치 보고로 따라가므로 전이표에 없다 |
| *ANY* | 링크 두절 3초 · 온보드 래치 보고 (저전압 등) | `FAILSAFE` | 보행을 멈추고 래치한다 |
| *ANY* | E-Stop | `FAILSAFE` | 즉시 정지한다 |
| `FAILSAFE` | 수동 리셋 + 로봇의 `safety_latched=false` 보고 | `IDLE` | 자동 복귀는 없다. 사람이 확인해야 나온다([ADR-21](DECISIONS.md#adr-21)) |
| *ANY* | 위험구역 알람 | `HAZARD_DISPATCH` | 웨이포인트를 따라 이동한다 |
| `HAZARD_DISPATCH` | 목표 도달 | `HAZARD_SCAN` | 멈추고 피치 스캔과 VLM 판독을 한다 |
| `HAZARD_SCAN` | 판독 완료 | `PATROL` | 순찰에 복귀한다 |
| *ANY* | 측위 자세 미갱신 (`localization.pose_timeout_ms` 500ms) | `LOST` | 즉시 멈추고 재측위를 기다린다 |
| `LOST` | 재측위 성공 | `PATROL` | 순찰을 재개한다 |

### 5.3 대응 에스컬레이션

대응 강도(L0\~L3, F)는 상태와 직교하는 별도 축이며 `host/behavior/escalation.py` 의 `Escalation` 이 관리한다. 눈 LED 색으로 현재 단계를 바깥에 보인다.

| 단계 | 진입 조건 | 눈 LED | 해제 |
| :---: | :--- | :---: | :--- |
| L0 순찰 | 정상 | 파랑 | — |
| L1 관찰 | 경비: 사람 확인 뒤 고개를 든 순간. 공장: 쓰러짐 의심 | 노랑 | 대상 미검출 5초, 공장은 보호구 판정 종료 |
| L2 인증요구 | 경비: L1 이 `escalation.l1_to_l2_hold_s`(10초) 지속되고 미인증 | 주황 | 인증 성공. 대상이 사라지거나 30초가 지나면 L3 |
| L3 경보 | 경비: 인증 실패. 공장: PPE 위반, 구역 위험 확정, 쓰러짐 확정 | 빨강 점멸 | 관리자 확인. PPE 위반만 5000ms 뒤 자동 복귀한다 |
| F 페일세이프 | 링크 두절, 저전압, E-Stop | 흰색 | `RESET_SAFE` 뒤 로봇의 래치 해제 보고. 경보가 있었으면 L3 로 돌아간다 |

### 5.4 운용 모드

전이표는 하나이고, 운용 모드는 어떤 사건이 생길 수 있는지만 정한다([ADR-33](DECISIONS.md#adr-33)). 사건이 지나는 단일 지점(`Runtime._apply`)에서 `host/behavior/mission.py` 의 `Mission` 이 모드에 맞지 않는 사건을 거른다.

| 모드 | 사람을 보면 | 인증 | 구역 판독 (VLM) | PPE 판정 | 쓰러짐 판정 |
| :--- | :--- | :---: | :---: | :---: | :---: |
| 경비 `guard` | 침입자 후보로 보고 인증을 요구한다 | ○ | ✕ | ✕ | ✕ |
| 공장 `factory` | 작업자로 보고 보호구를 확인한다 | ✕ | ○ | ○ | ○ |

- 기본 모드는 `mission.mode: guard` 이고 시연 기체 설정(`config/devices/mechdog-02.yaml`)도 같다. 기동 인자 `--mode factory` 가 이 값을 덮어쓴다.
- 모드 전환은 `IDLE`·`MANUAL` 에서만 받고, 전환해도 L3 와 F 는 풀리지 않는다. 공장 모드는 PPE 판정기와 VLM 판독기 모듈이 없으면 기동을 거부한다.
- 화기 위험구역(`zones.hazard_ids`)은 기본 설정이 `C`, 시연 기체가 `A` 다. 순찰 구역 순서는 기본 `A·B·C·D`, 시연 기체 `B·C·D·A` 다.

## 6. 핵심 설계 결정

| # | 결정 | 근거 | ADR |
| :--- | :--- | :--- | :--- |
| 1 | 노드끼리 배선하지 않고 Host PC 를 허브로 둔다. 추론은 Host GPU 에서 하고, 안전 정지는 로봇 온보드에 둔다 | 배선을 넣으면 본체 무개조와 고장 격리가 사라진다. Wi-Fi 가 끊겨도 로봇이 스스로 멈추도록 Tier 1 을 온보드에 남긴다 | [ADR-2](DECISIONS.md#adr-2) · [ADR-3](DECISIONS.md#adr-3) |
| 2 | 제어 루프는 단일 Python 프로세스로 짜고, ROS2 는 컨테이너 안의 `slam_toolbox`·rviz2 로 한정한다 | 노드 셋 중 둘이 마이크로컨트롤러라 ROS2 노드가 될 수 없다. 노드 간 통신은 이미 UDP 한 줄 JSON 규약으로 서 있다 | [ADR-9](DECISIONS.md#adr-9) · [ADR-17](DECISIONS.md#adr-17) |
| 3 | 검출 추론은 DirectML 로 하고 CI 는 CPU 로 한다. `host/vision/providers.py` 의 `select_providers` 가 쓸 수 있는 쪽을 고른다 | GPU 제조사와 무관하게 설치 한 줄로 돌고, 같은 `.onnx` 를 어느 PC 에서나 쓴다. 기준 PC 에서 검출은 평균 8.2ms·p95 8.6ms(n=50)로 25fps 프레임 예산 40ms 안이다 | [ADR-13](DECISIONS.md#adr-13) · [ADR-24](DECISIONS.md#adr-24) |
| 4 | 범용 검출기와 PPE 모델은 Apache-2.0 인 YOLOX-S 로 정한다 | AGPL-3.0 인 `ultralytics` 는 웹 관제 화면을 내보내는 이 구조 전체에 공개 의무를 지운다 | [ADR-24](DECISIONS.md#adr-24) |
| 5 | 사람 확인은 연속 프레임 수가 아니라 300ms 시간 창 안의 3회 검출로 센다 | 프레임 수로 정하면 추론률을 바꿀 때 오검출 억제 강도와 확인 지연이 함께 바뀐다 | [ADR-25](DECISIONS.md#adr-25) |
| 6 | `FAILSAFE` 해제는 로봇이 보고하는 `safety_latched` 로만 판단한다 | 텔레메트리 `state` 는 Host 가 보낸 값의 반향일 수 있어, 그것으로 잠그면 Host 가 스스로를 영구히 잠근다 | [ADR-21](DECISIONS.md#adr-21) |
| 7 | 경비와 산업안전 점검을 운용 모드로 나눈다 | 같은 사람에게 인증 요구와 보호구 확인이라는 충돌하는 대응을 동시에 걸지 않는다 | [ADR-33](DECISIONS.md#adr-33) |
| 8 | 장면 해석은 로컬 VLM 이 제어 루프 밖에서 한다. 쓰러짐은 YOLOX 누움 규칙이 정지 3초(`vision.fallen.confirm_ms`)를 채운 프레임을 VLM 에 물어 «예» 일 때 확정한다 | 검출기 어휘(COCO 80)로는 쓰러짐·무너짐을 말할 수 없다. 로봇이 정지한 카메라 벤치에서 `blocked_path`·`fallen_object` 질문의 판독 한 번은 워밍업을 빼고 202\~219ms 였다([원자료](../field_tests/results/20260928_4.8.0-vlm-bench/summary.md)) | [ADR-35](DECISIONS.md#adr-35) · [ADR-47](DECISIONS.md#adr-47) |
| 9 | 음성은 규칙만 쓴다. 듣기는 XIAO 마이크와 PC 음성 인식, 말하기는 로봇 MP3 모듈의 미리 녹음한 트랙이다 | 로봇 I²C 브리지로는 음성 파형이 오가지 않았고, 말하는 경로가 고정 문장만 허용한다 | [ADR-38](DECISIONS.md#adr-38) |

## 7. 코드 지도

| 폴더 | 역할 |
| :--- | :--- |
| `firmware/mechdog_motion/` | 구동 노드 펌웨어. 명령 파서, 안전 감시, 텔레메트리, 벤더 라이브러리를 감싼 HAL, MP3 드라이버가 있다 |
| `firmware/xiao_vision/` | 카메라 노드 펌웨어. MJPEG 서버와 음성 스트림을 낸다 |
| `firmware/lidar_relay/` | LiDAR 중계 노드 펌웨어. LD19 UART 를 UDP 로 중계한다 |
| `host/runtime.py` · `host/runtime_cli.py` | 운용 루프와 그 명령행 진입점이다 |
| `host/behavior/` | 상태 머신, 운용 모드, 에스컬레이션, 인증·추종·쓰러짐·PPE·구역 판정기, 순찰기와 그 협력자(측위·회피·동선 추종) |
| `host/vision/` | MJPEG 수신, 검출기, 추론 워커, 추적, PPE·위험물·사원증 판정, VLM 판독 |
| `host/common/` | 통신 규약(`protocol.py`), 설정, 로거, 블랙박스, 이력 DB, LiDAR·오도메트리 링크 |
| `host/telemetry/` | 텔레메트리를 사건으로 바꾸는 수신기, LiDAR 수신, ROS2 전달, 세션 기록 |
| `host/slam/` | 점유격자, 스캔 정합, 오도메트리, 지도 정제 |
| `host/dashboard/` | FastAPI 관제 서버와 웹 화면 |
| `host/report/` · `host/cloud/` | 사건 한 문장 템플릿과 사건 기록, Piper 관제 방송 |
| `host/fleet.py` | 여러 대를 한 프로세스·한 소켓으로 운용한다 |
| `docker/ros2/` | ROS2 Jazzy 컨테이너와 스캔·오도메트리·지도 자세 브리지 |
| `config/` | 전체 설정(`config.yaml`)과 기체별 실측값(`devices/`) |
| `tests/` | 하드웨어 없이 도는 pytest 시험 |
| `tools/` · `field_tests/` · `maps/` | 측정·운용 도구, 실기 시험 원자료, 시연 지도 |
| `models/` · `datasets/` | 모델·데이터 안내 문서만 둔다. 가중치와 데이터는 저장소에 넣지 않는다 |
| `third_party/` | 비워 둔다. 벤더 라이브러리는 라이선스 표기가 없어 재배포하지 않는다([ADR-20](DECISIONS.md#adr-20)) |

처음 읽는다면 `host/common/protocol.py`(규약) → `host/behavior/fsm.py`(전이표) → `host/vision/worker.py`(추론 워커) → `host/runtime.py`(운용 루프) → `host/dashboard/server.py`(관제 서버) 순서로 연다.
로봇 없이 전체를 돌려 보려면 `python tools/mock/mock_mechdog.py --device mechdog-01` 로 가상 로봇을 띄우고 `python -m host.runtime --device mechdog-01 --robot-ip 127.0.0.1 --dashboard-port 8000` 을 실행한다.

## 8. 사건 이력 DB

사건과 순찰 한 판(`mission_run`)은 SQLite 파일 하나(`logging.history_db`, 기본 `history/mechdog.sqlite3`)에 색인으로 쌓이며, 구현은 `host/common/history.py` 의 `HistoryStore` 다([ADR-46](DECISIONS.md#adr-46)).
표는 `robots`·`zones`·`mission_runs`·`incidents` 넷이고, 관제 화면의 «사건 이력» 이 이 DB 로 지난 사건을 조회하고 검토 결과를 저장한다. 그림과 판정 원문의 정본은 블랙박스 폴더이므로 사건 표는 `tools/ops/history_import.py` 로 다시 만들 수 있고, DB 쓰기가 실패하면 `history_write_failed` 만 기록하고 운용 루프는 멈추지 않는다.
