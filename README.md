# MechDog Physical AI

4족 보행 로봇 한 대가 야간 경비 순찰과 산업안전 점검을 운용 모드로 나눠 수행하는 자율 순찰 시스템입니다.

[![CI](https://github.com/PJW-1/mechadog/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/PJW-1/mechadog/actions/workflows/ci.yml)

## 해결하려는 문제

| 운용 모드 | 사람이 하던 일 | 로봇이 맡는 일 |
| :--- | :--- | :--- |
| 경비 (`guard`) | 정해진 경로 순찰, 낯선 사람 확인과 신원 확인 | 사람 확정과 접근, 암구호·사원증 인증, 인증 실패 시 경보 |
| 공장 (`factory`) | 구역 순찰, 쓰러진 작업자·보호구 미착용·위험물·막힌 통로 확인 | 쓰러짐 확정 시 경보, 보호구 위반·위험물·통로 막힘은 가벼운 경고 |

로봇은 순찰마다 두 모드 중 하나로 움직이며, 한 순찰에서 두 모드의 판단을 섞지 않습니다([ADR-33](docs/DECISIONS.md#adr-33)). 사람은 관제 화면에서 경보를 확인·해제하거나 비상정지를 누를 때만 개입합니다. 최고 단계 경보(L3)와 페일세이프는 로봇이 스스로 풀지 않습니다.

## 시연 영상

[![시연 영상: 공장 모드 한 바퀴와 경비 모드 인증·경보 (3분 9초)](docs/img/demo-video-thumb.jpg)](https://github.com/PJW-1/mechadog/releases/tag/demo-final)

**[시연 영상 보기 (3분 9초, MP4)](https://github.com/PJW-1/mechadog/releases/download/demo-final/mechdog_demo_factory_guard.mp4)**

시연 기체 `mechdog-02` 가 공장 모드 동선 S0→A→B→C→D→S0 을 한 바퀴 돌며 A 작업실의 화기 위험물(라이터) 음성 경고, B 거실의 쓰러짐 판정과 해제, C 주방의 보호구 미착용 경고와 착용 확인을 보여 줍니다. 이어서 경비 모드에서 출입증으로 인증하는 장면과, 30초 동안 인증이 없을 때 미인증 경보를 내는 장면이 나옵니다. 이동 구간은 12배속이고, 사람 얼굴은 모자이크 처리했습니다.

## 시스템 구성

![Host PC를 중심으로 XIAO 카메라, MechDog, LiDAR 중계 노드와 관제 브라우저가 연결된 시스템 구성도](docs/img/system-architecture.svg)

| 노드 | 장비 | 역할 |
| :--- | :--- | :--- |
| 구동 | Hiwonder MechDog: ESP32, 코어리스 서보 8개, IMU, 초음파 | 보행, 온보드 안전 판정 |
| 카메라 | Seeed XIAO ESP32S3 Sense: OV3660, 8MB PSRAM | VGA MJPEG 송출 |
| 측위 | FHL-LD19 2D LiDAR + ESP32 DevKit 중계 | 스캔 송출 |
| 호스트 | Windows 11 PC: RTX 3080 10GB, i7-10700K, RAM 32GB | 추론, 판단, 측위, 관제 서버 |

노드끼리는 선으로 잇지 않고, 호스트 PC 를 허브로 두는 스타 구조로 무선 통신합니다. 늦으면 사고가 나는 판단(링크 두절·저전압·근거리 장애물)은 로봇 펌웨어가 하고, 모델과 문맥이 필요한 판단(사람 확인·인증·경보)은 호스트가 합니다. 호스트가 꺼져도 로봇은 스스로 멈춥니다([아키텍처 2절](docs/ARCHITECTURE.md#2-3-tier-늦으면-위험한-정도로-판단을-나눈다)).

| 역할 | 담당 범위 |
| :--- | :--- |
| 시스템·통합 | 요구사항, 통신 규약, 설계 문서, 호스트 인지·판단 로직, 관제 서버, 시험·CI |
| 임베디드·하드웨어 | 모션 펌웨어, 온보드 안전 로직, LiDAR 중계 노드, 하드웨어 연결·검증 |
| 인지·AI | 보호구(PPE) 검출 모델 개발·검증 |

## 핵심 기술

### 1. 온보드 페일세이프와 명령 타임아웃 재설계

- 호스트는 변화가 없어도 명령을 10Hz 로 보내고, 로봇은 마지막 유효 명령 뒤 600ms 동안 다음 명령이 없으면 스스로 래치합니다.
- 현장 무선 지연 스파이크([ADR-39](docs/DECISIONS.md#adr-39), ping 최대 292ms)를 실측해 명령 타임아웃을 300ms 에서 600ms 로 재설계했습니다([사례 1](docs/CASE_STUDIES.md#1-명령-타임아웃을-300ms-에서-600ms-로-옮긴-결정)).
- 래치 해제는 로봇이 `safety_latched=false` 를 보고해야만 끝납니다. 호스트가 보낸 값이 되돌아오는 `state` 는 판단에 쓰지 않습니다([ADR-21](docs/DECISIONS.md#adr-21), [사례 3](docs/CASE_STUDIES.md#3-반향된-상태값이-host-를-잠글-수-있던-문제)).
- 코드: `firmware/mechdog_motion/src/safety_monitor.cpp` 의 `SafetyMonitor::update`, `host/behavior/fsm.py` 의 `Behavior`

### 2. 엔코더 없는 4족의 LiDAR 측위

- MechDog 은 엔코더가 없어 이동량을 믿을 수 없습니다. 그래서 미리 만든 지도에 스캔을 맞추는 상관 탐색으로 지도 위 자세를 정합니다([ADR-18](docs/DECISIONS.md#adr-18)).
- 순찰 중에는 직전 자세 주변을 찾는 국소 추적으로 따라가고, 국소 추적이 풀 수 없는 오정합이 생기면 지도 전체에서 전역 재측위를 합니다. ROS2 `slam_toolbox` 는 지도 관측·시각화만 맡습니다([ADR-9](docs/DECISIONS.md#adr-9)).
- 시연 주행은 저장한 동선 점을 따라가며 LiDAR 로 빈 방향을 골라 비켜 가고, 정면 ±20° 안 100mm 미만이면 비상정지합니다([ADR-47](docs/DECISIONS.md#adr-47)).
- 코드: `host/slam/scan_match.py` 의 `match` · `global_match`, `host/behavior/relaxed_follow.py` 의 `RelaxedFollower`

### 3. 시간 창 기반 비전 파이프라인

- 사람 검출은 YOLOX-S(Apache-2.0)를 ONNX Runtime DirectML 로 돌립니다. 검출기 계열은 배포 라이선스를 기준으로 골랐습니다([ADR-24](docs/DECISIONS.md#adr-24)).
- 사람 확정은 연속 프레임 수가 아니라 300ms 시간 창 안의 검출 3회로 셉니다. 프레임 수로 세면 추론률에 따라 확인 지연이 바뀌기 때문입니다([ADR-25](docs/DECISIONS.md#adr-25), [사례 2](docs/CASE_STUDIES.md#2-10fps-추론이-진짜-사람-검출을-놓친-문제)).
- 보호구는 사람 크롭마다 직접 학습한 YOLOX-S(ppe-v5)로 판정합니다. 채택 기준은 공개 데이터 점수가 아니라 로봇 카메라 실측입니다([사례 5](docs/CASE_STUDIES.md#5-공개-ppe-점수가-로봇-카메라에서-재현되지-않은-문제)).
- 코드: `host/vision/worker.py` 의 `VisionWorker`, `host/vision/person.py` 의 `PersonGate`, `host/vision/ppe_detector.py` 의 `PpeDetector`

### 4. 판정 근거로 쓰는 로컬 VLM

- 로컬 VLM(Qwen2-VL-2B-Instruct)에 카메라 한 장을 예·아니요 질문으로 묻고, 판독은 제어 루프 밖 스레드에서 돕니다. VLM 은 관찰만 돌려주고, 경보와 길은 규칙과 LiDAR 가 정합니다([ADR-35](docs/DECISIONS.md#adr-35)).
- 쓰러짐은 YOLOX 누움 규칙이 확정한 프레임을 VLM 에 교차 확인하고, 둘 다 «쓰러짐» 일 때만 L3 를 올립니다([ADR-47](docs/DECISIONS.md#adr-47)).
- 막힌 통로는 LiDAR 가 막힘을 확정한 프레임에 «무너진 물건이 막았나» 를 묻고, 그 원인 판독을 판정 근거로 기록합니다. 이 질문을 개선할 LoRA 미세조정 파이프라인과 통과 기준도 두었습니다([ADR-45](docs/DECISIONS.md#adr-45)).
- 코드: `host/behavior/fall_monitor.py` 의 `FallMonitor`, `host/behavior/path_cause.py` 의 `PathCause`, `host/vision/vlm_worker.py` 의 `VlmWorker`

### 5. 관제와 관측성

- FastAPI 관제 서버가 WebSocket 으로 상태·영상·사건을 보내고, 수동 조작과 비상정지를 받습니다.
- 사건 블랙박스는 사건 당시의 JPEG, 판단 근거, 텔레메트리를 로그와 따로 보관하고, 사건 이력은 SQLite 색인에 쌓입니다([ADR-46](docs/DECISIONS.md#adr-46)).
- 가상 로봇은 명령을 받고 텔레메트리를 응답하며 장애를 주입할 수 있어, 하드웨어 없이 런타임과 관제 화면을 재현합니다.
- 코드: `host/dashboard/server.py` 의 `create_app`, `host/common/blackbox.py` 의 `EventBlackbox`, `host/common/history.py` 의 `HistoryStore`, `tools/mock/mock_mechdog.py`

## 대표 수치

| 항목 | 수치 | 측정 조건 | 근거 |
| :--- | :--- | :--- | :--- |
| 무선 지연 스파이크 | ping 평균 12ms, 최대 292ms (40회) | `mechdog-01`, 래치돼 정지한 로봇, 현장 2.4GHz | [ADR-39](docs/DECISIONS.md#adr-39) |
| 카메라 → 판단 → 정지 명령 | 최소 81ms, 최대 121ms. 10Hz 틱 대기(최악 100ms)를 더한 런타임 경로 최악 221ms (예산 250ms) | `mechdog-01`, 사슬을 끝까지 확정한 프레임 4장, 측정 도구는 추론 직후 틱을 기다리지 않고 `STOP` 송신 | [E2E 측정](docs/evidence/measurements/2026-09-15-e2e-chain.md) |
| 검출기 처리 시간 | 평균 8.2ms, p95 8.6ms | 기준 PC(RTX 3080)·DirectML, 전처리+추론+후처리, n=50 | [ADR-24](docs/DECISIONS.md#adr-24) |
| PC ↔ 로봇 UDP 왕복 | 평균 3.2ms, 최대 15.4ms, 손실 0% | XIAO VGA 25fps 를 수신하는 동안 | [ADR-23](docs/DECISIONS.md#adr-23) |
| 텔레메트리 수신률 | 10.00Hz (30초에 새 `seq` 300건) | `mechdog-01`, 반복값이 아닌 새 `seq` 로 계수 | [텔레메트리 실측](field_tests/results/20260917_6.4.1-g1/summary.md) |
| 관제 화면 FPV | 22.62fps (272장 / 11.982초) | 검출 박스 포함 브라우저 WebSocket, 순서 역전·JPEG 오류 0건 | [ADR-32](docs/DECISIONS.md#adr-32) |
| 초음파 반사 정지 | 확인 항목 9/9 통과, 상태 떨림 29회 → 0회 | `mechdog-01` 받침대 시험, 21cm 장애물, 정지 거리 설정 25cm, 해제 조건 수정 전후 | [반사 정지 실측](field_tests/results/20260917_3.2.6-obstacle-stop/summary.md) |
| 공장 시연 동선 한 바퀴 | 약 6분 완주, 스캔 정합 점수 0.74\~0.92, `LINK_LOST` 0회 | `mechdog-02`, 실내 4구역 S0→A→B→C→D→S0, LiDAR 동선 점 추종 | [현장 순찰 실측](docs/evidence/measurements/2026-10-06-field-patrol.md) |
| 쓰러짐 판독 | 쓰러짐 장면 3건 모두 VLM «예», 정지 시험 장면은 교차검증 확정·판독 306ms | `mechdog-02` 현장, 장면 3건의 박스 가로÷세로 2.14\~3.6, 정지 시험 장면은 정지 3.03초 | [현장 순찰 실측](docs/evidence/measurements/2026-10-06-field-patrol.md#3-사건과-전압-관측) |
| 보호구 판정 | 적합 구간 위반 확정 0회, 판정 가능률 82.5% (4880/5913) | `mechdog-01` XIAO 15cm 장착, ppe-v5, 직립 4구간 8499프레임 | [PPE 합격 실측](docs/evidence/PPE_ACCEPTANCE.md) |

스캔 정합 점수는 스캔 점 가운데 지도의 벽에 얹힌 점의 비율이며, 위치 오차가 아닙니다.

## 로봇 없이 실행하기

Python 3.12 이상이 필요합니다([`pyproject.toml`](pyproject.toml)).

```sh
pip install -r requirements.txt
python tools/mock/mock_mechdog.py --device mechdog-01
python -m host.runtime --device mechdog-01 --robot-ip 127.0.0.1 --no-vision --dashboard-port 8000
```

둘째·셋째 명령은 서로 다른 터미널에서 실행하고, http://127.0.0.1:8000/ 을 엽니다. 가상 로봇은 실제 로봇처럼 안전 잠금(FAILSAFE)이 걸린 채 켜지므로, 먼저 관제 화면의 «안전 해제 (RESET_SAFE)» 를 누릅니다. 시험은 `pip install -r requirements-dev.txt` 뒤 `python -m pytest` 로 돌리며, 린트·타입 검사까지 포함한 명령은 [CONTRIBUTING 8절](CONTRIBUTING.md#8-로컬-검증-pr-전)에 있습니다.

## 개발 방식

- **시험**: 하드웨어 없이 도는 pytest 가 FSM 전이, 패킷 파싱, 안전 판정을 검사하고, 관제 화면은 node 시험으로 따로 검사합니다. 문서의 상태 전이표와 코드의 전이표가 같은지도 시험이 대조합니다([`tests/test_fsm.py`](tests/test_fsm.py)).
- **CI**: [`ci.yml`](.github/workflows/ci.yml)이 ruff, mypy, pytest(`host`·`tools` 커버리지 80%), 펌웨어 빌드와 정적 분석을 PR 마다 돌립니다. `main`·`dev` 는 보호 브랜치라 모든 변경이 PR 로 들어옵니다.
- **라이선스**: 코드는 [Apache-2.0](LICENSE)입니다. 모델 가중치는 `python tools/fetch_models.py` 로 받고, 제조사 모션 라이브러리는 라이선스 표기가 없어 저장소에 넣지 않습니다([models/README.md](models/README.md), [ADR-20](docs/DECISIONS.md#adr-20)).

## 문서 안내

| 문서 | 내용 |
| :--- | :--- |
| [docs/README.md](docs/README.md) | 문서 색인과 읽는 순서 |
| [ARCHITECTURE](docs/ARCHITECTURE.md) | 장치 구성, 3-Tier, 호스트 프로세스, 상태 머신, 코드 지도, 사건 이력 DB |
| [FEATURES](docs/FEATURES.md) | 기능별 판단 흐름, 기준 값, 코드 진입점, 시험 |
| [CASE_STUDIES](docs/CASE_STUDIES.md) | 실측으로 원인을 찾아 고친 사례 |
| [DECISIONS](docs/DECISIONS.md) | 설계 결정 기록(ADR)과 채택하지 않은 대안 |
| [PROTOCOL](docs/PROTOCOL.md) | 호스트·로봇·LiDAR 통신 규약 |
| [docs/evidence/](docs/evidence/) | 실측 원문: 현장 순찰, E2E 지연, LiDAR 측위, PPE 합격 |
| [field_tests/](field_tests/README.md) | 날짜별 실기 시험 기록 |
| [CONTRIBUTING](CONTRIBUTING.md) | 브랜치, 하드웨어 규칙, 코드 규약, CI, 로컬 검증 |
