# 기여 안내

처음이라면 [문서 색인](docs/README.md)과 [아키텍처](docs/ARCHITECTURE.md)를 먼저 본다. 메시지 스키마의 정본은 [통신 프로토콜](docs/PROTOCOL.md)이다. 환경은 `powershell -ExecutionPolicy Bypass -File scripts\setup.ps1` 로 세팅한다.

## 1. 브랜치와 PR

| 브랜치 | 용도 | 규칙 |
| :--- | :--- | :--- |
| `main` | 릴리스·시연용 안정 버전 | PR 필수, CI 통과 필수, Code Owner 승인 필수, 강제 푸시·삭제 금지 |
| `dev` | 통합 브랜치 | PR 필수, CI 통과 필수, 강제 푸시·삭제 금지 |
| `feature/*` · `fix/*` · `docs/*` | 작업 브랜치 | `dev` 로 PR 을 올린다 |

- PR 본문에는 변경을 어떻게 확인했는지(시험 결과, 실기 확인)를 적는다. 이슈는 `Closes #N` 또는 `Refs #N` 으로 잇는다.
- `dev` → `main` 승격은 소유자가 한다. 병합 뒤 `main` 머리에 SemVer 태그를 올리면 CI 릴리스 잡이 펌웨어를 첨부한 릴리스를 만든다.
- 커밋 메시지는 `<type>(<scope>): <요약>` 형식이다. type 은 `feat`·`fix`·`docs`·`test`·`refactor`·`chore`, scope 는 `motion`·`vision`·`fsm`·`dash`·`proto`·`ci` 등이다. 본문에는 무엇보다 왜를 적는다.
- 비밀값(`wifi_secrets.h`, `config/secrets.yaml`, `.env`)과 벤더 라이브러리 파일은 커밋하지 않는다([ADR-20](docs/DECISIONS.md#adr-20)).

## 2. 하드웨어 규칙

| 규칙 | 내용 |
| :--- | :--- |
| 개체 프로파일 지정 | 실기 실행은 `--device <unit-id>` 로 그 기체의 `config/devices/*.yaml` 을 지정한다 |
| 보정값은 기체별로 잰다 | `servo_offset` 과 `gait_calibration` 은 그 기체에서 재서 그 기체 프로파일에만 적는다. `mechdog-01` 과 `mechdog-02` 는 직진 편향 방향부터 다르다 |
| 검수 기준기 | 검수 기체는 프로파일의 `reference_role` 로 지정하고, 성능 수치는 그 기체의 실측으로 적는다 |
| 안전 로직은 온보드에 둔다 | 초음파 반사 정지, 명령 타임아웃, 링크 두절, 저전압 판정은 로봇 펌웨어가 한다. Host 로 옮기는 PR 은 받지 않는다 |
| 카메라와 로봇 펌웨어를 섞지 않는다 | 한 PR 이 `firmware/xiao_vision` 과 `firmware/mechdog_motion`·`firmware/lidar_relay` 의 코드 파일을 함께 바꾸면 CI 의 `Firmware scope guard`(`tools/dev/check_firmware_scope.py`)가 막는다 |

## 3. 코드 규약

| 축 | 규칙 |
| :--- | :--- |
| 파라미터화 | 상수는 `config/config.yaml` 에서 읽는다. 로더(`host/common/config.py` `validate_base_config`)는 조합이 불가능한 설정을 기동 전에 거부한다 |
| 예외 처리 | 소켓·HTTP·시리얼 같은 외부 I/O 에는 타임아웃을 두고, 실패하면 정지 쪽으로 판단한다 |
| 성능 | 추론은 워커 스레드로 분리하고, 프레임 큐는 최신 프레임을 우선해 오래된 것을 버린다 |
| 로깅 | `print()` 대신 `host/common/logging_setup.py` 를 쓴다([4절](#4-로그-형식과-샘플링)) |

- 판단 로직(FSM, 안전 판정, 패킷 파싱)은 하드웨어 호출과 분리해서 하드웨어 없이 pytest 로 검증할 수 있게 쓴다.
- 안전 로직에 상태 억제 플래그를 두지 않고 임계값으로 조정한다. 온보드 코드에는 보행 루프를 막는 블로킹 지연을 두지 않는다.
- 사람까지의 거리를 미터로 구하지 않고 bbox 로 직접 판정한다([ADR-15](docs/DECISIONS.md#adr-15)).
- 메시지 스키마는 필드 추가가 언제나 하위 호환이고, 바꾸거나 지우는 변경은 `host/common/protocol.py`, `firmware/mechdog_motion/src/command_parser.*`, `tools/mock/mock_mechdog.py`, `tests/fixtures/` 를 함께 고친다([프로토콜 9절](docs/PROTOCOL.md#9-스키마-확장-정책)).

## 4. 로그 형식과 샘플링

로그는 JSON Lines(`logging.format: jsonl`)이며 레코드마다 `ts`·`level`·`device_id`·`seq`·`state`·`escalation` 을 싣는다. 이 필수 컨텍스트는 `tests/fixtures/log_samples.jsonl` 과 `tests/test_logging.py` 가 강제한다.

```json
{"ts":1756800000123,"level":"INFO","device_id":"ref","seq":1234,"state":"ALERT","escalation":"L2","event":"auth_timeout","detail":{"attempts":2}}
```

| 원칙 | 방법 | 구현 |
| :--- | :--- | :--- |
| 엣지 트리거 | 값이 바뀔 때만 기록한다. FSM 전이는 트리거와 함께 `INFO` 로 남긴다 | `EdgeTrigger` |
| 주기 요약 | fps·지연·검출 수·드롭 수는 1초에 한 줄로 모은다 | `PeriodicSummary` |
| 온보드 로그 = 텔레메트리 | ESP32 는 파일 로깅을 하지 않는다. 10Hz 텔레메트리와 명령 ACK 의 `failsafe_count` 가 로그 역할을 한다 | [프로토콜 7절](docs/PROTOCOL.md#7-텔레메트리-mechdog--host) |

기본 레벨은 `logging.level: INFO` 이고, 로그는 `logging.dir`(`logs`)에 `rotate_mb: 10`·`rotate_keep: 5` 로 회전한다. 이벤트 스냅샷은 회전되지 않도록 `logging.blackbox_dir`(`blackbox`)에 따로 둔다.

## 5. 시험 구조

| 원칙 | 방법 | 예 |
| :--- | :--- | :--- |
| 시간을 주입한다 | `time.time()` 을 직접 부르지 않고 `now_ms` 를 인자로 받는다. 600ms 타임아웃도 0초에 검증한다 | `tests/conftest.py` 의 `FakeClock`, `PersonGate.observe(now_ms, ...)` |
| 하드웨어를 주입한다 | HAL 은 인터페이스로 부르고 시험에서는 목으로 바꾼다. 판정(순수 함수)과 실행(HAL)을 나눈다 | `tools/mock/mock_mechdog.py` |
| FSM 은 표 주도로 전수 검증한다 | 전이표를 데이터(`TRANSITIONS`)로 두고 모든 상태 × 사건 쌍을 순회한다 | `tests/test_fsm.py` `test_every_state_event_pair_matches_the_table` |
| Python 과 C++ 이 같은 픽스처를 쓴다 | 기대값을 픽스처의 `_expect` 에 두고, C++ 파서를 리눅스 CI 에서 호스트 컴파일해 같은 파일로 대조한다 | `firmware/mechdog_motion/test/test_command_parser.cpp` |

설정값과 픽스처도 교차 검증한다. 안전 임계(`cmd_timeout_ms`, `link_loss_failsafe_ms`, `obstacle_stop_cm` 등)의 경계값이 텔레메트리 픽스처에 없으면 `tests/test_telemetry_fixtures.py` 가 실패한다.

## 6. CI 게이트

| 잡 | 단계 |
| :--- | :--- |
| Python Quality | `wbs_assignments.py --check`, `check_doc_links.py`, `ruff check`, `ruff format --check`, `mypy host`, `pytest --cov-fail-under=80` |
| Firmware Quality | 펌웨어 범위 검사, `clang-format`, `cppcheck`, C++ 호스트 단위 시험(명령 파서·LiDAR 중계), C++ 인코더 출력을 Python 디코더로 교차 검증 |
| Firmware Build | MechDog-Motion, XIAO-Vision, Lidar-Relay 스케치 컴파일 |

커버리지 하한은 `--cov=host --cov=tools` 기준 80% 다. `tools/` 를 함께 세는 이유는 가상 로봇(`mock_mechdog.py`)이 시험 도구이면서 시험 대상이기 때문이다. 하한을 실측치까지 올리지 않는 이유는 수치 유지가 목적이 되어 의미 없는 시험이 늘기 때문이다.

## 7. 실행 프로바이더는 교집합으로 고른다

`vision.providers`(기본 `[DmlExecutionProvider, CPUExecutionProvider]`)는 선호 순서다. [`select_providers`](host/vision/providers.py)는 설치된 EP 와의 교집합을 선호 순서대로 남기고 CPU 를 마지막에 붙이며, `log_selection` 은 GPU 를 선호했는데 CPU 로 떨어지면 `execution_provider_cpu_only` 를 `WARNING` 으로 남긴다.

`onnxruntime` 과 `onnxruntime-directml` 을 함께 설치하면 오류 없이 한쪽이 다른 쪽을 가린다. 둘 다 설치된 PC 에서 DirectML 이 사라져 CPU 로 61.9ms 가 걸렸고, 정리 후 8.2ms 였다. Windows 에는 `onnxruntime-directml` 하나만 둔다.

## 8. 로컬 검증 (PR 전)

```bash
ruff check .
ruff format --check .
mypy host
pytest -q --cov=host --cov=tools --cov-fail-under=80
python tools/dev/check_doc_links.py
python tools/dev/wbs_assignments.py --check
```

- 펌웨어를 고쳤으면 `clang-format --dry-run --Werror` 와 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/mechdog_motion` 을 돌린다. 펌웨어는 기본적으로 서보를 움직이지 않는 dry-run 구성으로 컴파일된다.
- 대시보드 웹 시험은 `host/dashboard` 에서 `npm test` 로 돈다. 검출을 실제로 돌려 볼 때만 `python tools/fetch_models.py` 로 가중치를 받는다.
- `requirements*.txt` 를 고쳤으면 `uv pip compile` 로 CI 용 `*.lock` 을 다시 만든다(Linux·CPython 3.12, `--generate-hashes`).
- 개발 콘솔은 cp949 라 `print()` 에 ASCII·한글 밖의 문자를 넣으면 `UnicodeEncodeError` 가 난다. 파일은 `encoding="utf-8"` 로 쓴다.
