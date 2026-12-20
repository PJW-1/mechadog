# 통신 프로토콜

이 문서는 Host PC, 로봇(MechDog ESP32), 카메라(XIAO), LiDAR 중계 노드, ROS2 컨테이너 사이의 메시지 규약이다. 송신(Python)과 수신(C++ 펌웨어)은 이 문서를 보고 구현하고, 같은 정본 픽스처로 검증한다([10절](#10-픽스처와-검증)).

## 1. 링크 한눈에

```mermaid
flowchart LR
    HOST["Host PC"] -->|"명령 UDP 5001 · 10Hz"| DOG["MechDog ESP32"]
    DOG -->|"텔레메트리 UDP 5101 · 10Hz"| HOST
    XIAO["XIAO 카메라"] -->|"MJPEG 81 · 음성 82"| HOST
    RELAY["LiDAR 중계 노드"] -->|"SCAN UDP 5201"| HOST
    HOST -->|"SCAN 복사 5203 · ODOM 5204"| ROS["ROS2 컨테이너"]
    ROS -->|"MAP_POSE 5205"| HOST
```

| 링크 | 방향 | 전송 | 포트 (설정 키) | 주기 |
| :--- | :--- | :--- | :--- | :--- |
| 제어 명령 | Host → MechDog | UDP | 5001 (`network.cmd_port`) | 10Hz 고정 (`network.cmd_rate_hz`) |
| 텔레메트리 | MechDog → Host | UDP | 5101 (`network.telemetry_port`) | 10Hz (`network.telemetry_rate_hz`) |
| 영상 | XIAO → Host | HTTP MJPEG | 81 (`network.vision_stream_port`) · 상태 80 (`network.vision_control_port`) | 25fps 상한 |
| 음성 | XIAO → Host | HTTP chunked PCM16LE `GET /audio` | 82 (펌웨어 `kAudioPort`) | 16kHz 모노 연속 |
| LiDAR 스캔 `SCAN` | 중계 노드 → Host | UDP | 5201 (`lidar.scan_port`) | 회전 약 9.90Hz, 한 회전을 여러 데이터그램으로 나눔 |
| 스캔 복사 | Host → ROS2 컨테이너 | UDP | 5203 (`lidar.scan_forward_port`) | 받은 바이트 그대로 |
| 오도메트리 `ODOM` | Host → ROS2 컨테이너 | UDP | 5204 (`lidar.odom_port`) | 10Hz (`lidar.odom_rate_hz`) |
| 지도 자세 `MAP_POSE` | ROS2 컨테이너 → Host | UDP | 5205 (`lidar.map_pose_port`) | 브리지 발행 주기 |

포트는 모두 달라야 한다. 같은 포트를 쓰면 한 소켓에 두 스키마가 섞여 서로를 «모르는 타입» 으로 폐기한다. `test_lidar_scan_port_differs_from_the_other_links` 와 설정 로더가 이를 막는다.

## 2. 공통 규칙

### 메시지 형식

모든 UDP 메시지는 한 줄 JSON 이다. Host 가 보내는 명령과 중계 노드의 `SCAN` 은 `seq` · `ts` · `type` 세 필드를 공통 필수로 갖고, 텔레메트리는 `type` 없이 [7절](#7-텔레메트리-mechdog--host)의 필드를 쓴다.

| 필드 | 타입 | 의미 |
| :--- | :--- | :--- |
| `seq` | int | 송신측 단조 증가, `seq >= 1`. 역전·중복 판정 기준이다 |
| `ts` | int | 밀리초. 명령은 Host epoch, SCAN 은 중계 노드 부팅 후 경과 시간이다 |
| `type` | str | 대문자 고정 |

정수의 절댓값은 C++ 파서 정밀도에 맞춰 2^53 미만이다. `dur`·`lift_time`·`ground_time`·`track` 은 0\~2^31−1 정수이고, `GAIT.height` 와 `LED.blink_hz` 는 음수가 될 수 없다. NaN·무한대·변환 범위를 넘는 수치는 폐기한다.

`seq: 1.5` 같은 실수를 받아들이면 순서 게이트는 `1` 로 기억하고 메시지에는 `1.5` 가 남는다. 그러면 뒤에 오는 정상 `seq: 1` 이 중복으로 폐기되므로, 정수 타입 검사가 수신 규칙의 일부다.

### 타이밍과 세션

| 항목 | 값 | 설정 키 · 구현 |
| :--- | :--- | :--- |
| 명령 타임아웃 | 600ms 동안 유효 명령이 없으면 로봇이 스스로 `FAILSAFE` 래치 | `safety.cmd_timeout_ms` · 펌웨어 `kCommandTimeoutMs` ([ADR-39](DECISIONS.md#adr-39)) |
| 링크 두절 | 3000ms | `safety.link_loss_failsafe_ms` |
| 세션 개시 | 새 연결의 첫 명령은 `STOP`, `seq: 1` | 로봇은 마지막 명령보다 최신 `ts` 인 이 패킷으로 순서 기준을 초기화한다 |

- Host 는 명령을 변화가 없어도 10Hz 로 계속 보낸다. 유효 명령 수신이 곧 링크 생존 신호이므로 별도 하트비트를 두지 않는다.
- Host 프로세스가 재시작하면 `seq` 가 1 부터 다시 시작한다. 새 연결 시작 시각보다 오래된 지연 패킷은 폐기한다.

### `device_id` 와 `boot_id`

로봇 텔레메트리, SCAN, ODOM, MAP_POSE 는 `device_id`(물리 개체)와 `boot_id`(그 개체의 한 번의 부팅 또는 프로세스 실행)를 필수로 싣는다. `boot_id` 는 부팅마다 새로 만드는 불투명 문자열이며 16자리 hex(난수 64비트)를 권장한다. 수신측은 `(device_id, boot_id)` 별로 `seq` 를 검사하므로 재부팅 직후의 `seq=1` 을 바로 받는다. 송신자를 IP 로 구분하지 않는 이유는 DHCP 경계에서 잘못 연결되기 때문이다.

## 3. 제어 명령 11종

```json
{"seq": 1234, "ts": 1756800000123, "type": "MOVE",   "step": 60, "angle": 12}
{"seq": 1235, "ts": 1756800000223, "type": "POSE",   "pitch": 15, "roll": 0, "height": 0, "dur": 300}
{"seq": 1236, "ts": 1756800000323, "type": "GAIT",   "lift_time": 120, "ground_time": 180, "height": 25}
{"seq": 1237, "ts": 1756800000423, "type": "STOP"}
{"seq": 1238, "ts": 1756800000523, "type": "ACTION", "id": 7}
{"seq": 1239, "ts": 1756800000623, "type": "LED",    "color": "red", "blink_hz": 2}
{"seq": 1240, "ts": 1756800000723, "type": "SOUND",  "track": 181}
{"seq": 1241, "ts": 1756800000823, "type": "STATE",  "state": "ALERT"}
{"seq": 1242, "ts": 1756800000923, "type": "ESTOP"}
{"seq": 1243, "ts": 1756800001023, "type": "RESET_SAFE"}
{"seq": 1244, "ts": 1756800001123, "type": "SERVICE", "mode": "enter"}
```

| type | 필수 필드 | 범위 | 로봇 동작 | 안전 래치 중 |
| :--- | :--- | :--- | :--- | :--- |
| `MOVE` | `step`, `angle` | −100\~100 / −30\~30 | 벤더 `move(step, angle)` | 실행 안 함 |
| `POSE` | `pitch`, `roll`, `height`, `dur` | 라이브러리 범위 / `dur` ms | 벤더 `set_pose(pose, dur)` | 실행 안 함 |
| `GAIT` | `lift_time`, `ground_time`, `height` | ms / ms / mm | 수신·검증·ACK 만 하고 적용하지 않음 | 실행 안 함 |
| `STOP` | — | — | `move(0, 0)`. 래치를 풀지 않음 | 받음 |
| `ESTOP` | — | — | `FAILSAFE` 래치와 즉시 보행 정지 | 받음 |
| `RESET_SAFE` | — | — | 원인이 해소됐으면 래치 해제, 보행 0, `IDLE` 복귀 | 받음 |
| `ACTION` | `id` | 0\~15 | 내장 액션 그룹(서기·앉기·엎드리기) | **실행함** |
| `LED` | `color`, `blink_hz` | `escalation.led` 색상명 / 0 = 상시 점등 | 눈 LED | 받음 |
| `SOUND` | `track` | 0\~3000, 0 = 정지 | MP3 모듈(`0x7B`) 트랙 재생 | 받음 |
| `STATE` | `state` | FSM 상태 13종([5절](#5-fsm-상태-13종)) | 저장하고 텔레메트리로 되돌려 보냄 | 받음 |
| `SERVICE` | `mode` | `enter` / `exit` | 서비스 모드 전환 | 받음 |

### 부호 규약

| 값 | 양수의 뜻 | 근거 |
| :--- | :--- | :--- |
| `MOVE.angle` | 반시계(CCW) = 로봇의 좌회전. 우회전은 음수다 | ROS REP-103 과 같다. `tools/ops/teleop.py` 의 `right` 는 `-1.0` 이다 |
| `MOVE.step` | 전진. 회전 방향에는 영향이 없고 요는 `angle` 단독으로 정한다 | 후진 `move(-60, +20)` 에서도 코가 왼쪽(반시계)으로 돈다 |
| `POSE.pitch` | 앞이 내려간다. 텔레메트리 `imu.pitch` 와 같은 부호다 | `pitch=+15` 에서 IMU 17.4, `pitch=-15` 에서 −11.6 |
| LiDAR 원시각 | 센서 원시각 그대로 보낸다 | 로봇 기준 각도 변환은 [8절](#8-lidar-링크) |

- 벤더 서명은 `move(float speed_x, float angle_rate)` 다. `angle` 은 각도가 아니라 회전 속도 지령이라 오래 보내면 더 많이 돌고, `step` 은 보폭이 아니라 전진 속도 지령이다. `mechdog-01` 에서 `step=60` 은 104 mm/s 로 측정되었다(`gait_calibration.forward_mm_per_sec`, [`mechdog-01.yaml`](../config/devices/mechdog-01.yaml)).
- `MOVE` 는 호(arc) 조향이다. `step=0 angle=±30` 의 제자리 회전은 크기 평균 7.37 도/s(n=8, 표준편차 1.81)라 개루프로 쓰지 않고 측위·영상으로 방위를 다시 재는 폐루프에서만 쓴다([ADR-11](DECISIONS.md#adr-11)).
- «고개를 드는» 경계 자세는 음수 `pitch` 다. 그래서 `fsm.alert_pitch_deg` 와 `posture.pitch_up_deg` 가 `-15` 다.

### 타입별 동작 규칙

| type | 규칙 |
| :--- | :--- |
| `POSE` | 벤더 매핑은 `set_pose` 다. `transform` 으로 보내면 `pitch=15` 뒤 `pitch=0` 에서 복귀하지 않는다 |
| `GAIT` | 벤더가 `set_gait_params` 를 노출하지 않아 로봇은 초기값 `150+200=350ms` 로 걷는다. 타입을 지우면 파괴적 변경이므로 «알지만 적용하지 않는» 타입으로 둔다 |
| `ACTION` | 벤더 `action_run` 은 이름을 못 찾아도 오류 없이 돌아온다. 펌웨어는 걸린 시간이 `kActionRanMinMs` 미만이면 `applied: false` 로 답하고, Host 가 재시도를 정한다([`motion_hal.cpp`](../firmware/mechdog_motion/src/motion_hal.cpp)) |
| `ACTION` | 액션은 약 1초 동안 `loop()` 를 막는다. 펌웨어는 그 시간을 Host 침묵으로 세지 않고, 보행 중에는 `ACTION` 을 받지 않는다 |
| `ACTION` | 래치 중에도 실행하는 유일한 구동 명령이다. 래치 시 안정 자세(엎드림)가 `ACTION 2` 로 오고, 표의 액션은 몸을 이동시키지 않는다 |
| `LED` | 모르는 색은 클램핑하지 않고 `applied=false` 다 |
| `STATE` | 로봇은 이 값을 판단 근거로 쓰지 않는다. 모르는 `state` 값은 폐기 + WARN 이다 |

### `SOUND`

로봇 말하기는 IIC1 의 MP3 모듈(`0x7B`)이 TF 카드 트랙을 재생하는 방식이다([ADR-38](DECISIONS.md#adr-38)). 실측 원자료는 [MP3 드라이버 실측 폴더](../field_tests/results/20260924_4.7.20-mp3-driver/)에 있다.

| 항목 | 동작 |
| :--- | :--- |
| `track` | 1 이상은 그 트랙 재생, 0 은 정지(레지스터 `0x06`). 번호는 파일 이름 앞 네 자리다(`17` → `/MP3/0017….mp3`). 한글 파일명도 재생된다 |
| 범위 밖 | 클램핑하지 않고 `applied=false` 다. 잘라 받으면 다른 문장이 나가기 때문이다 |
| 쓰기 순서 | 레지스터 `0x01` 에 트랙 번호를 2바이트 리틀엔디언으로 쓰면 재생이 시작된다. 20ms 뒤 음량 레지스터 `0x0C` 에 `MECHADOG_MP3_VOLUME`(기본 28, 0\~30)을 쓴다. 모듈은 재생 중에 받은 음량만 반영한다 |
| 모듈 무응답 | 5회 시도 뒤 버리고 시리얼에 `SOUND dropped` 를 남긴다. `applied=true` 는 «받았다» 는 뜻이다 |
| TF 카드 | 모듈은 전원 투입 때 카드를 한 번 읽는다. 켠 뒤에 꽂은 카드는 로봇 전원을 다시 넣어야 읽힌다 |
| 재전송 | 런타임은 `SOUND` 의 ACK 가 300ms 안에 오지 않으면 같은 트랙을 새 `seq` 로 최대 2번 다시 싣고, 그래도 없으면 `sound_unacked` 경고를 남긴다 |
| Host 진입점 | 런타임 API `POST /api/command/sound` `{"track": N}`. 정수가 아니면 400, 0\~3000 밖이면 `accepted=false` 로 거절한다 |

### `SERVICE`

구동 펌웨어에 `MECHADOG_ENABLE_TASK_WDT=1` 로 컴파일된 확장 기능이며, 루프 워치독을 몸이 주차된 상태에서만 켠다.

| | `enter` | `exit` |
| :--- | :--- | :--- |
| 동작 | 보행 정지 → SAFE 래치 → 보행 차단 → 워치독 arm | 워치독 disarm → 보행 차단 해제 |
| 래치 | 워치독 재부팅은 항상 정지 상태에서만 일어난다 | SAFE 래치는 남는다. 보행 복귀에는 `RESET_SAFE` 가 따로 필요하다 |

- 워치독을 지원하지 않는 빌드는 `applied=false` 로 답하고, 모르는 `mode` 값은 폐기 + WARN 이다. `failsafe_count` 는 올리지 않는다.
- 보드의 사용자 버튼(GPIO5, 액티브 로우)을 누르는 에지에서도 같은 전환이 일어난다.
- 정지 OTA(`/firmware`)는 서비스 모드일 때만 받는다. 텔레메트리 `flags.service` 와 ACK 의 `service_mode`·`wdt_armed` 로 모드를 확인한다.

## 4. 안전 정지와 해제

```mermaid
flowchart TD
    A["ESTOP · 링크 두절 · 저전압 · 명령 타임아웃"] --> B["로봇 FAILSAFE 래치"]
    B --> C{"조작자가 확인했는가"}
    C -->|"예"| D["Host 가 RESET_SAFE 송신"]
    D --> E{"링크 복구 · 저전압 해소"}
    E -->|"아니오"| B
    E -->|"예"| F["래치 해제 · IDLE"]
    F --> G{"텔레메트리 safety_latched=false"}
    G -->|"예"| H["Host FSM 이 FAILSAFE 를 떠남"]
```

- `STOP` 은 일반 보행 정지이고 래치를 풀지 않는다. 래치 중에는 `MOVE`·`POSE`·`GAIT` 를 실행하지 않는다.
- 유효 패킷은 링크 생존 확인에만 쓰이고, 이동이나 `STATE` 값으로 래치를 풀 수 없다.
- 해제 후 이전 `MOVE` 는 폐기되고 새 이동 명령 전까지 정지한다. 장애물 반사 정지는 리셋과 무관하게 유지된다.
- 패킷 수락과 실제 해제는 다르다. Host 는 텔레메트리의 `safety_latched=false` 를 확인한 뒤에만 `FAILSAFE` 를 떠난다([ADR-21](DECISIONS.md#adr-21)).
- `ESTOP`·`RESET_SAFE` 를 모르는 구형 펌웨어는 이를 규칙 ④로 무시한다. 명령 추가의 구문 호환이 안전 기능 호환을 뜻하지 않으므로, 실기 운용 전에 송수신을 함께 갱신한다.

## 5. FSM 상태 13종

FSM 은 Host 에서 돈다. 로봇이 스스로 아는 상태는 온보드 3종이고, 나머지는 Host 가 `STATE` 로 내려보낸 값을 로봇이 되돌려 보낸다. 정본은 [아키텍처](ARCHITECTURE.md)의 전이표이며 `test_fsm_states_match_the_transition_table` 이 코드와 대조한다.

| 상태 | 뜻 | 판정 주체 |
| :--- | :--- | :--- |
| `PATROL` | 순찰 보행 | 온보드 |
| `AVOID` | 초음파 반사 정지(`safety.obstacle_stop_cm: 7`)와 회피 | 온보드 |
| `FAILSAFE` | 링크 두절·저전압·E-Stop 래치 | 온보드 |
| `IDLE` | 기동 후 순찰 전, `FAILSAFE` 해제의 착지점 | Host |
| `SCAN` | 멈춰서 상체 스캔 | Host |
| `ALERT` | 사람 검출, 고개 든 경계 자세 | Host |
| `TRACK` | 선회 보행으로 대상 추종 | Host |
| `LOST` | 대상 상실 또는 측위 상실 | Host |
| `AUTH_WAIT` | 사원증·암구호 인증 대기 | Host |
| `MANUAL` | 수동 조작. 반사 정지는 유지 | Host |
| `HAZARD_DISPATCH` | 위험구역 출동 이동 | Host |
| `HAZARD_SCAN` | 위험구역 판독(VLM) | Host |
| `ZONE_INSPECT` | 구역 도착 후 장면 판독 | Host |

- 온보드 3종은 `STATE` 없이도 보고된다. 링크가 끊긴 상태에서는 Host 가 `FAILSAFE` 를 알려 줄 수 없기 때문이다.
- 온보드 판정이 항상 우선한다. Host 가 `PATROL` 을 보내도 로봇이 래치되었으면 `FAILSAFE` 를 보고한다.
- 되돌아온 `state` 는 판단 근거로 쓰지 않는다. 해제는 `safety_latched`, 회피 종료는 `flags.obstacle` 로 판단한다([ADR-22](DECISIONS.md#adr-22), [사례 3](CASE_STUDIES.md#3-반향된-상태값이-host-를-잠글-수-있던-문제)).

## 6. 명령 수신측 검증 규칙

펌웨어는 다음 다섯 규칙을 이 순서로 구현한다.

| # | 규칙 | 이유 |
| :-- | :--- | :--- |
| ① | `seq` 가 마지막 수신값 이하면 **폐기** | UDP 순서 역전과 중복을 막는다 |
| ② | 필드가 범위를 벗어나면 **클램핑**(폐기 아님). 예외는 `SOUND.track` 과 `LED.color` | 명령이 조용히 사라지는 것보다 낫다 |
| ③ | 파싱 실패 시 **폐기**하고 타임아웃 카운터를 갱신하지 않는다 | 깨진 패킷을 생존 신호로 세면 페일세이프가 걸리지 않는다 |
| ④ | 모르는 `type` 은 **폐기 + WARN** | 타입 추가를 하위 호환으로 만든다 |
| ⑤ | 타입 위반(`seq`·`ts` 가 정수 아님, `type` 이 문자열 아님)은 **폐기** | `{"type": []}` 를 목록과 먼저 대조하면 수신 루프가 예외로 죽는다 |

문자열이지만 모르는 값은 ④(WARN)이고 문자열이 아닌 값은 ⑤(조용히 폐기)다. WARN 은 «상대가 새 타입을 쓰기 시작했다» 는 신호이므로 기형 데이터를 섞지 않는다.

## 7. 텔레메트리 (MechDog → Host)

```json
{"seq": 88, "ts": 1756800000500, "device_id": "mechdog-b", "boot_id": "7f3a91c2e8b40d65",
 "state": "PATROL", "dist_cm": 47, "imu": {"pitch": 1.2, "roll": -0.4, "yaw": 183.5},
 "batt_v": 7.62, "last_cmd_age_ms": 34, "safety_latched": false,
 "flags": {"lowbatt": false, "tipped": false, "link_ok": true, "obstacle": false}}
```

| 필드 | 뜻 |
| :--- | :--- |
| `safety_latched` | 로봇 자체 래치. Host 가 보낸 값이 반향되지 않으므로 해제 판단에 쓴다. 구형 펌웨어에는 없어 ②의 필수 필드는 아니지만, Host 는 이 값이 `false` 로 와야 `FAILSAFE` 를 떠난다([4절](#4-안전-정지와-해제)) |
| `flags.obstacle` | 근거리 반사 정지가 지금 걸려 있는가. 선택 필드이며, 없으면 구형 펌웨어로 본다 |
| `flags.service` | 서비스 모드 여부. 선택 필드 |

ESP32 는 파일 로깅을 하지 않으며 텔레메트리가 곧 로그다.

| # | 텔레메트리 수신 규칙 |
| :-- | :--- |
| ① | 같은 `(device_id, boot_id)` 안에서 `seq` 역전·중복은 폐기한다. 새 `boot_id` 의 `seq=1` 은 수락한다 |
| ② | `seq`·`ts`·`device_id`·`boot_id`·`state`·`dist_cm`·`imu`·`batt_v`·`last_cmd_age_ms`·`flags` 중 하나라도 없으면 폐기한다 |
| ③ | 모르는 `state` 는 폐기 + WARN 이다 |
| ④ | `batt_v` 가 6.0\~8.6V 밖이거나 `dist_cm` 이 음수면 폐기한다 |
| ⑤ | `flags.tipped` 인데 `state` 가 `FAILSAFE` 가 아니면 폐기 + WARN 이다 |

④의 상한 8.6V 는 2S 만충 8.4V 에 ADC 오차 여유를 더한 값이고, 저전압 판정(`safety.battery_warn_v: 7.0`, `safety.battery_shutdown_v: 6.6`)과 무관하다([ADR-30](DECISIONS.md#adr-30)). `lowbatt` 는 `PATROL` 과 공존할 수 있으므로 ⑤의 대상이 아니다.

## 8. LiDAR 링크

LiDAR 는 보행 제어 루프를 방해하지 않도록 로봇 메인보드가 아니라 별도 ESP32 DevKit 중계 노드에 붙는다. 중계 노드는 LD19 를 UART 로 읽어 `SCAN` 을 UDP 로 보낸다([중계 README](../firmware/lidar_relay/README.md)).

### `SCAN` (중계 노드 → Host, 5201)

```json
{"seq": 12, "ts": 1200123, "type": "SCAN", "device_id": "lidar-01", "boot_id": "7f3a91c2e8b40d65", "points": [[0.0, 1250], [1.0, 1249, 200]]}
```

| 필드 | 타입 | 뜻 |
| :--- | :--- | :--- |
| `seq` | int | 부팅 안에서 단조 증가하며 Scan ID 를 겸한다. `scan_id` 는 따로 두지 않는다 |
| `ts` | int | 중계 노드 부팅 후 경과 ms. 신선도는 Host 수신 시각으로 판단한다 |
| `device_id` · `boot_id` | str | 중계 노드 개체(`lidar-<mac12>`)와 부팅 |
| `points` | 배열 | `[angle_deg, dist_mm]` 또는 `[angle_deg, dist_mm, quality]`, 최대 2000점 |

| 원소 | 타입 | 범위 |
| :--- | :--- | :--- |
| `angle_deg` | 실수, deg | 제한 없음. 수신측이 한 바퀴로 접는다 |
| `dist_mm` | 정수, mm | `> 0`. `0` 은 LD19 의 측정 실패 값이다 |
| `quality` | 정수 | 선택, 0\~255. 판단에 쓰지 않는다 |

- ESP32 Wi-Fi UDP 는 MTU(약 1460B)를 넘는 데이터그램을 잘라 내므로, 중계 노드는 한 바퀴(약 450점)를 72점 이하의 부채꼴 조각으로 나눠 연속 `seq` 로 보낸다. 조각 하나하나가 유효한 `SCAN` 이다.
- 센서 회전은 약 9.90Hz, ROS2 `/scan` 발행은 9.919Hz 로 측정되었다([현장 실측 5절](evidence/measurements/2026-10-06-field-patrol.md#5-우회와-남은-측정)). 패킷 빈도는 회전 빈도보다 높으므로 둘을 섞지 않는다.
- 단위 deg·mm 는 LD19 가 UART 로 내보내는 단위와 같아 중계 MCU 가 변환하지 않는다. Host 내부는 m·rad 로 계산하며 변환은 [`host/common/units.py`](../host/common/units.py) 한 곳에서만 한다.
- 로봇 기준 각도 = (원시각 × `lidar.angle_direction` + `lidar.mount_yaw_deg`) mod 360 이다. 설정값은 `-1` 과 `270` 이므로 원시 270/180/90/0° 가 정면/왼쪽/뒤/오른쪽이다.

| # | SCAN 수신 규칙 ([`ScanDecoder`](../host/common/lidar_link.py)) |
| :-- | :--- |
| ①\~⑤ | 텔레메트리와 같다: `(device_id, boot_id)` 별 `seq` 역전·중복 폐기, 필수 필드 누락 폐기, 파싱 실패 폐기(두절 타이머 갱신 안 함), 모르는 `type` 폐기 + WARN, 타입 위반 폐기(`points` 가 배열 아님 포함) |
| ⑥ | 기형 점(`dist_mm <= 0`, 수치 아닌 원소, 원소 1개 또는 4개 이상)은 그 점만 버리고 스캔은 수락한다. 버린 점 수는 호출자에게 돌려준다 |

- 한 장을 통째로 버리면 약 100ms 의 측위 공백이 생기므로 ⑥을 둔다. 점이 하나도 없는 빈 스캔도 수락한다. 센서가 아무것도 못 본 것을 링크 두절로 기록하지 않기 위해서다.
- 스캔 입력 두절(`lidar.scan_stall_timeout_ms: 1500`)과 위치 갱신 만료(`localization.pose_timeout_ms: 500`)는 별개다. 중계 노드는 보행 중에도 송신하고, Host 는 조각마다 근접 위험을 판정하며 측위 채택은 완성된 회전에 별도 조건으로 정한다.

### `ODOM` (Host → ROS2 컨테이너, 5204)

로봇에는 바퀴 엔코더가 없다. Host 는 실제로 보낸 명령 × 기체별 `gait_calibration` 속도로 거리를, IMU yaw 변화량으로 방향을 적분해([`host/slam/odometry.py`](../host/slam/odometry.py)) `odom_bridge.py` 로 보내고, 브리지가 `odom → base_link` tf 를 낸다.

```json
{"seq": 42, "ts": 1790000000123, "type": "ODOM", "device_id": "mechdog-01", "boot_id": "5c1e0a9b7d3f2468", "x_m": 1.204, "y_m": -0.117, "yaw_rad": 0.52, "valid": true}
```

| 필드 | 타입 | 뜻 |
| :--- | :--- | :--- |
| `ts` | int | 자세가 가리키는 Host epoch ms. 브리지는 수신 시각을 ROS 시각으로 쓴다 |
| `boot_id` | str | 순찰기 프로세스 한 번의 실행 |
| `x_m` · `y_m` · `yaw_rad` | 실수 | `odom` 프레임 위치(m)와 방위(rad, `[-π, π)`) |
| `valid` | bool | 거짓이면 좌표를 쓰지 않는다. `0`/`1` 은 받지 않는다 |

- 검증은 SCAN 규칙 ①\~⑤를 그대로 쓴다([`OdomDecoder`](../host/common/odom_link.py)). 좌표는 유한한 수여야 한다.
- IMU 표본이 없거나 `lidar.odom_imu_stale_ms`(500ms)보다 오래되면 `valid=false` 다. `gait_calibration` 이 없는 기체는 `ODOM` 을 보내지 않는다.
- 로봇이 `safety_latched=true` 나 `flags.obstacle=true` 를 보고하는 동안은 이동 거리를 0 으로 센다. 명령 추정과 보고 중 어느 쪽이든 정지라 하면 정지다.

### `MAP_POSE` (ROS2 컨테이너 → Host, 5205)

`docker/ros2/pose_bridge.py` 가 `slam_toolbox` 의 `map → base_link` 를 읽어 `tools/ops/patrol_run.py` 순찰기로 돌려준다.

```json
{"seq":42,"ts":912345,"type":"MAP_POSE","device_id":"mechdog-02","boot_id":"5c1e0a9b7d3f2468","frame_id":"map","child_frame_id":"base_link","x_m":1.204,"y_m":-0.117,"yaw_rad":0.52,"valid":true}
```

- 검증은 `ODOM` 과 같고, `frame_id`·`child_frame_id` 가 `map`·`base_link` 가 아니거나 `device_id` 가 순찰기의 `--device` 와 다르면 폐기한다([`MapPoseDecoder`](../host/common/map_pose_link.py)).
- `valid=false` 는 마지막 자세를 갱신하지 않는다. 유효 자세가 `localization.pose_timeout_ms` 동안 오지 않으면 순찰기는 `LOST` 로 전환해 보행을 멈춘다. 이 상태는 안전 래치가 아니다.

### `LaserScan` 매핑 (스캔 브리지)

| `LaserScan` 필드 | 값 |
| :--- | :--- |
| `header.stamp` | 한 회전 첫 조각의 ROS2 수신 시각 |
| `header.frame_id` | `laser`. `base_link` 로 두지 않는다 |
| `angle_min` · `angle_max` · `angle_increment` | `0` · `2π − angle_increment` · `2π / len(ranges)` |
| `range_min` · `range_max` | `lidar.range_min_mm` · `lidar.range_max_mm` ÷ 1000 (m) |
| `ranges[i]` | `dist_mm` ÷ 1000. 빈 각도 칸은 `inf` 로 채운다 |

`ranges` 는 고정 간격 배열이므로 브리지는 점을 각도 빈으로 재배열하고, 빈 개수는 센서 공칭 분해능으로 고정한다. 빈 칸을 `0` 으로 채우면 `slam_toolbox` 가 발밑에 벽이 있다고 읽는다.

## 9. 스키마 확장 정책

| 유형 | 예 | 절차 |
| :--- | :--- | :--- |
| 하위 호환 | 새 `type`, 옵션 필드 추가 | 자유롭게 진행하고 PR 본문에 한 줄 적는다 |
| 파괴적 | 필드명·단위·의미·범위 변경, 타입 삭제 | 송신·수신·픽스처를 함께 고친다 |

규칙 ④ 덕분에 한쪽이 먼저 새 타입을 보내도 기존 동작이 깨지지 않는다.

## 10. 픽스처와 검증

정본은 문서와 픽스처이고 구현은 Python 과 C++ 두 벌이다. 두 구현이 같은 픽스처를 통과해야 하므로, 한쪽만 바꾸면 CI 가 실패한다.

| 파일 | 역할 |
| :--- | :--- |
| `tests/fixtures/protocol_samples.jsonl` | 유효 명령 11종과 경계값 |
| `tests/fixtures/protocol_sessions.jsonl` | Host 재시작, 이전 세션 폐기, 정수·부호 검증 |
| `tests/fixtures/protocol_invalid.jsonl` | 폐기·클램핑 대상과 `_expect` 기대 동작 |
| `tests/fixtures/telemetry_samples.jsonl` · `telemetry_invalid.jsonl` | 상태 13종, 안전 임계 경계값, 폐기 대상 |
| `tests/fixtures/lidar_samples.jsonl` · `lidar_invalid.jsonl` | 유효 거리 경계값, 폐기·부분 수락 대상 |
| [`host/common/protocol.py`](../host/common/protocol.py) | `CommandEncoder`·`CommandDecoder`·`TelemetryDecoder`. C++ 파서의 참조 구현 |
| [`firmware/mechdog_motion/test/test_command_parser.cpp`](../firmware/mechdog_motion/test/test_command_parser.cpp) | C++ 파서가 같은 픽스처를 호스트 컴파일로 읽어 대조 |
| `tests/test_protocol_fixtures.py` · `test_protocol.py` · `test_telemetry_fixtures.py` · `test_lidar_link.py` | 픽스처 일관성, 구현 검증, `config.yaml` 교차 검증 |

- 텔레메트리 픽스처에는 `battery_warn_v`·`battery_shutdown_v`·`tip_angle_deg`·`obstacle_stop_cm`·`cmd_timeout_ms`·`link_loss_failsafe_ms` 의 경계값이, LiDAR 픽스처에는 `range_min_mm`·`range_max_mm` 의 경계값이 정확히 들어 있어야 한다. 설정을 바꾸면 픽스처도 함께 바꾸게 하는 장치다.
- 기대값을 픽스처의 `_expect` 에 두는 이유는 C++ 쪽도 같은 파일로 대조해야 하기 때문이다.
- 새 타입을 추가하면 픽스처에도 한 줄 넣는다. 빠뜨리면 `test_samples_cover_every_known_type` 이, 이 문서에서 빠뜨리면 `test_protocol_doc_documents_every_known_type` 이 실패한다.
