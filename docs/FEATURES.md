# 기능

이 문서는 순찰 로봇 MechDog 의 기능을 하나씩 설명한다. 기능마다 판단 흐름 그림, 핵심 기준 표, 코드 진입점, 시험 파일을 둔다.
설정 키는 [`config/config.yaml`](../config/config.yaml)(공장 모드 기본값)과 [`config/devices/mechdog-02.yaml`](../config/devices/mechdog-02.yaml)(시연 기체)에서 읽은 값이다. 두 값이 다르면 표에 둘을 나눠 적는다.

| 절 | 무엇을 하나 |
| :--- | :--- |
| [안전과 페일세이프](#안전과-페일세이프) | 링크·배터리·근거리 장애물에서 로봇 펌웨어가 스스로 멈춘다 |
| [순찰과 장애물](#순찰과-장애물) | LiDAR 로 길을 따라가고, 막히면 우회하거나 가벼운 경고를 낸다 |
| [사람 확인·추종](#사람-확인추종) | 사람을 확정하고 정지선까지 다가가 정면을 맞춘다 |
| [경비 인증과 대응 단계](#경비-인증과-대응-단계) | 암구호와 사원증으로 인증하고, 대응 단계 L0~L3·F 를 올리고 내린다 |
| [공장 모드](#공장-모드) | 보호구 판정, 쓰러짐 확정, VLM 판독 |
| [영상 스트림과 추론 워커](#영상-스트림과-추론-워커) | 카메라 스트림을 받아 제어 루프를 막지 않고 검출한다 |
| [관제 화면](#관제-화면) | 상태·영상·사건을 보여 주고 비상정지와 수동 조작을 받는다 |
| [공장 모드 시연 한 바퀴](#공장-모드-시연-한-바퀴) | 시연 기체가 한 바퀴에 보여 주는 장면과 설정 |

---

## 안전과 페일세이프

호스트가 멈추거나 무선이 끊기거나 배터리가 떨어지면 로봇 펌웨어가 스스로 보행을 멈추고 래치를 건다. 래치는 사람이 해제를 요청하고 로봇이 «풀렸다» 고 보고해야 풀린다.

```mermaid
flowchart TD
  A["펌웨어 loop 한 회전"] --> C{"Wi-Fi 끊김 · ESTOP · 유효 명령 600ms 없음 · 6.6V 이하 3표본?"}
  C -->|아니요| A
  C -->|예| L["FAILSAFE 래치 · 보행 정지"]
  LL["호스트: 텔레메트리와 명령 ACK 가 3000ms 없음 · LINK_LOST"] --> H
  L --> H["호스트 FSM FAILSAFE · 눈 흰색"]
  H --> O{"사람이 원인을 확인하고 해제를 요청했나?"}
  O -->|아니요| H
  O -->|예| R["STOP 유지 + RESET_SAFE 송신"]
  R --> W{"저전압 원인이 남았거나 OTA 확인 대기 이미지인가?"}
  W -->|예 · 거부| H
  W -->|아니요| U["래치 해제 · safety_latched=false 보고"]
  U --> I["RESET_CONFIRMED · 호스트 IDLE"]
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 명령 타임아웃 → 래치 | 마지막 유효 명령 뒤 600ms | `safety.cmd_timeout_ms` | [ADR-39](DECISIONS.md#adr-39) |
| 호스트 링크 두절 → `LINK_LOST` | 텔레메트리와 명령 ACK 가 모두 3000ms 없음 | `safety.link_loss_failsafe_ms` | [ADR-47](DECISIONS.md#adr-47) |
| 저전압 경고 · 셧다운 | 7.0V 이하 1표본은 경고만, 6.6V 이하 새 표본 3개 연속이면 래치 | `safety.battery_warn_v` · `safety.battery_shutdown_v` | [저전압 실측](../field_tests/results/20260917_3.2.6-obstacle-stop/battery.md) |
| 초음파 반사 정지 · 해제 | 7cm 미만 2표본 연속이면 정지, 10cm 이상 5표본 연속이면 해제 | `safety.obstacle_stop_cm` | [ADR-47](DECISIONS.md#adr-47) |
| 반사 정지 중 허용 명령 | 후진 · 제자리 조향 · 정지 (전진만 거부) | — | [ADR-22](DECISIONS.md#adr-22) · [반사 정지 실측](../field_tests/results/20260917_3.2.6-obstacle-stop/summary.md) |
| 해제 확인 | 로봇이 `safety_latched=false` 를 보고한 뒤에만 `RESET_CONFIRMED` | — | [ADR-21](DECISIONS.md#adr-21) |

반사 정지는 래치가 아니며, 전방이 비면 로봇이 스스로 푼다. 받침대 위 시험에서 장애물 앞 전진 거부, 같은 자리 후진 허용, 치운 뒤 복귀를 포함한 9개 확인 항목이 모두 통과했다([반사 정지 실측](../field_tests/results/20260917_3.2.6-obstacle-stop/summary.md)).

- 코드: `firmware/mechdog_motion/mechdog_motion.ino` 의 `loop` · `applyCommand`, `firmware/mechdog_motion/src/safety_monitor.cpp` 의 `SafetyMonitor::update`, `host/behavior/fsm.py` 의 `Behavior._watch_links`, `host/runtime.py` 의 `Runtime.request_reset`
- 시험: tests/test_safety.py · tests/test_fsm.py · firmware/mechdog_motion/test/test_safety_monitor.cpp

---

## 순찰과 장애물

순찰은 구역 순서나 저장한 동선을 따라 돈다. 장애물 앞에서는 LiDAR 가 먼저 서고, 초음파 반사 정지가 마지막 방어선이다. 길이 막히면 가벼운 경고 `path_blocked` 를 내고, 이 경고는 L3 를 올리지 않는다.

런타임에 `--lidar-device <id>` 를 주면 LiDAR 측위와 동선 추종(`nav.relaxed_follow`, 기본 켬)으로 돈다. 이 인자가 없으면 LiDAR 길 찾기 없이 걷고, 초음파 반사 정지 뒤의 후진 선회 회피만 쓴다.

```mermaid
flowchart TD
  P["PATROL 이동 틱 · 10Hz"] --> E{"LiDAR 전방 ±20° 안 100mm 미만?"}
  E -->|예| ES["ESTOP · 래치"]
  E -->|아니요| F{"진행 방향 0.25m 안에 장애물?"}
  F -->|아니요| W["동선 점 추종 계속"]
  F -->|예| ST["정지 뒤 제자리 회전 · 시연 기체는 걸으며 우회"]
  ST --> G{"목표까지 거리가 10초 동안 줄지 않았나? · 시연 기체"}
  G -->|아니요| W
  G -->|예| B["가벼운 경고 path_blocked 1회 · 앞이 열릴 때까지 대기"]
  B --> V["공장 모드: 막힘 확정 프레임에 VLM blocked_by_fallen 질문"]
  S["LiDAR 순찰 없이 초음파 7cm 반사 정지"] --> R["후진 좌선회 MOVE(-60,+20)"]
  R -->|최대 3회 뒤| RH["정지 · 사람 확인 대기"]
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| LiDAR 비상정지 | 전방 ±20° 안 최소 거리 100mm 미만이면 `ESTOP` | `lidar.estop_distance_mm` · `lidar.forward_fan_deg` | [현장 실측: 0.091m < 0.1m 에서 비상정지 판정](evidence/measurements/2026-10-06-field-patrol.md#3-사건과-전압-관측) |
| 정면 감속 · 정지 | 진행 방향 ±30° 안 0.36m 미만 감속, 0.25m 미만 정지 | `nav.local_slow_m` · `nav.local_stop_m` · `nav.local_fan_deg` | [ADR-47](DECISIONS.md#adr-47) |
| 막힘 대기 | 기본 꺼짐. mechdog-02 는 켬, 10000ms 동안 진척이 없으면 `path_blocked` 1회 뒤 대기 | `nav.relaxed_stuck_hold` · `nav.relaxed_stuck_ms` | [ADR-47](DECISIONS.md#adr-47) |
| 막힘 원인 판독 대기 | 답 또는 1500ms 까지 `path_blocked` 기록을 미룬다 (재계획은 기다리지 않음) | `vision.vlm.path_cause_wait_ms` | [ADR-45](DECISIONS.md#adr-45) |
| 온보드 회피 | 후진 좌선회 `MOVE(-60,+20)`, 3회 뒤 정지 | `fsm.avoid_attempts` · `gait.step_length_mm` · `gait.turn_angle_deg` | [ADR-29](DECISIONS.md#adr-29) |
| 순찰 중 주기 스캔 | 기본 켬, 10초마다 3초 고개 들기. mechdog-02 는 끔 | `fsm.patrol_scan_enabled` · `fsm.patrol_scan_interval_s` · `fsm.scan_duration_s` | — |

VLM 은 길을 정하지 않는다. 막힘 판정과 우회는 LiDAR 몫이고, VLM 은 막힘의 원인만 판정 근거에 덧붙인다([VLM 판독](#vlm-판독)).

- 코드: `host/behavior/relaxed_follow.py` 의 `RelaxedFollower.follow`, `host/behavior/patrol.py` 의 `PatrolController.guard_scan`, `host/behavior/actions.py` 의 `AvoidSequence`, `host/behavior/path_cause.py` 의 `PathCause.blocked`
- 시험: tests/test_relaxed_follow.py · tests/test_lidar_patrol.py · tests/test_actions.py · tests/test_path_cause.py

---

## 사람 확인·추종

한 프레임짜리 오검출로 멈추지 않도록 고정 시간 창 안의 검출 횟수로 사람을 확정한다. 확정하면 사람 앞 정지선까지 다가가 정면을 맞춘 뒤 고개를 든다.

```mermaid
flowchart TD
  P["PATROL 순찰"] --> G{"300ms 창 안에 person 검출 3회?"}
  G -->|아니요| P
  G -->|예| F["PERSON_FOUND · ALERT 정지"]
  F --> L{"마지막 검출 뒤 5초 지났나?"}
  L -->|예| TL["TARGET_LOST · PATROL 복귀"]
  L -->|아니요| S{"정지선 도달? 박스 높이 459px 또는 초음파 정지 거리"}
  S -->|아니요| A["TRACK 접근 · 편차 120px 초과면 제자리 회전"]
  A --> L
  S -->|예| C{"편차 40px 안, 또는 조준 8초 초과?"}
  C -->|아니요| R["제자리 회전 20° 또는 30°"]
  R --> L
  C -->|예| E["ALERT 1초 체류 뒤 고개 들기 · 경비 모드는 L1 시작"]
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 사람 확정 | 300ms 창 안 검출 3회 (연속이 아니어도 됨) | `vision.detect_window_ms` · `vision.detect_hits_required` | [ADR-25](DECISIONS.md#adr-25) |
| 대상 상실 | 마지막 실제 검출 뒤 5초 | `fsm.target_lost_timeout_s` | [ADR-26](DECISIONS.md#adr-26) |
| 정지선 | 박스 높이 310px × 1.48, 또는 초음파 40cm 이하 (mechdog-02 는 150cm) | `fsm.track_target_height_px` · `fsm.track_stop_ratio` · `fsm.track_stop_dist_cm` | [ADR-40](DECISIONS.md#adr-40) |
| 조향 | 데드존 40px, 편차 120px 이하는 20°, 초과는 30° 제자리 회전 | `fsm.track_deadzone_px` · `fsm.track_turn_split_px` · `fsm.track_turn_small_deg` · `fsm.track_turn_large_deg` | [ADR-40](DECISIONS.md#adr-40) |
| 조준 상한 · 고개 들기 | 정지선 도달 뒤 8000ms, ALERT 1000ms 체류 | `fsm.track_aim_timeout_ms` · `posture.alert_hold_ms` | [ADR-40](DECISIONS.md#adr-40) · [경비 대응 실기](../field_tests/results/20260923_patrol-engage/summary.md) |
| 추적 ID | IoU 0.3 이상이면 같은 ID, 1000ms 안 보이면 버림, 최대 5명 | `vision.tracker.iou_match_threshold` · `vision.tracker.track_lost_ms` · `vision.max_tracked_persons` | [ADR-27](DECISIONS.md#adr-27) |

공장 모드는 사람을 확정하면 `ALERT` 로 멈추고 보호구를 판정하며, 추종·고개 들기·L1 은 없다. 쓰러짐 의심 중에는 공장 모드도 같은 추종으로 접근하고, 정지 거리는 `fsm.fall_track_stop_dist_cm` 을 쓴다([쓰러짐 확정](#쓰러짐-확정)).

- 코드: `host/vision/person.py` 의 `PersonGate.observe`, `host/behavior/track_controller.py` 의 `TrackController.track`, `host/vision/tracker.py` 의 `PersonTracker`
- 시험: tests/test_person_gate.py · tests/test_track_controller.py · tests/test_tracker.py

---

## 경비 인증과 대응 단계

### 경비 인증

경비 모드에서 로봇 앞에 머무는 사람이 출입 권한이 있는지 암구호와 사원증으로 확인한다. 암구호가 먼저이고, 그 뒤에 새로 제시한 사원증 ArUco 마커가 등록된 것이어야 통과한다.

```mermaid
flowchart TD
  A["미인증 L1 10초 · L2 주황 눈 · 인증 창 30초"] --> V{"창이 열린 뒤 시작된 암구호 판정은?"}
  V -->|발화 중 pending| PD["창 10초 연장 · 창마다 1회"]
  PD --> V
  V -->|불일치| C{"불일치 2회째인가?"}
  C -->|아니요| V
  C -->|예| FAIL["L3 경보 · 빨강 2Hz 점멸"]
  V -->|시간 초과| FAIL
  V -->|대상 5초 미검출| FAIL
  V -->|일치| OKV["사원증 대기 · 창 연장"]
  OKV --> B{"새로 제시한 마커가 등록 마커인가?"}
  B -->|예| OK["AUTH_OK · L0 파랑 · 6초 뒤 순찰"]
  B -->|미등록 2장 · 시간 초과| FAIL
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 인증 요구까지의 관찰 | 미인증 L1 10초 | `escalation.l1_to_l2_hold_s` | [ADR-40](DECISIONS.md#adr-40) |
| 인증 창 · 발화 중 연장 | 30초, 발화가 창 안에서 시작됐을 때 창마다 한 번 10초 | `auth.timeout_s` · `auth.verdict_grace_s` | [ADR-37](DECISIONS.md#adr-37) |
| 요구 수단 | 암구호와 사원증 둘 다 | `auth.require_both` | [ADR-31](DECISIONS.md#adr-31) · [ADR-38](DECISIONS.md#adr-38) |
| 시도 상한 | 암구호 불일치 2회, 서로 다른 미등록 마커 2장 (1초 안 3프레임 이상 읽힌 것만 셈) | `auth.max_attempts` · `auth.unknown_marker_min_frames` | [ADR-28](DECISIONS.md#adr-28) |
| 인증 유효 시간 · 범위 | 60초, 사람이 아니라 현장 단위 | `auth.session_valid_s` · `auth.bind_to_track_id` | [경비 인증 실기](../field_tests/results/20260922_guard-auth/summary.md) |

- 코드: `host/behavior/auth_judge.py` 의 `AuthJudge.judge`, `host/behavior/voice_auth.py` 의 `VoiceAuthWindow`, `host/behavior/auth.py` 의 `Authenticator`
- 시험: tests/test_auth_judge.py · tests/test_voice_auth.py · tests/test_auth.py

### 대응 단계

로봇의 대응 강도를 L0~L3 와 F 다섯 단계로 정한다. 올리기는 사건과 시간 조건이 하고, L3(경보)와 F(페일세이프)는 서로 다른 사람 확인으로만 내려간다.

```mermaid
stateDiagram-v2
  [*] --> L0
  L0 --> L1 : 사람 확정(경비) 또는 쓰러짐 의심(공장)
  L1 --> L0 : 5초 미검출
  L1 --> L2 : 경비 모드, 미인증 10초
  L2 --> L0 : 인증 성공
  L2 --> L3 : 5초 미검출 또는 인증 실패
  L0 --> L3 : 경보 사건
  L3 --> L0 : 관리자 경보 확인
  L3 --> F : 페일세이프 사건
  L0 --> F : 페일세이프 사건
  F --> L3 : 래치 해제, 깔린 경보 있음
  F --> L0 : 래치 해제, 경보 없음
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| L3 진입 사건 | `AUTH_FAILED` (경비) · `PERSON_DOWN` · `ZONE_CHANGED` (공장) | — | [ADR-26](DECISIONS.md#adr-26) · [ADR-42](DECISIONS.md#adr-42) |
| F 진입 사건 | `ONBOARD_FAILSAFE` · `LINK_LOST` · `ESTOP` | — | [ADR-26](DECISIONS.md#adr-26) |
| L3 해제 · F 해제 | L3 는 관리자 경보 확인만, F 는 로봇 래치 해제 보고 뒤 `RESET_CONFIRMED` 만 | — | [ADR-26](DECISIONS.md#adr-26) |
| F 중 경보 | F 를 유지하고 경보를 기억했다가 래치 해제 뒤 L3 로 돌아감 | — | [ADR-26](DECISIONS.md#adr-26) |
| 모드 전환 | `IDLE` · `MANUAL` 에서만 받고 L3 · F 는 그대로 둠 | `mission.mode` | [ADR-33](DECISIONS.md#adr-33) |
| 눈 LED | L0 파랑 · L1 노랑 · L2 주황 · L3 빨강 2Hz 점멸 · F 흰색 | `escalation.led` | [눈 LED 실기](../field_tests/results/20260919_4.7.3-eye-led-host/summary.md) |

경보 확인을 F 해제와 다른 문으로 둔 것은 비상정지를 눌렀다 풀어서 경보를 지우는 길을 막기 위해서다. 같은 이유로 모드 전환과 인증도 L3 를 내리지 않는다.

- 코드: `host/behavior/escalation.py` 의 `Escalation.note_event` · `Escalation.tick` · `Escalation.confirm_alarm`
- 시험: tests/test_escalation.py · tests/test_fsm_guards.py

---

## 공장 모드

공장 모드는 `--mode factory` 로 켜고, 보호구 판정기와 VLM 판독기가 없으면 켜지지 않는다([ADR-33](DECISIONS.md#adr-33)). 사람만으로는 L1 을 올리지 않고 L2 를 만들지 않는다. 기본 설정에서 경보(L3)는 쓰러짐 확정뿐이고, 보호구 위반·위험물·통로 막힘은 래치하지 않는 경고다.

### 보호구 판정

사람을 확정하면 멈춰 서서 안전모와 안전조끼 착용을 판정한다. 위반이면 경고를 내고, 경고는 확인 없이 풀려 순찰로 돌아간다.

```mermaid
flowchart TD
  A["사람 확정 · ALERT 정지"] --> FS{"쓰러짐 의심 중인가?"}
  FS -->|예| HOLD["판정 보류"]
  FS -->|아니요| H{"머리가 화각 안에 있나?"}
  H -->|아니요| P["고개 들기 · 앉기"]
  P -->|다시 판정| H
  P -->|2회 초과| U["판정 불가 · 순찰 복귀"]
  H -->|예| J{"1500ms 안 위반 3회?"}
  J -->|아니요 · 적합| OK["적합 · 순찰 복귀"]
  J -->|예| W["위반 경고 · 빨간 눈 5초 · 래치 아님"]
  W --> RC{"착용 재확인이 켜져 있나?"}
  RC -->|예 · 경고 최대 2회| J
  RC -->|아니요| OK
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 위반 확정 | 1500ms 창 안 위반 3회 | `vision.ppe.violation_window_ms` · `vision.ppe.violation_hits_required` | [ADR-25](DECISIONS.md#adr-25) |
| 판정 조건 | 사람 박스 상단이 프레임 경계에서 8px 넘게 떨어지고, 박스 중심 이동 20px 이하가 5프레임 | `vision.ppe.head_margin_px` · `vision.ppe.static_threshold_px` · `vision.ppe.static_frames` | [ADR-15](DECISIONS.md#adr-15) |
| 경고 유지 | 5000ms 뒤 확인 없이 L0 | `escalation.ppe_warning_hold_ms` | [ADR-42](DECISIONS.md#adr-42) |
| 구역별 요구 | 기본: 정책 없는 구역은 안전모·조끼 모두 필수. mechdog-02: C 만 둘 다 필수, 구역 불명이면 요구 없음 | `zones.policies` · `zones.unknown_policy` | [mechdog-02 설정](../config/devices/mechdog-02.yaml) |
| 착용 재확인 | 기본 꺼짐. mechdog-02 는 켬, 경고 최대 2회 | `escalation.ppe_recheck` · `escalation.ppe_recheck_max_warnings` | [mechdog-02 설정](../config/devices/mechdog-02.yaml) |
| 카메라 실측 합격 | 직립 4구간에서 적합 구간 위반 확정 0회, 판정 가능률 82.5%(4880/5913), 기준 C1~C3 통과 | — | [PPE 합격 실측](evidence/PPE_ACCEPTANCE.md) (mechdog-01 XIAO 15cm 장착, ppe-v5, 8499프레임) |

- 코드: `host/behavior/ppe_judge.py` 의 `PpeJudge.judge` · `PpeJudge.settle`, `host/vision/ppe_detector.py`
- 시험: tests/test_ppe_judge.py

### 쓰러짐 확정

쓰러진 작업자를 찾아 경보(L3)를 올린다. 웅크리거나 물건을 줍는 자세 하나로 경보가 뜨지 않도록 의심(L1)과 확정(L3)을 나누고, 확정은 YOLOX 누움 규칙과 VLM 이 같은 프레임에서 둘 다 «쓰러짐» 이라고 할 때뿐이다([ADR-47](DECISIONS.md#adr-47)).

```mermaid
flowchart TD
  A["공장 모드 순찰 · 구역 점검"] --> B{"YOLOX 누움 후보, 또는 VLM person_down 예?"}
  B -->|아니요 · 또는 쿨다운 20초 안| A
  B -->|예| S["FALL_SUSPECTED · L1 노랑 · 박스가 있으면 정지 거리까지 접근"]
  S --> R{"누움 후보가 정지 3초를 채운 프레임에 VLM person_down 예?"}
  R -->|예| PD["PERSON_DOWN · L3 · 쓰러짐 문장"]
  R -->|아니요 · 판독 실패 · 3초 초과| RV["fall_review_required 기록 · L3 아님"]
  R -->|아직 규칙 확정 전| T{"의심 20초가 지났나?"}
  RV --> T
  T -->|아니요| R
  T -->|예| Y{"의심 중 VLM 예 2회 이상 · 이번 의심에 교차검증 결과 없음?"}
  Y -->|예| RV2["마지막 예 프레임을 fall_review_required 로 기록 · 순찰 복귀"]
  Y -->|아니요| RES["FALL_RESOLVED · 순찰 복귀 · 쿨다운 20초"]
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 누움 후보 | 박스 가로÷세로 1.5 이상, 중심 이동 20px 이하 | `vision.fallen.aspect_ratio` · `vision.fallen.still_threshold_px` | [ADR-42](DECISIONS.md#adr-42) · [쓰러짐 규칙 실기](../field_tests/results/20260923_person-down/summary.md) |
| 확정 | 정지 3000ms 를 채운 프레임의 같은 JPEG 에 VLM `person_down` «예», 판독 상한 3000ms | `vision.fallen.confirm_ms` · `vision.vlm.budget_ms` | [ADR-47](DECISIONS.md#adr-47) · [현장 실측](evidence/measurements/2026-10-06-field-patrol.md#3-사건과-전압-관측) |
| 확인 필요 (반복 판독) | 의심 시간이 끝날 때까지 확정이 없고, 의심 중 «예» 가 2회 이상이며, 이번 의심에 교차검증 결과가 없을 때. 관제에는 «VLM 반복 판독 (규칙 확정 없음)» 으로 표시 | `fsm.fall_review_vlm_yes` · `fsm.fall_confirm_gap_ms` | [ADR-47](DECISIONS.md#adr-47) |
| 의심 중 접근 정지 거리 | 기본 40cm, mechdog-02 150cm | `fsm.fall_track_stop_dist_cm` | [ADR-40](DECISIONS.md#adr-40) · [ADR-47](DECISIONS.md#adr-47) |
| 의심 제한 · 쿨다운 · 대상 상실 | 20000ms · 20000ms · 5초 (상실로 끝나면 쿨다운 없음) | `fsm.fall_suspect_timeout_ms` · `fsm.fall_resuspect_cooldown_ms` · `fsm.target_lost_timeout_s` | [ADR-42](DECISIONS.md#adr-42) |
| 순찰 중 판독 주기 | 2000ms 마다 `person_down` 한 항목 | `vision.vlm.patrol_interval_ms` | [ADR-42](DECISIONS.md#adr-42) |

현장 실측에서 쓰러짐 장면 3건을 모두 VLM 이 «예» 로 확인했다. 정지 시험 장면은 박스 가로÷세로 3.6, 정지 3.03초, 판독 306ms 로 교차검증 확정됐고, 나머지 두 장면은 경보까지 이어졌다([현장 실측](evidence/measurements/2026-10-06-field-patrol.md#3-사건과-전압-관측)).

시연 기체는 쓰러짐 의심 접근을 150cm 에서 멈춘다. 40cm 까지 다가가면 누운 사람이 화면 밖으로 나가는 것을 리허설에서 확인했기 때문이며, 이것은 거리 판정에 초음파를 쓰지 않는다는 [ADR-15](DECISIONS.md#adr-15) 의 예외다([ADR-40](DECISIONS.md#adr-40) · [ADR-47](DECISIONS.md#adr-47)).

카메라 쪽으로 세로로 누운 사람은 박스가 가로로 넓어지지 않아 누움 규칙이 서지 않는다. «확인 필요» 기록은 그런 자세를 L3 없이 관제에 올리기 위한 것이고, 교차검증 불일치·판독 실패·시간 초과도 같은 `fall_review_required` 사건으로 남는다.

- 코드: `host/behavior/fall_monitor.py` 의 `FallMonitor.suspect` · `FallMonitor.watch` · `FallMonitor._cross_result` · `FallMonitor._review_repeated_yes`, `host/vision/person.py` 의 `FallenGate.observe`
- 시험: tests/test_fall_monitor.py · tests/test_fallen_gate.py · tests/test_ppe_test_mode.py · tests/test_runtime.py

### VLM 판독

카메라 한 장을 로컬 VLM(`Qwen2-VL-2B-Instruct`)에 예·아니요로 답하는 닫힌 질문으로 묻는다. 판독은 제어 루프 밖 스레드에서 돌고, 모델이 없거나 늦어도 주행을 막지 않는다. 판독은 관찰만 돌려주고, 경보 여부는 운용 규칙이 정한다.

```mermaid
flowchart LR
  W["VlmWorker · 동시 1건 · 예산 3000ms"] --> Q1["쓰러짐 교차 확인 person_down"]
  W --> Q2["LiDAR 막힘 확정 프레임 blocked_by_fallen"]
  W --> Q3["위험구역 방문 hazard_item"]
  W --> Q4["구역 방문 fallen_object · blocked_path"]
  Q1 --> R1["규칙 확정 프레임에서 예 → PERSON_DOWN L3"]
  Q2 --> R2["답을 path_blocked 판정 근거 fallen 에 기록"]
  Q3 --> R3["같은 방문 다른 프레임 예 2회 → hazard_notice"]
  Q4 --> R4{"change_detect.vlm_hazards 가 켜져 있나?"}
  R4 -->|아니요 · 기본| LOG["판독 기록만 남김"]
  R4 -->|예| R5["같은 방문 예 2회 → 확정"]
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 모델 · 판독 예산 | `Qwen/Qwen2-VL-2B-Instruct`, 답 32토큰, 한 번에 3000ms 를 넘기면 남은 질문을 버림 | `vision.vlm.model_id` · `vision.vlm.max_new_tokens` · `vision.vlm.budget_ms` | [ADR-35](DECISIONS.md#adr-35) |
| 막힘 원인 판독 | 공장 모드에서만, 답 대기 1500ms, 최신 프레임이 1000ms 넘게 묵었으면 묻지 않음 | `vision.vlm.path_cause_wait_ms` · `vision.vlm.path_cause_max_frame_age_ms` | [ADR-45](DECISIONS.md#adr-45) |
| 막힘 원인 방송 문장 | 꺼짐. 켜면 «예» 일 때만 «무너진 물건» 을 말하고, 꺼도 답은 판정 근거에 남음 | `change_detect.vlm_path_cause` | [ADR-45](DECISIONS.md#adr-45) |
| 위험물 VLM 경로 | 켬. 위험구역 방문에서만 묻고, 같은 방문 서로 다른 프레임 «예» 2회면 가벼운 경고 | `change_detect.vlm_hazard_items` · `zones.hazard_ids` | [ADR-43](DECISIONS.md#adr-43) · [ADR-44](DECISIONS.md#adr-44) |
| 위험물 검출기 경로 | 위험구역에서 방향을 맞춘 뒤 1500ms 안 3회 검출이면 가벼운 경고. mechdog-02 는 4000ms 창, 긴 변 22px 미만 박스 무시 | `vision.hazard.confirm_window_ms` · `vision.hazard.hits_required` · `vision.hazard.min_box_side_px` | [ADR-43](DECISIONS.md#adr-43) |
| 구역 방문 판독 확정 | 꺼짐 (`blocked_path` 카메라 벤치 적중 1/3, 오경보 3/6) | `change_detect.vlm_hazards` | [ADR-44](DECISIONS.md#adr-44) · [VLM 카메라 벤치](../field_tests/results/20260928_4.8.0-vlm-bench/summary.md) |

답은 첫 단어로 읽는다. yes·yeah·yep 은 «예», no·nope·none 은 «아니요», 그 밖은 «모름» 이며 «모름» 을 «아니요» 로 접지 않는다. 카메라 벤치에서 `blocked_path` 판독 한 번의 지연은 p50 203ms, p95 219ms 였다([VLM 카메라 벤치](../field_tests/results/20260928_4.8.0-vlm-bench/summary.md)).

- 코드: `host/vision/vlm_worker.py` 의 `VlmWorker.submit`, `host/vision/vlm_reader.py` 의 `VlmReader.read`, `host/behavior/zone_inspector.py` 의 `ZoneInspector`, `host/behavior/path_cause.py` 의 `PathCause`, `host/vision/hazard_detector.py` 의 `HazardDetector`
- 시험: tests/test_vlm_worker.py · tests/test_vlm_reader.py · tests/test_zone_inspector.py · tests/test_path_cause.py · tests/test_hazard_detector.py

---

## 영상 스트림과 추론 워커

카메라(XIAO ESP32S3)의 MJPEG 스트림을 받아 검출 결과를 만들되, 제어 루프가 수신·추론을 기다리지 않게 한다. 추론이 밀리면 오래된 프레임을 버리고 가장 새 프레임만 본다. 비전이 끊겨도 로봇은 페일세이프로 가지 않고, 사람 인지만 끈 채(`degraded`) 순찰을 잇는다.

```mermaid
flowchart TD
  C["XIAO MJPEG 스트림"] --> R["수신 스레드 · 큐 깊이 2 · 가득 차면 오래된 것 버림"]
  R --> ST{"프레임 없이 2000ms, 또는 소켓 오류?"}
  ST -->|예| BO["재연결 · 1·2·4·8·16·30초 대기"]
  BO --> C
  ST -->|아니요| I["추론 스레드 · 25fps · 가장 새 프레임 하나"]
  I --> D["검출 → 사람 게이트 → 추적 → 쓰러짐 → 사원증 → 보호구"]
  D --> SL["결과 슬롯 교체"]
  SL --> T["운용 루프 10Hz · 슬롯을 막지 않고 읽음"]
  T --> H{"마지막 결과가 2000ms 이내인가?"}
  H -->|아니요| DG["degraded · 사람 인지 끔 · 순찰 계속"]
  H -->|예| U["처음 보는 frame_seq 만 처리"]
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 스트림 멈춤 · 비전 단절 | 프레임 또는 결과 없이 2000ms | `vision.stall_timeout_ms` | [카메라 링크 안정성 실측](evidence/measurements/2026-09-14-camera-link-stability.md) |
| 재연결 대기 | 1, 2, 4, 8, 16, 30초, 프레임을 하나 받아야 처음으로 돌아감 | `vision.reconnect_backoff_s` | — |
| 추론 주기 | 25fps (40ms 간격) | `vision.inference_fps` | [ADR-23](DECISIONS.md#adr-23) |
| 카메라 전송 상한 | 25fps | `vision.stream_fps_limit` | [카메라 프레임 실측](evidence/measurements/2026-09-14-camera-frame.md) |
| 프레임 큐 | 깊이 2, 가득 차면 가장 오래된 것 버림 | `FrameQueue.capacity` (코드 상수) | — |

카메라 링크 실측에서는 단일 세션 약 90분 동안 재연결 0건, 약 17fps 를 유지했다([카메라 링크 안정성 실측](evidence/measurements/2026-09-14-camera-link-stability.md)). 연결할 때마다 해상도·프레임률 프로파일과 장착 방향을 카메라에 다시 보낸다.

- 코드: `host/vision/stream_client.py` 의 `StreamReader.frames` · `FrameQueue`, `host/vision/worker.py` 의 `VisionWorker._infer_loop` · `VisionWorker.stalled`, `host/runtime.py` 의 `Runtime._poll_vision`
- 시험: tests/test_stream_client.py · tests/test_vision_worker.py

---

## 관제 화면

Host PC 런타임이 로봇 상태, 판정 영상, 사건을 웹 관제 화면으로 보낸다. 관제 화면은 비상정지·수동 조작·순찰 시작과 정지·경보 확인을 받고, 지난 사건을 검토한다.

```powershell
# 로봇 운용 런타임 + 관제 서버 (http://127.0.0.1:8000/)
python -m host.runtime --device mechdog-02 --mode factory --dashboard-port 8000
# LiDAR 순찰까지 함께 돌릴 때
python -m host.runtime --device mechdog-02 --mode factory --lidar-device lidar-<중계 보드 MAC 12자리> --dashboard-port 8000
# 로봇 없이 구역·동선만 편집 (http://127.0.0.1:8003/glass-preview/?view=zones)
python -m host.dashboard.preview --device mechdog-02 --port 8003
```

```mermaid
flowchart TD
  RT["host.runtime --dashboard-port 8000"] --> SV["관제 서버 127.0.0.1:8000"]
  SV --> TL["/ws/telemetry · 10Hz 상태"]
  SV --> VS["/ws/vision · 판정 JPEG + 박스"]
  SV --> EV["/ws/events · 사건 + 스냅샷"]
  TL --> UI["관제 화면"]
  VS --> UI
  EV --> UI
  UI --> CMD{"/api/command/* 중 무엇인가?"}
  CMD -->|estop| ES["틱을 기다리지 않고 즉시 송신 · 어떤 상태에서도"]
  CMD -->|reset| RS["확인 창 뒤 RESET_SAFE · 로봇 래치 보고로만 해제"]
  CMD -->|alarm| ALARM["L3 경보 해제 · F 는 풀지 않음"]
  UI --> HI["사건 이력 · 검토 저장"]
```

| 기준 | 값 | 설정 키 | 근거 |
| :--- | :--- | :--- | :--- |
| 접속 범위 | `127.0.0.1` 바인딩, 같은 포트의 로컬 출처만 받음 | `--dashboard-port` | — |
| 명령 경로 | HTTP `/api/command/*` 만 받고 WebSocket 으로 들어온 명령은 거부 | — | — |
| 경보 해제와 래치 해제 | `alarm` 은 L3 만, `reset` 은 F 해제 요청만 한다 (서로 다른 문) | — | [ADR-26](DECISIONS.md#adr-26) |
| 모드 전환 | 경비 · 공장 두 버튼, `IDLE` · `MANUAL` 에서만 받고 L3 · F 는 유지 | `mission.mode` | [ADR-33](DECISIONS.md#adr-33) |
| 영상 표시 | 판정에 쓴 JPEG 와 그 프레임의 박스를 한 메시지로 보냄, 새 결과가 2초 없으면 «영상 멈춤» | — | [ADR-32](DECISIONS.md#adr-32) |
| 사건 이력 | 로컬 SQLite 색인, 비우면 이력 화면이 «이력 저장이 꺼져 있습니다» 를 띄움 | `logging.history_db` | [ADR-46](DECISIONS.md#adr-46) |

화면 구성은 다음과 같다.

- **통합 관제**: 카메라 창(검출 박스 포함), LiDAR 지도 위 로봇 위치와 구역, 하단 상태 칸(상태 · 대응 단계 · 배터리 · 전방 거리 · 수신률)을 보인다. 로봇 수신이 끊기면 «로봇 수신 끊김 · N s 전» 과 «지금 상태로 판단하지 마세요» 를 띄운다.
- **제어 · 장치**: 수동 조작과 조이스틱, 순찰 시작·정지, 서비스 모드, 안전 해제(`RESET_SAFE`)를 둔다. 안전 해제·서비스 모드·순찰 시작은 확인 창을 거치고, 초점은 «아니요» 에서 시작한다.
- **사건 이력**: 종류 · 대응 단계 · 장치 · 구역 · 검토 상태 · 기간으로 거르고, 사건을 고르면 판정 근거와 그때의 스냅샷을 보인다. 검토 상태와 처리 메모는 서버에 저장한다.
- **구역 · 동선**: 순찰 순서, 점검 지점, 방향, 구역별 보호구 필수 여부와 위험구역을 편집한다. 저장은 주행 명령이 아니며 다음 런타임 시작에 적용된다.

수동 조작은 실제 로봇을 움직인다. 화면은 런타임이 내보낸 주소(`http://127.0.0.1:8000/`)로 열어야 하며, 다른 포트나 파일로 연 화면의 명령은 출처 검사에서 모두 거절된다.

- 코드: `host/dashboard/server.py` 의 `TelemetryHub` · `VisionHub` · `EventHub` · `_command_routes`, `host/dashboard/commands.py` 의 `CommandService`, 화면 `host/dashboard/static/`
- 시험: tests/test_dashboard.py · tests/test_dashboard_history.py · tests/test_dashboard_routes.py

---

## 공장 모드 시연 한 바퀴

시연 한 바퀴는 정상 순찰, 위험구역의 화기 위험물, 쓰러진 사람, 보호구 미착용과 착용 재확인을 한 번에 보여 준다. 공장 모드 기본값은 A→B→C→D 고정 순서와 위험구역 C 이고, 시연 기체 mechdog-02 는 저장 동선 `demo_lap`(S0→A→B→C→D→S0)과 위험구역 A 를 쓴다([ADR-43](DECISIONS.md#adr-43) · [ADR-47](DECISIONS.md#adr-47)).

```mermaid
flowchart TD
  S0["S0 출발"] --> A["A 작업실 · 위험구역"]
  A --> HZ{"라이터 확정? 검출기 또는 VLM hazard_item"}
  HZ -->|예| HN["hazard_notice · «화기 위험물» 방송 · L3 아님"]
  HZ -->|아니요| B["B 거실 · 쓰러짐 장면"]
  HN --> B
  B --> FL{"규칙 확정 프레임에 VLM person_down 예?"}
  FL -->|예| L3["L3 · 그 자리 대기 · 관제 경보 확인 뒤 재개"]
  FL -->|아니요| C["C 주방 · 보호구 필수"]
  L3 --> C
  C --> PP{"안전모와 조끼를 모두 착용했나?"}
  PP -->|아니요| PW["미착용 경고 → 착용 재확인"]
  PP -->|예| D["D 침실 → S0"]
  PW --> D
```

| 항목 | 공장 모드 기본값 | 시연 기체 mechdog-02 | 설정 키 |
| :--- | :--- | :--- | :--- |
| 순서 | A→B→C→D 고정 | 저장 동선 `demo_lap` S0→A→B→C→D→S0 | `zones.ids` · `zones.random_after_first_cycle` · `maps/home_20261006_remap2/routes.json` |
| 위험구역 | C | A | `zones.hazard_ids` |
| 보호구 필수 구역 | 정책 없는 모든 구역 | C | `zones.policies` |
| 쓰러짐 L3 동안 | 강제 정지 없음 | 그 자리 정지, 관제 경보 확인 뒤 재개 | `fsm.hold_on_latched_alarm` |
| 순찰 중 주기 스캔 | 켬 | 끔 | `fsm.patrol_scan_enabled` |
| 경고 소리 | PC 방송 | 로봇 MP3 모듈의 미리 녹음한 트랙 | `broadcast.enabled` · `robot_sound.tracks` |

시연 기체 `mechdog-02` 는 현장에서 S0→A→B→C→D→S0 한 바퀴를 약 6분에 완주했고, 그동안 측위 일치율은 0.74~0.92, `LINK_LOST` 는 0회였다([현장 순찰 실측](evidence/measurements/2026-10-06-field-patrol.md#2-완주-기록)). 화기 위험물 장면은 라이터를 쓰며, 시연 기체의 검출기 모델은 미학습 실물 라이터 사진 두 장을 점수 0.87·0.88 로 검출했다([현장 순찰 실측](evidence/measurements/2026-10-06-field-patrol.md#4-위험물-검출과-합성-학습-후보)).

시연 영상(Release [`demo-final`](https://github.com/PJW-1/mechadog/releases/tag/demo-final), 3분 9초)에서 로봇은 A 작업실의 라이터를 검출해 «화기 위험물» 음성 경고를 낸다. C 주방에서는 미착용 경고 뒤 안전모·안전조끼 착용을 다시 확인하고, 그 사건의 판정 근거는 구역 C, 판정 적합, 사유 «착용 확인», 재확인 «예» 다.

- 코드: `host/runtime.py` 의 순찰 틱, `host/behavior/patrol.py` 의 `PatrolController`, `host/behavior/zone_inspector.py` 의 `ZoneInspector`, `host/report/situation.py`
- 시험: tests/test_route_runtime.py · tests/test_zone_route_integration.py · tests/test_runtime_lidar.py
