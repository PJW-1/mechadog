# 사례 연구

실기에서 드러난 문제 여섯 건을 «문제 → 원인 → 해결 → 결과» 순서로 정리한 문서다. 수치마다 원문(설계 결정, 측정 기록, 코드, 시험)으로 링크를 건다. 짧은 사례 네 건은 문서 끝에 한 줄씩 둔다.

| # | 사례 | 결과 수치 |
| :-- | :--- | :--- |
| 1 | [명령 타임아웃을 300ms 에서 600ms 로 옮긴 결정](#1-명령-타임아웃을-300ms-에서-600ms-로-옮긴-결정) | 래치 직전 명령 간격 382ms, 기준 600ms 로 상향 |
| 2 | [10fps 추론이 진짜 사람 검출을 놓친 문제](#2-10fps-추론이-진짜-사람-검출을-놓친-문제) | 진짜 검출 구간 인정 4/10 → 10/10 |
| 3 | [반향된 상태값이 Host 를 잠글 수 있던 문제](#3-반향된-상태값이-host-를-잠글-수-있던-문제) | 반향되지 않는 필드 2개로 판단, 회귀 시험 4건 |
| 5 | [공개 PPE 점수가 로봇 카메라에서 재현되지 않은 문제](#5-공개-ppe-점수가-로봇-카메라에서-재현되지-않은-문제) | 착용자 위반 확정 4회 → 0회 |
| 7 | [사람 추종의 좌우 비대칭](#7-사람-추종의-좌우-비대칭) | 오른쪽 수렴 49초 미도달 → 15초 |
| 8 | [VLM 두 장 비교를 한 장 판독으로 바꾼 결정](#8-vlm-두-장-비교를-한-장-판독으로-바꾼-결정) | 한 장 판독 0.20~0.22초 |

## 1. 명령 타임아웃을 300ms 에서 600ms 로 옮긴 결정

- **문제**: 로봇(`mechdog-01`)이 명령 워치독으로 `FAILSAFE` 래치를 반복했다. 같은 시각 Host 송신 간격의 최댓값(`cmd_gap_ms_max`)은 103ms 였다.
- **원인**: USB 시리얼 로그에서 연속 명령 `seq` 89880 과 89881 의 도착 간격이 382ms 였고, 첫 명령 뒤 298ms 에 워치독이 걸렸다. `seq` 가 끊기지 않았으므로 원인은 유실이 아니라 2.4GHz 무선 구간의 지연이다. 로봇이 정지한 상태에서 잰 ping 은 40회 평균 12ms, 최대 292ms 였다([ADR-39](DECISIONS.md#adr-39)).

| 해결 | 위치 |
| :--- | :--- |
| 펌웨어 워치독 상수를 600ms 로 올린다 | [`mechdog_motion.ino`](../firmware/mechdog_motion/mechdog_motion.ino) `kCommandTimeoutMs` |
| 설정 `safety.cmd_timeout_ms` 를 600 으로 올린다 | [`config.yaml`](../config/config.yaml) |
| 로더가 600 초과, 링크 두절(3000ms) 이상, 송신 주기 이하 값을 기동 전에 거부한다 | [`config.py`](../host/common/config.py) `validate_base_config` |
| 초당 요약에 `cmd_gap_ms` 와 `cmd_gap_over_timeout` 을 싣는다 | [`runtime.py`](../host/runtime.py) |

- **결과**: 600ms 펌웨어를 올린 `mechdog-01` 로 경비 대응 시험 다섯 판을 진행했다([실기 기록](../field_tests/results/20260923_patrol-engage/summary.md)). 송신이 멈추면 로봇은 마지막 보행 명령으로 최대 0.6초, 약 12cm 를 더 걷는다([ADR-39](DECISIONS.md#adr-39)).

## 2. 10fps 추론이 진짜 사람 검출을 놓친 문제

- **문제**: 카메라는 25fps 로 보내는데 Host 는 10fps 로 추론하고 «연속 3프레임» 이면 사람으로 확정했다. 수신 프레임의 60% 가 버려졌다(큐 드롭 185건/20초).
- **원인**: 실기 343프레임에서 사람 점수 0.5 이상 구간은 3프레임 이상 10개, 1프레임 단발 8개였다. 3\~6프레임(120\~240ms)의 짧은 구간이 프레임 건너뛰기로 사라졌다([ADR-25](DECISIONS.md#adr-25)).

| 추론률 | 진짜 구간 인정 | 단발 차단 | 추론 부하 |
| ---: | ---: | ---: | ---: |
| 10fps | 4 / 10 | 2 / 8 | 8.2% |
| 25fps | 10 / 10 | 8 / 8 | 20.5% |

- **해결**: `vision.inference_fps` 를 25 로 올리고, 확정 조건을 «`detect_window_ms` 300ms 안에 `detect_hits_required` 3회» 로 바꿨다([`PersonGate.observe`](../host/vision/person.py)). 창 안에 3회가 들어갈 수 없는 설정은 로더가 `ConfigError` 로 거부한다([`validate_base_config`](../host/common/config.py)).
- **결과**: 같은 343프레임이 확정 구간 4개로 정리되었고, 20초 실제 스트림 운용에서 `PATROL↔ALERT` 전이 6회와 틱 간격 최댓값 101ms 를 기록했다([ADR-25](DECISIONS.md#adr-25)). 시험 `test_real_walkthrough_true_runs_are_all_confirmed` 가 이 구간 길이를 고정한다([`test_person_gate.py`](../tests/test_person_gate.py)).

## 3. 반향된 상태값이 Host 를 잠글 수 있던 문제

- **문제**: Host 는 텔레메트리 `state` 로 페일세이프 해제와 회피 종료를 판단하려 했다. 목업 상대 실행에서 회피 시퀀스가 3회를 다 돌고도 `AVOID` 를 빠져나오지 못했다.
- **원인**: 펌웨어는 래치와 반사 정지가 없으면 Host 가 `STATE` 로 보낸 값을 그대로 되돌려 보낸다([`mechdog_motion.ino`](../firmware/mechdog_motion/mechdog_motion.ino)). Host 가 `FAILSAFE`·`AVOID` 를 알리면 그 값이 계속 돌아와서, 로봇의 판정인지 반향인지 가를 수 없다([ADR-21](DECISIONS.md#adr-21), [ADR-22](DECISIONS.md#adr-22)).
- **해결**: 판단에는 반향되지 않는 두 필드만 쓴다. 해제 가드는 `safety_latched` 만 보고([`fsm.py`](../host/behavior/fsm.py) `_robot_latched`), 회피 종료는 `flags.obstacle` 이 참에서 거짓으로 바뀔 때 `AVOID_CLEARED` 를 만든다([`receiver.py`](../host/telemetry/receiver.py)).

| 시험 | 확인하는 것 |
| :--- | :--- |
| `test_echoed_failsafe_state_does_not_lock_the_host` | `state="FAILSAFE"` 와 `safety_latched=false` 가 함께 오면 해제된다 |
| `test_host_cannot_leave_failsafe_while_the_robot_reports_it` | 로봇 래치가 남아 있으면 해제를 거부한다 |
| `test_reset_waits_for_the_robot_latch_report` | 런타임이 래치 해제 보고를 기다린 뒤 `IDLE` 로 간다 |
| `test_obstacle_flag_release_clears_avoid` | `state` 가 `AVOID` 로 와도 `obstacle` 이 풀리면 회피가 끝난다 |

- **결과**: 위 시험 4건이 [`test_fsm_guards.py`](../tests/test_fsm_guards.py), [`test_runtime.py`](../tests/test_runtime.py), [`test_telemetry_receiver.py`](../tests/test_telemetry_receiver.py) 에서 이 구조를 고정한다.

## 5. 공개 PPE 점수가 로봇 카메라에서 재현되지 않은 문제

- **문제**: Mendeley 공개 test AP50 96.0 이던 후보 v23b 가 바닥에서 15cm 높이의 로봇 카메라(XIAO)에서 안전모와 조끼를 모두 착용한 사람에게 위반 확정 4회(4방향 각 1회)를 냈다([PPE 검수](evidence/PPE_ACCEPTANCE.md)).
- **원인**: 공개 사진은 대부분 사람 눈높이나 CCTV 높이에서 찍혔다. 웹캠 시험에서 확인불가는 카메라 100cm 에서 구간당 3\~7건, 30cm 에서 21\~25건으로 늘었다([웹캠 시험](../field_tests/results/20260919_ppe-pc-test/summary.md)).
- **해결**: 채택 기준을 공개 점수에서 XIAO 실측과 측정 전에 고정한 합격 기준으로 옮겼다. ppe-v5 는 하단 각도 촬영 279프레임을 더해 미세조정했다([PPE 데이터 카드](evidence/ppe-data-card.md)).

| 지표 | v4 | v5 |
| :--- | ---: | ---: |
| 공개 test AP50 | 0.853 | 0.818 |
| 하단 각도 착용자 58명 중 오경보 | 2 | 0 |
| 같은 XIAO 프레임(후면 위반 2구간) 확인불가 | 187 | 113 |

- **결과**: v5 는 XIAO 직립 4구간 실측에서 착용자 위반 확정 0회, 판정 가능률 82.5%(4880/5913)를 냈다([XIAO 실측](../field_tests/results/20261006_ppe-xiao/summary.md), [v4 대 v5](../field_tests/results/20261006_ppe-xiao-rear/v4-vs-v5.md)).

## 7. 사람 추종의 좌우 비대칭

- **문제**: 사람 추종(`TRACK`) 첫 실기에서 왼쪽은 약 12초에 데드존(40px)에 들어갔지만 오른쪽은 49초 동안 한 번도 들어가지 못했다([첫 실기](../field_tests/results/20260918_3.5.4-track/summary.md)).
- **원인**: 두 점 측정으로 세운 «우선회 데드밴드 3.3°» 모델이 틀렸다. IMU 로 잰 회전율 곡선은 0 을 연속으로 지나고, 영점은 −5° 에서 −0.19 ± 0.66 °/s 였다. 로봇은 직진 시 왼쪽으로 +1.87 °/s 휘었고, 오른쪽은 이 드리프트를 먼저 갚느라 회전이 모자랐다([회전율 곡선](evidence/measurements/2026-09-18-turn-rate-curve.md)).

| 조향 각도 | +28 | +12 | 0 | −12 | −28 |
| :--- | ---: | ---: | ---: | ---: | ---: |
| 순 회전(°/s) | +9.41 | +5.67 | +1.87 | −2.27 | −7.90 |

- **해결**: `straight_bias_deg` 를 드리프트를 거스르는 쪽(우선회)에만 더한다([`LockOnTracker`](../host/behavior/tracker.py)). `mechdog-01` 의 값은 실측 영점 −5.0° 이고, `mechdog-02` 는 편향이 반대라 비워 둔다([`mechdog-01.yaml`](../config/devices/mechdog-01.yaml), [`mechdog-02.yaml`](../config/devices/mechdog-02.yaml)).
- **결과**: 방향별 보정(보정값 −8.0°) 재검증에서 왼쪽 13초, 오른쪽 15초에 데드존에 들어가 수렴 시간 비 1.15배로 기준 2.0 이하를 통과했다([재검증](../field_tests/results/20260918_3.5.4-recheck/summary.md), [ADR-40](DECISIONS.md#adr-40)).

## 8. VLM 두 장 비교를 한 장 판독으로 바꾼 결정

- **문제**: 구역의 기준 사진과 현재 사진을 로컬 VLM(`Qwen2-VL-2B-Instruct` bf16)에 함께 넣어 변화를 묻는 설계였다.
- **원인**: 같은 파일 두 장을 넣고 «두 이미지가 같은가» 를 물으면 `no` 라고 답했다. 장면이 통째로 다른 두 장에도 «변화가 있나» 에 `no` 라고 답했다. VRAM 은 4.12GB, 두 장 질문 지연은 0.34\~0.89초로 자원은 원인이 아니었다([두 장 비교 실측](../field_tests/results/20260920_4.8.0-vlm-compare/summary.md)).
- **해결**: VLM 은 한 장 판독만 한다([ADR-35](DECISIONS.md#adr-35), [`VlmReader`](../host/vision/vlm_reader.py)). 통로 막힘은 LiDAR 가 막힘을 확정한 프레임 한 장에 질문 하나만 묻는다([ADR-45](DECISIONS.md#adr-45)). 쓰러짐은 YOLOX 누움이 정지 3초를 채운 프레임에 VLM «예» 를 한 번 받으면 확정한다([ADR-47](DECISIONS.md#adr-47)).
- **결과**: 한 장 질문 지연은 PC 에서 0.20\~0.22초, XIAO 프레임 벤치에서 판독 한 번 202\~219ms 였다([XIAO 벤치](../field_tests/results/20260928_4.8.0-vlm-bench/summary.md)).

## 짧은 사례

- **4. I²C 음성 중계**: 로봇 I²C 브리지 `0x34` 를 직접 읽고 써서 명령 id 만 오간다는 것을 확인했고, 듣기는 XIAO 마이크, 말하기는 MP3 모듈(`0x7B`)로 나눴다([브리지 측정](evidence/measurements/2026-09-23-bridge-transparency.md), [ADR-38](DECISIONS.md#adr-38)).
- **6. 부분 라벨**: 공개 PPE 3,219장 중 544장에 머리 라벨이 없어 맨머리를 배경으로 학습시켰고, 머리·몸통 라벨이 빠진 사람을 학습에서 빼는 검사를 [`rf100_prepare.py`](../tools/ppe/rf100_prepare.py) 와 [`test_ppe_retrain_tools.py`](../tests/test_ppe_retrain_tools.py) 에 넣었다.
- **9. bbox 높이 정지선**: 15cm 카메라에서 기존 정지선 490px 이 VGA 높이 480px 을 넘었으므로, 정지선을 `track_target_height_px: 310` × `track_stop_ratio: 1.48` 로 화면 안에 두고 초음파 `track_stop_dist_cm: 40` 을 더했다([실측](../field_tests/results/20260920_3.5.7-3.5.8/summary.md), [ADR-15](DECISIONS.md#adr-15)).
- **10. 추론 환경 차이**: `onnxruntime` 과 `onnxruntime-directml` 을 함께 설치하면 DirectML 이 오류 없이 사라져 CPU 로 돌았고(61.9ms, 교체 후 8.2ms), EP 를 설치 목록과의 교집합으로 고르고 기록하는 [`select_providers`](../host/vision/providers.py) 를 두었다([ADR-24](DECISIONS.md#adr-24)).
