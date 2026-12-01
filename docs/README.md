# 문서 색인

처음 본다면 위에서부터 차례로 읽는다. 저장소 소개와 대표 수치는 [저장소 README](../README.md)에 있다.

| 순서 | 문서 | 내용 |
| :---: | :--- | :--- |
| 1 | [ARCHITECTURE.md](ARCHITECTURE.md) | 장치 구성, 3-Tier, 통신 링크, 호스트 프로세스, 상태 머신, 코드 지도, 사건 이력 DB |
| 2 | [FEATURES.md](FEATURES.md) | 기능마다 판단 흐름 그림, 기준 값과 설정 키, 코드 진입점, 시험 |
| 3 | [CASE_STUDIES.md](CASE_STUDIES.md) | 실측으로 원인을 찾아 고친 사례 |
| 4 | [DECISIONS.md](DECISIONS.md) | 설계 결정 기록(ADR), 채택하지 않은 대안과 그 근거 |
| 5 | [PROTOCOL.md](PROTOCOL.md) | 호스트·로봇·LiDAR 중계 노드·ROS2 컨테이너 사이의 메시지 규약 |
| — | [CONTRIBUTING.md](../CONTRIBUTING.md) | 브랜치, 하드웨어 규칙, 코드 규약, 로그 형식, 시험 구조, CI, 로컬 검증 |

## 실측 근거

문서의 수치는 아래 원문에서 왔다. 날짜별 실기 기록은 [field_tests/](../field_tests/README.md)에 있다.

| 폴더·문서 | 내용 |
| :--- | :--- |
| [evidence/measurements/](evidence/measurements/) | 카메라 화각·링크·지연, E2E 사슬, 제자리 회전, 현장 순찰, 쓰러짐 재측정 |
| [evidence/lidar/](evidence/lidar/) | LiDAR 입력 건전성, 측위 보정, 항법 가드, 현장 상태 |
| [evidence/PPE_ACCEPTANCE.md](evidence/PPE_ACCEPTANCE.md) | 보호구 모델의 로봇 카메라 합격 실측 |
| [evidence/ppe-data-card.md](evidence/ppe-data-card.md) | 배포 보호구 모델의 구조, 전처리, 클래스 규칙, 평가 근거 |
| [evidence/field_measure_catalog.json](evidence/field_measure_catalog.json) | 실기 측정 항목 목록(`tools/field/field_plan.py` 가 읽는다) |

## 코드 옆 안내

| 문서 | 내용 |
| :--- | :--- |
| [tools/README.md](../tools/README.md) | 가상 로봇, 실기 도구, 운용 도구 |
| [models/README.md](../models/README.md) | 모델 출처, 라이선스, 내려받기 |
| [firmware/](../firmware/) | 모션·카메라·LiDAR 중계 펌웨어 |

`internal/` 은 팀 내부 기획 문서(요구사항, 작업 목록, 실험 계획)이고, `img/` 는 README 그림이다.
