"""config.yaml 스키마 검증.

NFR-3① (파라미터화)의 최소 안전망이다. 코드가 참조하는 키가 설정에서
사라지면 런타임이 아니라 CI에서 잡히게 한다.
"""

from pathlib import Path

import pytest
import yaml

from host.common.config import ConfigError, load_base_config, load_config

CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "config.yaml"

# 코드가 의존하는 키 — 안전 임계값은 Tier 1 판정에 직결되므로 누락을 허용하지 않는다
REQUIRED_SECTIONS = (
    "network",
    "safety",
    "gait",
    "fsm",
    "vision",
    "localization",
    "escalation",
    "auth",
    "posture",
    "change_detect",
    "zones",
    "logging",
)

REQUIRED_SAFETY_KEYS = (
    "cmd_timeout_ms",
    "link_loss_failsafe_ms",
    "obstacle_stop_cm",
    "battery_warn_v",
    "battery_shutdown_v",
    "tip_angle_deg",
    "tip_duration_ms",
)


@pytest.fixture(scope="module")
def cfg() -> dict:
    assert CONFIG_PATH.exists(), f"설정 파일 없음: {CONFIG_PATH}"
    with CONFIG_PATH.open(encoding="utf-8") as f:
        loaded = yaml.safe_load(f)
    assert isinstance(loaded, dict), "config.yaml 최상위는 매핑이어야 한다"
    return loaded


def test_profile_is_valid(cfg: dict) -> None:
    assert cfg.get("profile") in {"dev", "prod"}


def test_base_loader_validates_current_config() -> None:
    assert load_base_config(CONFIG_PATH)["profile"] == "dev"


def test_device_is_required() -> None:
    with pytest.raises(ConfigError, match="--device"):
        load_config(None)


def test_missing_device_profile_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="설정 파일 없음"):
        load_config("missing", config_path=CONFIG_PATH, devices_dir=tmp_path)


def _write_device_profile(path: Path, *, device_id: str = "ref") -> None:
    example = CONFIG_PATH.parent / "devices" / "ref.yaml.example"
    profile = yaml.safe_load(example.read_text(encoding="utf-8"))
    profile["device_id"] = device_id
    path.write_text(yaml.safe_dump(profile, allow_unicode=True), encoding="utf-8")


def test_device_profile_is_deep_merged(tmp_path: Path) -> None:
    _write_device_profile(tmp_path / "ref.yaml")
    (tmp_path / "ref.local.yaml").write_text("network:\n  cmd_port: 6201\n", encoding="utf-8")

    loaded = load_config("ref", config_path=CONFIG_PATH, devices_dir=tmp_path)

    assert loaded["device_id"] == "ref"
    assert loaded["network"]["cmd_port"] == 6201
    assert loaded["network"]["telemetry_port"] == 5101
    assert loaded["safety"]["cmd_timeout_ms"] == 600


def test_device_id_mismatch_is_rejected(tmp_path: Path) -> None:
    _write_device_profile(tmp_path / "ref.yaml", device_id="another")
    with pytest.raises(ConfigError, match="device_id 불일치"):
        load_config("ref", config_path=CONFIG_PATH, devices_dir=tmp_path)


def test_invalid_servo_offsets_are_rejected(tmp_path: Path) -> None:
    _write_device_profile(tmp_path / "ref.yaml")
    (tmp_path / "ref.local.yaml").write_text("servo_offset: [0, 1]\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="9개"):
        load_config("ref", config_path=CONFIG_PATH, devices_dir=tmp_path)


def test_prod_rejects_placeholder_calibration(tmp_path: Path) -> None:
    _write_device_profile(tmp_path / "ref.yaml")
    base = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))
    base["profile"] = "prod"
    prod_path = tmp_path / "prod.yaml"
    prod_path.write_text(yaml.safe_dump(base, allow_unicode=True), encoding="utf-8")

    with pytest.raises(ConfigError, match="owner_id"):
        load_config("ref", config_path=prod_path, devices_dir=tmp_path)


@pytest.mark.parametrize("section", REQUIRED_SECTIONS)
def test_required_sections_exist(cfg: dict, section: str) -> None:
    assert section in cfg, f"필수 섹션 누락: {section}"


@pytest.mark.parametrize("key", REQUIRED_SAFETY_KEYS)
def test_required_safety_keys_exist(cfg: dict, key: str) -> None:
    assert key in cfg["safety"], f"안전 파라미터 누락: safety.{key}"


def test_battery_thresholds_ordered(cfg: dict) -> None:
    """저전압 셧다운은 경고보다 낮아야 한다 (NFR-2.3).

    2S 리튬 기준. 순서가 뒤바뀌면 셧다운이 먼저 걸려 로봇이 기동하지 못한다.
    """
    safety = cfg["safety"]
    assert safety["battery_shutdown_v"] < safety["battery_warn_v"]
    # 셀당 3.3V(=6.6V) 미만은 과방전 영역이므로 하한을 둔다
    assert safety["battery_shutdown_v"] >= 6.6


def test_command_timeout_shorter_than_link_loss(cfg: dict) -> None:
    """정지(FR-1.3)가 페일세이프(FR-1.5)보다 먼저 발동해야 한다."""
    safety = cfg["safety"]
    assert safety["cmd_timeout_ms"] < safety["link_loss_failsafe_ms"]


def test_command_timeout_within_reflex_budget(cfg: dict) -> None:
    """명령 타임아웃은 Tier 1 예산(FR-1.3 = 600ms) 이내여야 한다."""
    assert 0 < cfg["safety"]["cmd_timeout_ms"] <= 600


@pytest.mark.parametrize(
    "section,key",
    [
        ("fsm", "patrol_scan_interval_s"),
        ("fsm", "scan_duration_s"),
        ("fsm", "target_lost_timeout_s"),
        ("fsm", "avoid_attempts"),
        ("auth", "timeout_s"),
        ("auth", "verdict_grace_s"),
        ("escalation", "l1_to_l2_hold_s"),
    ],
)
def test_runtime_timer_keys_are_validated_before_startup(cfg: dict, section: str, key: str) -> None:
    """운용 중 KeyError가 아니라 설정 경로를 포함한 ConfigError로 끝낸다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    del broken[section][key]
    with pytest.raises(ConfigError, match=rf"{key} .*유한한 수"):
        validate_base_config(broken)


@pytest.mark.parametrize("value", ["false", 0, None])
def test_patrol_scan_switch_must_be_a_bool(cfg: dict, value: object) -> None:
    """따옴표로 쓴 `"false"` 는 참으로 읽혀 스캔이 켜진다 — bool 이 아니면 시작 전에 막는다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["fsm"]["patrol_scan_enabled"] = value
    with pytest.raises(ConfigError, match="patrol_scan_enabled"):
        validate_base_config(broken)


@pytest.mark.parametrize("value", [0, -1, 1.5, True, None])
def test_fall_review_threshold_must_be_a_positive_int(cfg: dict, value: object) -> None:
    """0 이하면 «예» 없는 의심마다 확인 필요가 남는다 — 양의 정수만 받는다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["fsm"]["fall_review_vlm_yes"] = value
    with pytest.raises(ConfigError, match="fall_review_vlm_yes"):
        validate_base_config(broken)


@pytest.mark.parametrize("key", ["track_stop_dist_cm", "fall_track_stop_dist_cm"])
@pytest.mark.parametrize("value", [0, -1, None])
def test_stop_distances_must_be_positive(cfg: dict, key: str, value: object) -> None:
    """정지선이 0 이하이거나 없으면 초음파가 추종을 세우지 못한다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["fsm"][key] = value
    with pytest.raises(ConfigError, match=key):
        validate_base_config(broken)


def test_mechdog_02_keeps_its_field_stop_distances_and_scan_switch() -> None:
    """시연 기체는 이동 중 주기 스캔을 끄고, 두 정지선을 모두 150cm 로 둔다 (리허설 값)."""
    fsm = load_config("mechdog-02")["fsm"]
    assert fsm["patrol_scan_enabled"] is False
    assert fsm["track_stop_dist_cm"] == 150
    assert fsm["fall_track_stop_dist_cm"] == 150


def test_gait_params_within_api_range(cfg: dict) -> None:
    """HW_MechDog API 허용 범위 (DR-1).

    move(step_length, angle) — step -100~100mm, angle -30~30deg.
    범위를 벗어난 값은 라이브러리가 어떻게 처리할지 보장되지 않는다.
    """
    gait = cfg["gait"]
    assert -100 <= gait["step_length_mm"] <= 100
    assert -30 <= gait["turn_angle_deg"] <= 30


def test_localization_track_is_known(cfg: dict) -> None:
    """측위 트랙은 docs/DECISIONS.md ADR-18 이 인정하는 값이어야 한다.

    `phone_vio`(Track B)는 **탈락했으므로 허용하지 않는다**.
    탈락한 선택지를 설정에 남겨 두면 근거를 모르는 사람이 다시 넣는다.
    """
    assert cfg["localization"]["track"] in {"none", "lidar", "aruco"}


def test_detection_requires_consecutive_frames(cfg: dict) -> None:
    """단발 오검출로 ALERT 로 튀지 않도록 2프레임 이상을 요구한다 (FR-3.2)."""
    assert cfg["vision"]["detect_hits_required"] >= 2


def test_tip_angle_separates_posture_from_fall(cfg: dict) -> None:
    """전도 임계는 의도된 자세와 실제 전도 사이에 있어야 한다 (DR-16).

    앉기 자세의 몸통 피치는 30~45°에 달한다. 임계를 그 아래로 두면
    앉을 때마다 페일세이프가 발동해 기능이 성립하지 않고, 결국 팀이
    전도 감지를 꺼버려 서보 보호가 완전히 사라진다.
    """
    tip = cfg["safety"]["tip_angle_deg"]
    assert tip >= 55, "의도된 자세(최대 45°)와 겹친다 — DR-16 위반"
    assert tip <= 80, "실제 전도(약 90°)를 놓칠 수 있다"


def test_two_stage_detector_declared(cfg: dict) -> None:
    """COCO 범용 + PPE 전용 2단 구조가 선언되어 있어야 한다 (DR-12)."""
    vision = cfg["vision"]
    assert "coco" in vision, "COCO 범용 검출기 설정 누락"
    assert "ppe" in vision, "PPE 전용 모델 설정 누락"


def test_ppe_violation_classes_are_subset(cfg: dict) -> None:
    """위반 클래스는 학습 클래스의 부분집합이어야 한다.

    오타나 클래스명 변경 시 위반 판정이 조용히 동작하지 않는 것을 막는다.
    """
    ppe = cfg["vision"]["ppe"]
    assert set(ppe["violation_classes"]) <= set(ppe["classes"])


def test_ppe_excludes_person_class(cfg: dict) -> None:
    """person 은 COCO 검출기가 담당한다. PPE 모델에서 중복 학습하지 않는다 (FR-9.1.1)."""
    assert "person" not in cfg["vision"]["ppe"]["classes"]


def test_providers_fallback_ends_with_cpu(cfg: dict) -> None:
    """EP 목록의 마지막은 CPU 여야 한다.

    GPU 를 못 쓰는 팀원 PC 나 CI 러너에서도 동작해야 한다 (DR-13).
    """
    providers = cfg["vision"]["providers"]
    assert providers[0] == "DmlExecutionProvider"
    assert providers[-1] == "CPUExecutionProvider"
    assert "CUDAExecutionProvider" not in providers


def test_inference_fps_not_above_stream_fps(cfg: dict) -> None:
    """추론률의 상한은 **실제 수신률**이다.

    ⚠️ 이 시험은 `target_fps` 와 비교하고 있었다. 그 값은 NFR-1.3 이 요구하는
    *하한*(≥15fps)이고 실제 수신률은 `stream_fps_limit`(25fps)이다. 하한을 상한으로
    쓰면 25fps 를 받는데도 추론률을 15 위로 못 올려, 지키려던 불변식과 무관한
    제약이 된다. 실제로 문서·코드가 "25fps 수신"을 적는 동안 이 시험만 15 를 봤다.
    """
    vision = cfg["vision"]
    assert 0 < vision["inference_fps"] <= vision["stream_fps_limit"]
    # 수신 상한이 요구 하한보다 낮으면 NFR-1.3 자체가 깨진다.
    assert vision["stream_fps_limit"] >= vision["target_fps"]


def test_inference_above_stream_limit_is_rejected(cfg: dict) -> None:
    """불변식은 시험이 아니라 **로더**가 지켜야 한다.

    개체 프로파일이 값을 덮어쓸 수 있으므로 커밋된 `config.yaml` 만 검사하면
    실제로 기동하는 설정은 검사되지 않는다.
    """
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["vision"]["inference_fps"] = broken["vision"]["stream_fps_limit"] + 1
    with pytest.raises(ConfigError, match="stream_fps_limit"):
        validate_base_config(broken)


def test_stream_limit_below_nfr_floor_is_rejected(cfg: dict) -> None:
    """수신 상한이 NFR-1.3 하한 미달이면 기동 전에 막는다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["vision"]["stream_fps_limit"] = broken["vision"]["target_fps"] - 1
    broken["vision"]["inference_fps"] = 1
    with pytest.raises(ConfigError, match="NFR-1.3"):
        validate_base_config(broken)


def test_escalation_led_covers_all_levels(cfg: dict) -> None:
    """L0~L3 과 페일세이프의 색상이 모두 정의되어 있어야 한다 (아키텍처 5.3).

    색상이 빠지면 그 단계에서 로봇 상태를 읽을 수 없다.
    """
    led = cfg["escalation"]["led"]
    for key in ("l0_patrol", "l1_observe", "l2_auth_request", "l3_alarm", "failsafe"):
        assert key in led, f"에스컬레이션 색상 누락: {key}"
        assert isinstance(led[key], str)


def test_auth_uses_scene_session(cfg: dict) -> None:
    assert cfg["auth"]["bind_to_track_id"] is False
    assert cfg["auth"]["require_both"] is True
    assert cfg["auth"]["resume_delay_ms"] > 0


def test_auth_timeouts_are_ordered(cfg: dict) -> None:
    """인증 유효시간이 시도 타임아웃보다 길어야 한다 (FR-10.2.4 / 10.3)."""
    auth = cfg["auth"]
    assert auth["session_valid_s"] > auth["timeout_s"]
    assert auth["max_attempts"] >= 1
    # 판정 유예는 **창을 늘리는 것**이지 창을 대신하는 것이 아니다 (ADR-37).
    # 유예가 창보다 길면 실질 마감이 두 배가 되어, 경보가 언제 오는지를
    # 설정에서 읽을 수 없게 된다.
    assert 0 < auth["verdict_grace_s"] < auth["timeout_s"]
    # 유예까지 다 쓴 최악의 경우에도 허가 세션이 먼저 끝나면 안 된다.
    assert auth["session_valid_s"] > auth["timeout_s"] + auth["verdict_grace_s"]


def test_posture_returns_before_move(cfg: dict) -> None:
    """상향 자세에서는 지면이 안 보이므로 이동 전 복귀해야 한다 (FR-9.2.3)."""
    assert cfg["posture"]["return_before_move"] is True


def test_posture_steps_are_known(cfg: dict) -> None:
    """자세 상승 단계는 정의된 수단만 사용한다 (FR-9.2.2).

    stand_two_legs 는 측위 센서 장착 시 전도 위험으로 제외한다.
    """
    steps = cfg["posture"]["escalation_steps"]
    assert steps, "자세 상승 단계가 비어 있다"
    assert set(steps) <= {"pitch_up", "sit", "back_off"}
    assert "stand_two_legs" not in steps


def test_zones_are_declared(cfg: dict) -> None:
    """순찰 구역 A~E 가 선언되어 있어야 한다 (FR-7.1)."""
    zones = cfg["zones"]
    assert len(zones["ids"]) >= 2
    assert zones["arrival_radius_mm"] > 0


def test_hazard_zones_must_be_patrol_zones(cfg: dict) -> None:
    """화기 위험구역은 순찰 구역의 부분집합이어야 한다 — 없는 구역은 판독이 돌지 않는다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    assert set(cfg["zones"]["hazard_ids"]) <= set(cfg["zones"]["ids"])
    broken = deepcopy(cfg)
    broken["zones"]["hazard_ids"] = ["C", "Z"]
    with pytest.raises(ConfigError, match=r"부분집합.*'Z'"):
        validate_base_config(broken)
    broken["zones"]["hazard_ids"] = "C"
    with pytest.raises(ConfigError, match="목록"):
        validate_base_config(broken)


@pytest.mark.parametrize("ids", ["missing", "A", []])
def test_patrol_zone_ids_must_be_a_non_empty_list(cfg: dict, ids: object) -> None:
    """`zones.ids` 가 없으면 구역 판독·지도 적재가 `KeyError` 로 기동 중에 죽는다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["zones"]["hazard_ids"] = []
    if ids == "missing":
        del broken["zones"]["ids"]
    else:
        broken["zones"]["ids"] = ids
    with pytest.raises(ConfigError, match="zones.ids"):
        validate_base_config(broken)


def test_reconnect_backoff_is_increasing(cfg: dict) -> None:
    """지수 백오프는 단조 증가해야 한다 (FR-5.3)."""
    backoff = cfg["vision"]["reconnect_backoff_s"]
    assert len(backoff) >= 2
    assert backoff == sorted(backoff)


# ── PPE 판정 조건 — 거리 기반 파라미터 재유입 방지 ──────────────

FORBIDDEN_PPE_KEYS = (
    "min_distance_m",  # DR-15 — 미터 거리를 구하지 않는다
    "max_distance_m",
    "require_pitch_up",  # FR-9.2.1 — 자세 상승은 판정 전제가 아니다
)


@pytest.mark.parametrize("key", FORBIDDEN_PPE_KEYS)
def test_ppe_has_no_distance_based_keys(cfg: dict, key: str) -> None:
    """PPE 판정에 거리 기반 파라미터를 두지 않는다 (DR-15).

    거리를 측정할 수단이 없다 — 깊이 모델과 초음파를 모두 배제했고, 초음파는
    정면 근거리만 본다. 구현할 수 없는 파라미터가 설정에 남아 있으면
    PRD 와 충돌하고, 구현자가 어느 쪽을 따를지 알 수 없다.

    `require_pitch_up` 도 금지한다. 자세 상승은 판정의 전제가 아니라
    bbox 클리핑 시의 대응 수단이며(FR-9.2.2), 단계는 posture 절이 정의한다.
    """
    assert key not in cfg["vision"]["ppe"], (
        f"vision.ppe.{key} 는 DR-15/FR-9.2.1 과 충돌한다. "
        "판정은 require_head_visible(bbox 클리핑)으로 한다"
    )


def test_ppe_uses_bbox_clipping_condition(cfg: dict) -> None:
    """판정 조건은 bbox 상단 클리핑 여부다 (FR-9.2.1)."""
    ppe = cfg["vision"]["ppe"]
    assert ppe.get("require_head_visible") is True, "require_head_visible 이 없거나 꺼져 있다"
    assert ppe.get("head_margin_px", 0) > 0, "head_margin_px 가 없거나 0 이다"


# ── 자세 상승 루프 방지 (FR-9.2.0 / FR-9.2.4) ──────────────────


def test_ppe_requires_static_target(cfg: dict) -> None:
    """자세 상승은 대상이 정지 상태일 때만 개시한다 (FR-9.2.0).

    이동하는 대상은 추종이 불가능하다 — MechDog Trot 약 10~30cm/s 대
    사람 보행 120~150cm/s 로 5~15배 차이이고, 제자리 회전도 전제하지 않는다(DR-11).
    게다가 상향 자세에서는 이동할 수 없으므로(FR-9.2.3) 대상이 움직이면
    `자세 상승 → 이탈 → 복귀 → 이동 → 재클리핑` 루프에 빠진다.
    """
    ppe = cfg["vision"]["ppe"]
    assert ppe.get("require_target_static") is True, "require_target_static 이 없거나 꺼져 있다"
    assert ppe.get("static_threshold_px", 0) > 0
    assert ppe.get("static_frames", 0) >= 2, "단발 프레임으로 정지를 판정하면 안 된다"


def test_posture_escalation_has_retry_limit(cfg: dict) -> None:
    """자세 상승 재시도에 상한이 있어야 한다 (FR-9.2.4).

    상한이 없으면 대상이 계속 움직일 때 로봇이 자세만 오르내리며 순찰로
    돌아가지 못한다. 관측자에게는 고장으로 보인다.
    """
    retries = cfg["vision"]["ppe"].get("max_posture_retries")
    assert retries is not None, "max_posture_retries 가 없다 — 루프 상한이 없다"
    assert 1 <= retries <= 5, f"재시도 {retries}회는 비현실적이다"


def test_posture_aborts_on_target_lost(cfg: dict) -> None:
    """자세 상승 중 대상이 이탈하면 즉시 중단해야 한다 (FR-9.2.4)."""
    assert cfg["posture"].get("abort_on_target_lost") is True


# ── 다중 대상 처리 (FR-3.8) ────────────────────────────────────


def test_multi_target_policy_is_max(cfg: dict) -> None:
    """미인증 인원이 있으면 에스컬레이션을 유지한다 (FR-3.8.1).

    인증 상태는 마커·암구호 이벤트로 결정되며 주 대상 여부와 무관하게
    대상별로 집계된다. 최댓값을 취하는 것이 안전측이다.
    """
    assert cfg["escalation"].get("multi_target_policy") == "max"


def test_primary_target_criterion_is_not_judgment_based(cfg: dict) -> None:
    """주 대상 선정 기준은 판정 결과가 아니어야 한다 (FR-3.8.2).

    판정 결과(에스컬레이션 단계)를 기준으로 쓰면 순환 논리가 된다 —
    단계는 판정으로 올라가고, 판정은 주 대상에게만 수행하므로 비주 대상의
    단계는 영원히 올라가지 않는다.

    bbox 높이는 판정과 무관하게 매 프레임 측정되므로 순환이 없다.
    """
    criterion = cfg["vision"].get("primary_target_criterion")
    assert criterion == "nearest", (
        f"주 대상 기준이 '{criterion}' 이다. 판정 결과 기반 기준은 순환 논리다 — "
        "'nearest'(bbox 최대)를 쓴다"
    )


def test_primary_target_has_hold_time(cfg: dict) -> None:
    """주 대상 전환에 히스테리시스가 있어야 한다 (FR-3.8.3)."""
    hold = cfg["vision"].get("primary_target_hold_ms")
    assert hold is not None, "primary_target_hold_ms 가 없다"
    assert hold >= 1000, f"{hold}ms 는 너무 짧다 — 자세 시퀀스가 완결되지 않는다"


def test_primary_target_sequence_lock(cfg: dict) -> None:
    """자세 상승·인증 시퀀스 진행 중에는 주 대상을 바꾸지 않는다 (FR-3.8.3).

    히스테리시스 시간이 지나도 전환하면 안 된다. 자세를 올리는 중에 주 대상이
    바뀌면 그 시퀀스 자체가 무의미해지므로, 시퀀스 락이 히스테리시스보다 강하다.
    """
    assert cfg["vision"].get("primary_target_seq_lock") is True


def test_tracked_persons_has_upper_bound(cfg: dict) -> None:
    """동시 추적 인원에 상한이 있어야 한다 (FR-3.8.5)."""
    n = cfg["vision"].get("max_tracked_persons")
    assert n is not None, "max_tracked_persons 가 없다"
    assert 2 <= n <= 20, f"상한 {n}명은 비현실적이다"


def test_committed_device_profiles_load_and_validate() -> None:
    """**커밋된 개체 프로파일은 실제로 로드돼야 한다.**

    지금까지 개체 프로파일 검증은 임시 디렉터리에 만든 가짜 파일로만 돌았다.
    그래서 저장소에 들어온 실제 프로파일이 스키마를 어겨도 아무도 몰랐다.
    실측값을 형상관리에 넣기 시작했으므로 여기서 함께 잠근다.
    """
    devices_dir = CONFIG_PATH.parent / "devices"
    profiles = sorted(p for p in devices_dir.glob("*.yaml") if not p.name.endswith(".local.yaml"))
    assert profiles, "커밋된 개체 프로파일이 없다 (`*.yaml.example` 은 대상이 아니다)"
    for path in profiles:
        loaded = load_config(path.stem, config_path=CONFIG_PATH, devices_dir=devices_dir)
        assert loaded["device_id"] == path.stem
        offsets = loaded["servo_offset"]
        # 아직 안 잰 기체는 `null` 이다 — 0 아홉 개로 때우지 않는다.
        assert offsets is None or len(offsets) == 9


def test_track_lost_buffer_must_survive_one_missed_inference(cfg: dict) -> None:
    """⚠️ 소실 버퍼가 추론 주기보다 짧으면 **한 번만 놓쳐도 ID 가 바뀐다.**

    실기 통과율이 52% 였으므로(ADR-25) 한 프레임 공백은 예외가 아니라 일상이다.
    ID 가 바뀌면 인증 세션도 만료되므로(FR-3.6.3) 이것은 편의가 아니라 정책이다.
    """
    from copy import deepcopy

    from host.common.config import validate_base_config

    period_ms = round(1000 / cfg["vision"]["inference_fps"])
    broken = deepcopy(cfg)
    broken["vision"]["tracker"]["track_lost_ms"] = period_ms - 1
    with pytest.raises(ConfigError, match="track_lost_ms"):
        validate_base_config(broken)

    ok = deepcopy(cfg)
    ok["vision"]["tracker"]["track_lost_ms"] = period_ms
    validate_base_config(ok)  # 경계는 통과한다


def test_full_overlap_only_matching_is_rejected(cfg: dict) -> None:
    """겹침 임계 1.0 은 **완전히 같은 박스만** 잇는다는 뜻이라 아무도 이어지지 않는다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["vision"]["tracker"]["iou_match_threshold"] = 1.0
    with pytest.raises(ConfigError, match="iou_match_threshold"):
        validate_base_config(broken)


def test_tracker_section_is_required(cfg: dict) -> None:
    """절이 없으면 기본값으로 때우지 않는다 — 설정이 정본이 아니게 된다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    del broken["vision"]["tracker"]
    with pytest.raises(ConfigError, match="vision.tracker"):
        validate_base_config(broken)


def test_profile_links_the_firmware_telemetry_name() -> None:
    """펌웨어 이름(`mechdog-<MAC>`)과 설정 이름을 **둘 다** 이 개체로 받는다."""
    from host.common.config import telemetry_ids, validate_device_config

    config = load_config("mechdog-01")
    ids = telemetry_ids(config, "mechdog-01")
    assert ids == {"mechdog-01", config["telemetry_device_id"]}
    assert telemetry_ids({}, "mechdog-02") == {"mechdog-02"}, "없으면 설정 이름만"

    broken = dict(config, telemetry_device_id="  ")
    with pytest.raises(ConfigError, match="telemetry_device_id"):
        validate_device_config(broken, "mechdog-01")


def test_blackbox_directory_is_required(cfg: dict) -> None:
    """기록 위치가 비어 있으면 첫 사건 때가 아니라 기동 시점에 실패해야 한다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["logging"]["blackbox_dir"] = "  "
    with pytest.raises(ConfigError, match="logging.blackbox_dir"):
        validate_base_config(broken)


def test_history_db_must_be_a_path_or_empty(cfg: dict) -> None:
    """이력 DB 는 끌 수 있다(빈 문자열·키 없음). 문자열이 아니면 기동 시점에 실패한다 (ADR-46)."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    assert cfg["logging"]["history_db"] == "history/mechdog.sqlite3"
    for value in ("", None):
        allowed = deepcopy(cfg)
        if value is None:
            del allowed["logging"]["history_db"]
        else:
            allowed["logging"]["history_db"] = value
        validate_base_config(allowed)
    broken = deepcopy(cfg)
    broken["logging"]["history_db"] = 1
    with pytest.raises(ConfigError, match="logging.history_db"):
        validate_base_config(broken)


def test_relative_paths_resolve_against_the_repo_not_the_cwd(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """⚠️ **저장소 밖에서 띄워도 같은 곳을 본다.** 절대 경로는 건드리지 않는다."""
    from host.common.config import ROOT, repo_path

    monkeypatch.chdir(tmp_path)
    assert repo_path("models/coco.onnx") == ROOT / "models" / "coco.onnx"
    assert repo_path(tmp_path / "logs") == tmp_path / "logs"


# ── 트롯 보행 자세 진폭 (WBS 2.2.3 ②) ────────────────────────────────


def _amplitude(**overrides: object) -> dict:
    """실제 `mechdog-02` 값에서 출발해 한 곳만 망가뜨린다."""
    from copy import deepcopy

    config = deepcopy(load_config("mechdog-02"))
    config["gait_calibration"]["posture_amplitude"].update(overrides)
    return config


def test_measured_posture_amplitude_is_loaded() -> None:
    """`FR-6.2.2` 판단이 이 값에 걸려 있다 — 읽히는지부터 본다."""
    amplitude = load_config("mechdog-02")["gait_calibration"]["posture_amplitude"]
    assert amplitude["source"] == "phone_imu", "온보드 IMU 가 아님을 값 옆에 남긴다"
    assert amplitude["roll_p95_deg"] > amplitude["pitch_p95_deg"], "트롯은 롤이 더 흔들린다"
    assert amplitude["cycles"] >= 30


def test_zero_amplitude_is_refused() -> None:
    """⚠️ **0 은 측정값이 아니라 안 걸었다는 뜻이다.**

    자리만 만들어 두면 누군가 0 을 채우고 *"쟀다"* 로 보인다 — WBS 가 이미
    적어 둔 함정이다. 통과시키면 *"흔들리지 않는다"* 로 잘못 읽는다.
    """
    from host.common.config import ConfigError, validate_device_config

    for name in ("stride_hz", "pitch_p95_deg", "pitch_max_deg", "roll_p95_deg", "roll_max_deg"):
        broken = _amplitude(**{name: 0})
        with pytest.raises(ConfigError, match=name):
            validate_device_config(broken, "mechdog-02")


def test_max_below_p95_is_refused() -> None:
    """최대가 p95 보다 작으면 둘을 바꿔 적은 것이다."""
    from host.common.config import ConfigError, validate_device_config

    broken = _amplitude(roll_max_deg=1.0)
    with pytest.raises(ConfigError, match="roll_max_deg"):
        validate_device_config(broken, "mechdog-02")


def test_unknown_amplitude_source_is_refused() -> None:
    """폰과 온보드 IMU 는 장착 위치·강성이 달라 값이 달라진다 — 섞으면 비교가 깨진다."""
    from host.common.config import ConfigError, validate_device_config

    for value in ("추정", "", None):
        broken = _amplitude(source=value)
        with pytest.raises(ConfigError, match="source"):
            validate_device_config(broken, "mechdog-02")


def test_too_few_cycles_is_refused() -> None:
    """사이클이 적으면 p95 가 통계가 아니다."""
    from host.common.config import ConfigError, validate_device_config

    broken = _amplitude(cycles=5)
    with pytest.raises(ConfigError, match="cycles"):
        validate_device_config(broken, "mechdog-02")


def test_missing_amplitude_still_passes() -> None:
    """⚠️ **없는 것과 0 인 것은 다르다.**

    2대 중 1대는 아직 재지 않았다. 없으면 `FR-6.2.2` 판단을 미루면 되지만
    0 이면 흔들리지 않는다고 잘못 읽는다 — 그래서 없는 쪽만 통과시킨다.
    """
    from copy import deepcopy

    from host.common.config import validate_device_config

    config = deepcopy(load_config("mechdog-02"))
    del config["gait_calibration"]["posture_amplitude"]
    validate_device_config(config, "mechdog-02")


def test_unit_profiles_are_not_copies_of_each_other() -> None:
    """⚠️ **한 기체의 값을 다른 기체에 복사하지 않는다** (CONTRIBUTING 2절).

    서보 오프셋 비대칭이 개체마다 다르고 그 차이가 곧 속도·선회율·직진 편향의
    차이로 나온다. 실제로 `mechdog-01` 은 직진이 **좌**로 휘고 `mechdog-02` 는
    **우**로 휜다 — `straight_bias_deg` 를 옮겨 적었으면 편향을 상쇄하는 대신
    **두 배로 키웠을** 자리다.

    이 시험이 잠그는 것은 *"값이 맞다"* 가 아니라 *"두 파일이 서로 다른 기체를
    가리킨다"* 는 것이다.
    """
    one = load_config("mechdog-01")
    two = load_config("mechdog-02")

    # 신원은 번호가 아니라 보드 MAC 이다.
    assert one["telemetry_device_id"] != two["telemetry_device_id"]

    # 아직 안 잰 값을 옆 기체에서 베껴 오지 않았는지 본다.
    # 2026-10-04: mechdog-02 서보 편차도 기체 NVS 에서 실측했다 — null 검사는 «01 과 다르다» 로.
    assert two["servo_offset"] is not None and two["servo_offset"] != one["servo_offset"], (
        "01 의 서보 편차를 옮겨 적으면 안 된다"
    )
    # 2026-09-22: mechdog-02 도 실측했다 — null 검사는 *"01 과 다르다"* 검사로
    # 바뀐다. 같은 값이면 개체 실측이 아니라 복사다.
    for name in ("forward_mm_per_sec", "turn_deg_per_sec", "reverse_mm_per_sec"):
        assert two["gait_calibration"][name] != one["gait_calibration"][name], (
            f"{name} — 01 의 값을 옮겨 적으면 안 된다"
        )
    # 직진 편향은 방향도 다르다 — 01 은 좌(+), 02 는 우(-).
    assert two["gait_calibration"]["forward_yaw_drift_deg_per_sec"] < 0
    # straight_bias_deg 는 bias 스윕 실측이 아직 없으므로 null 이어야 한다.
    assert two["gait_calibration"]["straight_bias_deg"] is None


def test_mechdog_02_mount_rotation_is_in_the_committed_profile(
    committed_devices_dir: Path,
) -> None:
    """로컬 설정 없이도 호스트가 XIAO의 180도 장착 방향을 유지한다."""
    loaded = load_config("mechdog-02", config_path=CONFIG_PATH, devices_dir=committed_devices_dir)

    assert loaded["vision"]["mount_rotation"] == 180


def test_mount_rotation_only_accepts_zero_or_one_eighty(tmp_path: Path) -> None:
    """펌웨어가 vflip+hmirror 합성으로 구현하므로 90·270 은 만들 수 없다.

    여기서 막지 않으면 카메라가 400 을 돌려주고 그것을 기동 경고로만 보게 된다.
    """
    _write_device_profile(tmp_path / "ref.yaml")
    base = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))

    def load_with(rotation: object):
        base["vision"]["mount_rotation"] = rotation
        path = tmp_path / "config.yaml"
        path.write_text(yaml.safe_dump(base, allow_unicode=True), encoding="utf-8")
        return load_config("ref", config_path=path, devices_dir=tmp_path)

    for good in (0, 180):
        assert load_with(good)["vision"]["mount_rotation"] == good
    with pytest.raises(ConfigError, match="mount_rotation"):
        load_with(90)


# ── 자세각 부호 (2026-09-15 실측 · PROTOCOL 3절) ──────────────────


def test_head_up_postures_are_negative(cfg: dict) -> None:
    """⚠️ **«고개를 드는» 자세각은 음수다.** 실측으로만 알 수 있는 값이다.

    `POSE pitch=+15` → IMU 17.4, **앞이 내려감** / `-15` → -11.6, 앞이 올라감.
    이름이 *"Pitch Up"* 이라 양수로 적혀 있었고 실제로는 바닥을 보게 만들었다.
    """
    assert cfg["fsm"]["alert_pitch_deg"] < 0, "경계 자세는 고개를 든다 (FR-3.3)"
    assert cfg["posture"]["pitch_up_deg"] < 0, "자세 상승은 고개를 든다 (FR-9.2.2)"
    assert cfg["fsm"]["scan_pitch_deg"] < 0, "스캔은 위를 훑는다"


@pytest.mark.parametrize(
    ("section", "name"),
    [("fsm", "alert_pitch_deg"), ("fsm", "scan_pitch_deg"), ("posture", "pitch_up_deg")],
)
def test_positive_head_up_angle_is_refused(cfg: dict, section: str, name: str) -> None:
    """⚠️ **양수로 되돌리면 기동을 막는다.**

    같은 실수가 이미 한 번 났다 — `tools/ops/teleop.py` 의 좌우가 뒤바뀐 채 **시험이
    그 버그를 굳혀 두고 있었다.** 부호는 눈으로 보고서야 아는 종류라, 실측한
    결론을 검증에 박아 둔다. 양수면 경계 자세가 바닥을 보고 가까운 사람의 머리가
    **더 잘린다** — `FR-9.2.2` 가 자세로 풀려던 것과 정반대다.
    """
    from copy import deepcopy

    from host.common.config import validate_base_config

    for bad in (15, 0):
        broken = deepcopy(cfg)
        broken[section][name] = bad
        with pytest.raises(ConfigError, match=name):
            validate_base_config(broken)


def test_lidar_mount_yaw_must_be_within_one_turn(cfg: dict) -> None:
    """범위 밖 설치각은 지도를 통째로 돌려 놓고도 조용히 지나간다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    for bad in (-1, 360, 720, "270", float("nan")):
        broken = deepcopy(cfg)
        broken.setdefault("lidar", {})["mount_yaw_deg"] = bad
        with pytest.raises(ConfigError, match="mount_yaw_deg"):
            validate_base_config(broken)


def test_lidar_mount_yaw_accepts_the_mounted_value(cfg: dict) -> None:
    """커넥터를 뒤로 단 조립의 값(270)과 경계값이 통과해야 한다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    for good in (0, 90, 270, 359.9):
        ok = deepcopy(cfg)
        ok.setdefault("lidar", {})["mount_yaw_deg"] = good
        validate_base_config(ok)


def test_lidar_angle_direction_requires_signed_unit(cfg: dict) -> None:
    """좌우가 조용히 뒤집히지 않도록 방향은 정확히 -1 또는 1이다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    for bad in (0, 2, True, -1.0, "-1", None):
        broken = deepcopy(cfg)
        broken.setdefault("lidar", {})["angle_direction"] = bad
        with pytest.raises(ConfigError, match="angle_direction"):
            validate_base_config(broken)
    for good in (-1, 1):
        ok = deepcopy(cfg)
        ok.setdefault("lidar", {})["angle_direction"] = good
        validate_base_config(ok)


def test_lidar_scan_forward_port_rejects_the_receive_port_and_bad_values(cfg: dict) -> None:
    """⚠️ `scan_port` 의 유일한 수신자가 복사해 넘기는 곳이라 같으면 안 된다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    same_as_scan_port = cfg["lidar"]["scan_port"]
    for bad in (same_as_scan_port, 0, 70000, "5203", True, -1):
        broken = deepcopy(cfg)
        broken["lidar"]["scan_forward_port"] = bad
        with pytest.raises(ConfigError, match="scan_forward_port"):
            validate_base_config(broken)


def test_lidar_scan_forward_port_accepts_a_different_port(cfg: dict) -> None:
    from copy import deepcopy

    from host.common.config import validate_base_config

    ok = deepcopy(cfg)
    ok["lidar"]["scan_forward_port"] = cfg["lidar"]["scan_port"] + 1
    validate_base_config(ok)


def test_lidar_scan_forward_host_must_be_a_non_empty_string(cfg: dict) -> None:
    from copy import deepcopy

    from host.common.config import validate_base_config

    for bad in ("", "   ", None, 127):
        broken = deepcopy(cfg)
        broken["lidar"]["scan_forward_host"] = bad
        with pytest.raises(ConfigError, match="scan_forward_host"):
            validate_base_config(broken)


def test_lidar_scan_forward_enabled_must_be_a_bool(cfg: dict) -> None:
    from copy import deepcopy

    from host.common.config import validate_base_config

    for bad in (1, 0, "true", None):
        broken = deepcopy(cfg)
        broken["lidar"]["scan_forward_enabled"] = bad
        with pytest.raises(ConfigError, match="scan_forward_enabled"):
            validate_base_config(broken)


@pytest.mark.parametrize("key", ["path_cause_wait_ms", "path_cause_max_frame_age_ms"])
@pytest.mark.parametrize("value", [0, -1, None])
def test_path_cause_bounds_must_be_positive(cfg: dict, key: str, value: object) -> None:
    """막힘 원인 판독(ADR-45)의 대기 상한·프레임 나이 상한은 기동 전에 양수인지 본다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["vision"]["vlm"][key] = value
    with pytest.raises(ConfigError, match=key):
        validate_base_config(broken)


@pytest.mark.parametrize("broken_vlm", ["missing", None, "text"])
def test_vlm_section_must_be_a_mapping(cfg: dict, broken_vlm: object) -> None:
    """`vision.vlm` 절이 없거나 매핑이 아니면 traceback 이 아니라 ConfigError 다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    if broken_vlm == "missing":
        del broken["vision"]["vlm"]
    else:
        broken["vision"]["vlm"] = broken_vlm
    with pytest.raises(ConfigError, match="vision.vlm"):
        validate_base_config(broken)


_MISSING = object()


@pytest.mark.parametrize("key", ["budget_ms", "patrol_interval_ms"])
@pytest.mark.parametrize("bad", [_MISSING, 0, -1])
def test_vlm_positive_keys_are_validated(cfg: dict, key: str, bad: object) -> None:
    """런타임이 바로 꺼내 쓰는 vision.vlm 의 양수 키는 없음·0·음수가 ConfigError 다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    if bad is _MISSING:
        del broken["vision"]["vlm"][key]
    else:
        broken["vision"]["vlm"][key] = bad
    with pytest.raises(ConfigError, match=key):
        validate_base_config(broken)


@pytest.mark.parametrize("bad", [_MISSING, "", "  ", 7])
def test_vlm_model_id_must_be_non_empty_string(cfg: dict, bad: object) -> None:
    """`vision.vlm.model_id` 가 없거나 빈 문자열이거나 문자열이 아니면 ConfigError 다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    if bad is _MISSING:
        del broken["vision"]["vlm"]["model_id"]
    else:
        broken["vision"]["vlm"]["model_id"] = bad
    with pytest.raises(ConfigError, match="vision.vlm.model_id"):
        validate_base_config(broken)


@pytest.mark.parametrize(
    "key",
    ["budget_ms", "patrol_interval_ms", "path_cause_wait_ms", "path_cause_max_frame_age_ms"],
)
@pytest.mark.parametrize("bad", [0.5, 1.5, "3000", True])
def test_vlm_time_keys_must_be_positive_int(cfg: dict, key: str, bad: object) -> None:
    """vision.vlm 의 시간 키는 소수·문자열·bool 이면 ConfigError 다 (소비자가 int() 로 0 이 된다)."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["vision"]["vlm"][key] = bad
    with pytest.raises(ConfigError, match=key):
        validate_base_config(broken)


@pytest.mark.parametrize("bad", [0, -1, 0.5, "32"])
def test_vlm_max_new_tokens_must_be_positive_int(cfg: dict, bad: object) -> None:
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    broken["vision"]["vlm"]["max_new_tokens"] = bad
    with pytest.raises(ConfigError, match="max_new_tokens"):
        validate_base_config(broken)


def test_vlm_max_new_tokens_is_optional(cfg: dict) -> None:
    from copy import deepcopy

    from host.common.config import validate_base_config

    ok = deepcopy(cfg)
    ok["vision"]["vlm"].pop("max_new_tokens", None)
    validate_base_config(ok)


@pytest.mark.parametrize("key", ["vlm_path_cause", "vlm_hazards", "vlm_hazard_items"])
@pytest.mark.parametrize("bad", [_MISSING, "false", 0])
def test_change_detect_switches_must_be_bool(cfg: dict, key: str, bad: object) -> None:
    """bool("false") 는 True 라서 따옴표 문자열이 스위치를 켠다. 빠지면 KeyError 가 난다."""
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    if bad is _MISSING:
        del broken["change_detect"][key]
    else:
        broken["change_detect"][key] = bad
    with pytest.raises(ConfigError, match=key):
        validate_base_config(broken)


@pytest.mark.parametrize("key", ["visit_frames", "visit_max_ms"])
@pytest.mark.parametrize("bad", [_MISSING, 0, 0.5])
def test_change_detect_visit_keys_must_be_positive_int(cfg: dict, key: str, bad: object) -> None:
    from copy import deepcopy

    from host.common.config import validate_base_config

    broken = deepcopy(cfg)
    if bad is _MISSING:
        del broken["change_detect"][key]
    else:
        broken["change_detect"][key] = bad
    with pytest.raises(ConfigError, match=key):
        validate_base_config(broken)
