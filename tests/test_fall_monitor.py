"""쓰러짐 감시 단독 검증 — `FallMonitor` (ADR-35 · ADR-42).

틱을 거치는 시나리오(의심·확정·제한 시간·쿨다운·경보 확인)는 `test_runtime.py` 에 있다.
여기서는 런타임 없이 닿기 어려운 분기만 본다 — 판독 버림, 워커 사망, 상실 종료, 워커 중재.
"""

from __future__ import annotations

import logging
from types import SimpleNamespace

import pytest

from host.behavior.commander import Commander
from host.behavior.escalation import Escalation, Level
from host.behavior.fall_monitor import FallMonitor
from host.behavior.fsm import Event, behavior_from_config
from host.behavior.mission import Mission
from host.vision.vlm_reader import Answer, Reading

T0 = 1_000_000
#: 공장 모드의 선행 기능 검사를 연다 — 쓰러짐 감시는 공장 모드에서만 돈다.
pytestmark = pytest.mark.usefixtures("unlock_modes")


def _down(value: bool = True) -> Reading:
    answer = Answer("person_down", value, "yes" if value else "no", 1)
    return Reading(answers=(answer,), degraded=False, reason=None, taken_at_ms=0)


class OneSlotVlm:
    """`VlmWorker` 대역 — 건 판독은 `slot` 에 넣어 둔 것이 곧바로 나온다."""

    def __init__(self) -> None:
        self.busy = False
        self.slot: Reading | None = None
        self.submitted: list[int] = []

    def submit(self, _image, *, now_ms: int, **_keys) -> bool:
        self.submitted.append(now_ms)
        return True

    def take(self) -> Reading | None:
        reading, self.slot = self.slot, None
        return reading


@pytest.fixture
def parts(cfg: dict):
    """순찰 중인 공장 모드의 감시 하나. `zone` 은 구역 판독이 기다리는 중인지를 흉내 낸다."""
    behavior = behavior_from_config(Commander(), cfg)
    behavior.event(Event.START_PATROL, now_ms=T0)
    escalation = Escalation(cfg)
    vlm = OneSlotVlm()
    zone = SimpleNamespace(waiting=False)
    applied: list[Event] = []
    records: list[tuple] = []

    def apply(event: Event, now_ms: int) -> bool:
        applied.append(event)
        return behavior.event(event, now_ms=now_ms)

    monitor = FallMonitor(
        cfg,
        behavior=behavior,
        mission=Mission(cfg, mode="factory"),
        escalation=escalation,
        vlm=vlm,
        apply=apply,
        record=lambda *args: records.append(args),
        zone_waiting=lambda: zone.waiting,
    )
    return SimpleNamespace(
        monitor=monitor,
        behavior=behavior,
        escalation=escalation,
        vlm=vlm,
        zone=zone,
        applied=applied,
        records=records,
    )


FRAME = SimpleNamespace(jpeg=b"jpeg")


def test_a_late_answer_asked_during_an_ended_suspicion_is_dropped(parts) -> None:
    """의심 중에 건 판독이 의심이 끝난 뒤 «예» 로 와도 다시 의심하지 않는다."""
    fall = parts.monitor
    fall.suspect("yolox", T0)
    fall.ask(FRAME, T0)  # 의심 중에 건다
    assert fall.waiting
    parts.behavior.event(Event.MANUAL_ON, now_ms=T0 + 100)
    fall.watch(T0 + 100)  # 추종을 떠나 의심이 끝난다
    parts.vlm.slot = _down()
    fall.take_reading(T0 + 200)
    assert not fall.waiting
    assert not fall.suspected, "끝난 의심의 늦은 답이 다시 의심을 켰다"


def test_a_yes_asked_before_the_suspicion_is_not_counted(
    parts, cfg: dict, caplog: pytest.LogCaptureFixture
) -> None:
    """의심에 들기 전에 건 판독의 «예» 는 의심 중 «예» 로 세지 않는다 — 순찰 판독과 누움이
    겹친 경우. 센 횟수는 제한 시간 로그(`fall_suspect_timeout` 의 `vlm_yes`)로 본다.
    어느 «예» 도 확정에는 쓰지 않는다 (ADR-47)."""
    fall = parts.monitor
    every = int(cfg["vision"]["vlm"]["patrol_interval_ms"])
    fall.ask(FRAME, T0)  # 첫 순찰 판독 시각을 잡는다
    fall.ask(FRAME, T0 + every)  # 순찰 판독을 건다
    assert fall.waiting
    since = T0 + every + 100
    fall.suspect("yolox", since)  # 판독이 도는 사이 누움으로 의심에 든다
    parts.vlm.slot = _down()
    fall.take_reading(since + 100)  # 의심 전에 건 «예» — 세지 않는다
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    counted = 2
    for n in range(1, counted + 1):  # 의심 중에 간격을 지켜 건 «예» 만 센다
        fall.ask(FRAME, T0 + every + n * gap)
        parts.vlm.slot = _down()
        fall.take_reading(T0 + every + n * gap + 100)
    assert not fall.confirmed
    assert Event.PERSON_DOWN not in parts.applied
    limit = int(cfg["fsm"]["fall_suspect_timeout_ms"])
    with caplog.at_level(logging.INFO, logger="mechadog.runtime"):
        fall.watch(since + limit)
    timeouts = [r for r in caplog.records if getattr(r, "event", "") == "fall_suspect_timeout"]
    assert [r.detail["vlm_yes"] for r in timeouts] == [counted]


def _answer(parts, at: int, value: bool = True, frame=FRAME) -> None:
    """`at` 에 `frame` 으로 판독을 걸고 곧바로 `value` 로 답을 받는다."""
    parts.monitor.ask(frame, at)
    parts.vlm.slot = _down(value)
    parts.monitor.take_reading(at + 50)


@pytest.mark.parametrize(
    ("entry_by_vlm", "answers", "counted"),
    [
        # 의심에 들게 한 «예» 는 세지 않고 간격의 기준이 된다 — 그 간격 안의 «예» 도 세지 않는다.
        (True, [(0.5, True)], 0),
        # 간격은 진입 판독을 «건» 시각부터 재고, 정확히 한 간격 뒤의 «예» 는 센다.
        (True, [(1.0, True)], 1),
        # 센 «예» 뒤 간격 안의 «예» 는 세지 않는다.
        (False, [(0.0, True), (0.5, True)], 1),
        # 사이에 «아니오» 가 와도 센 것은 이어진다.
        (False, [(0.0, True), (0.5, False), (1.1, True)], 2),
    ],
    ids=[
        "entry-yes-is-only-the-baseline",
        "exact-gap-from-the-entry-ask",
        "gap-after-a-counted-yes",
        "a-no-does-not-reset",
    ],
)
def test_yes_counting_rules(
    parts,
    cfg: dict,
    caplog: pytest.LogCaptureFixture,
    entry_by_vlm: bool,
    answers: list[tuple[float, bool]],
    counted: int,
) -> None:
    """의심 중 «예» 를 세는 규칙. 규칙마다 어기면 최종 횟수가 달라지는 순서로 묻고,
    센 횟수는 제한 시간 로그(`fall_suspect_timeout` 의 `vlm_yes`)로 본다.
    간격은 `fsm.fall_confirm_gap_ms` 의 배수로 적는다."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    if entry_by_vlm:
        fall.ask(FRAME, T0)  # 첫 순찰 판독 시각을 잡는다
        start = T0 + int(cfg["vision"]["vlm"]["patrol_interval_ms"])
        _answer(parts, start)  # 순찰 판독 «예» 로 의심에 든다
        base = start
    else:
        start = T0
        fall.suspect("yolox", start)
        base = start + 100
    assert fall.suspected
    for fraction, value in answers:
        _answer(parts, base + int(fraction * gap), value)
    assert not fall.confirmed
    limit = int(cfg["fsm"]["fall_suspect_timeout_ms"])
    with caplog.at_level(logging.INFO, logger="mechadog.runtime"):
        fall.watch(start + 50 + limit)
    timeouts = [r for r in caplog.records if getattr(r, "event", "") == "fall_suspect_timeout"]
    assert [r.detail["vlm_yes"] for r in timeouts] == [counted]


@pytest.mark.parametrize("short", [1, 0], ids=["one-short", "enough"])
def test_repeated_yes_without_the_rule_is_left_for_review_at_the_timeout(
    parts, cfg: dict, short: int
) -> None:
    """규칙 확정 없이 제한 시간에 닿은 의심 — 센 «예» 가 `fsm.fall_review_vlm_yes` 이상이면
    마지막 «예» 판독의 프레임으로 `fall_review_required` 를 남기고, 모자라면 아무것도 남기지
    않는다. 어느 쪽이든 L3 로 가지 않고 순찰로 돌아간다 (ADR-47)."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    need = int(cfg["fsm"]["fall_review_vlm_yes"])
    fall.suspect("yolox", T0)
    frames = [SimpleNamespace(jpeg=f"yes-{n}".encode()) for n in range(need - short)]
    for n, frame in enumerate(frames):
        _answer(parts, T0 + 100 + n * gap, frame=frame)
    last_no = SimpleNamespace(jpeg=b"no")
    _answer(parts, T0 + 100 + len(frames) * gap, value=False, frame=last_no)
    limit = int(cfg["fsm"]["fall_suspect_timeout_ms"])
    fall.watch(T0 + limit)
    assert not fall.suspected
    assert Event.FALL_RESOLVED in parts.applied
    assert Event.PERSON_DOWN not in parts.applied
    assert parts.escalation.level is not Level.L3
    if short:
        assert parts.records == [], "«예» 가 모자란데 확인 필요를 남겼다"
        return
    assert len(parts.records) == 1
    kind, frame, judgement = parts.records[0]
    assert kind == "fall_review_required"
    assert frame is frames[-1], "마지막 «예» 판독의 프레임이 아니다"
    assert judgement["vlm_yes"] == need
    assert judgement["fallen"] is False and judgement["reason"] == "repeated_vlm_yes"
    assert "rule_yes" not in judgement, "교차검증 결과로 읽히는 키를 실었다"
    assert judgement["status"] == "확인 필요"


@pytest.mark.parametrize("cross", ["answered-no", "still-busy"])
def test_a_suspicion_judged_by_the_rule_frame_is_not_recorded_again(
    parts, cfg: dict, cross: str
) -> None:
    """이번 의심에서 규칙 확정 프레임이 섰으면 교차검증이 판정한다 — «아니오»·시간 초과로
    «확인 필요» 를 이미 남겼으므로, 제한 시간에 반복 판독 기록을 하나 더 남기지 않는다."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    need = int(cfg["fsm"]["fall_review_vlm_yes"])
    fall.suspect("yolox", T0)
    for n in range(need):
        _answer(parts, T0 + 100 + n * gap)
    rule_at = T0 + 100 + need * gap
    rule_frame = SimpleNamespace(
        jpeg=b"rule", frame_seq=7, fallen=SimpleNamespace(fallen=True, aspect=2.0, still_ms=3000)
    )
    fall.ask(rule_frame, rule_at)  # 규칙 확정 프레임 — 같은 JPEG 를 교차검증에 건다
    if cross == "answered-no":
        parts.vlm.slot = _down(False)
        fall.take_cross_reading(rule_at + 50)
    else:
        parts.vlm.busy = True  # 판독이 끝나지 않은 채 제한 시간에 닿는다
    fall.watch(T0 + int(cfg["fsm"]["fall_suspect_timeout_ms"]))
    kinds = [kind for kind, *_ in parts.records]
    assert kinds == ["fall_review_required"], kinds
    _kind, frame, judgement = parts.records[0]
    assert frame is rule_frame and judgement["rule_yes"] is True
    assert Event.PERSON_DOWN not in parts.applied


def test_a_rule_frame_that_vanished_before_its_cross_check_still_leaves_a_review(
    parts, cfg: dict
) -> None:
    """규칙 확정 프레임이 섰지만 판독기가 바빠 교차검증을 걸지 못한 채 규칙이 풀리면 교차검증
    결과가 없다. 그때도 반복 판독 «확인 필요» 는 남아야 한다 — 둘 다 빠지면 관제가 모른다."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    need = int(cfg["fsm"]["fall_review_vlm_yes"])
    fall.suspect("yolox", T0)
    for n in range(need):
        _answer(parts, T0 + 100 + n * gap)
    rule_at = T0 + 100 + need * gap
    rule_frame = SimpleNamespace(
        jpeg=b"rule", frame_seq=7, fallen=SimpleNamespace(fallen=True, aspect=2.0, still_ms=3000)
    )
    parts.zone.waiting = True  # 구역 판독이 워커를 쥐고 있다 — 교차검증을 걸지 못한다
    fall.ask(rule_frame, rule_at)
    parts.zone.waiting = False
    _answer(parts, rule_at + 100, value=False)  # 규칙이 풀린 프레임 — 기다리던 규칙 프레임을 놓는다
    fall.watch(T0 + int(cfg["fsm"]["fall_suspect_timeout_ms"]))
    assert [(kind, judgement["reason"]) for kind, _frame, judgement in parts.records] == [
        ("fall_review_required", "repeated_vlm_yes")
    ]


def test_a_rule_frame_still_waiting_at_the_timeout_does_not_suppress_the_review(
    parts, cfg: dict
) -> None:
    """제한 시간에 규칙 프레임이 판독기를 기다리기만 하는 중이면 반복 판독 기록을 남긴다 —
    다음 프레임에서 규칙이 풀리면 그 대기가 지워져 교차검증 결과가 생기지 않는다."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    need = int(cfg["fsm"]["fall_review_vlm_yes"])
    limit = int(cfg["fsm"]["fall_suspect_timeout_ms"])
    fall.suspect("yolox", T0)
    for n in range(need):
        _answer(parts, T0 + 100 + n * gap)
    rule_frame = SimpleNamespace(
        jpeg=b"rule", frame_seq=7, fallen=SimpleNamespace(fallen=True, aspect=2.0, still_ms=3000)
    )
    parts.zone.waiting = True
    fall.ask(rule_frame, T0 + limit - 500)  # 예산 안 — 판독을 기다리는 중에 제한 시간이 온다
    fall.watch(T0 + limit)
    assert [(kind, judgement["reason"]) for kind, _frame, judgement in parts.records] == [
        ("fall_review_required", "repeated_vlm_yes")
    ]


def test_the_last_yes_finished_on_the_timeout_tick_is_counted(parts, cfg: dict) -> None:
    """런타임은 판독 수거보다 `watch()` 를 먼저 부른다. 제한 시간 틱에 막 끝난 «예» 가
    기준을 채우는 마지막 «예» 라면 그것을 세고 기록한다."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    need = int(cfg["fsm"]["fall_review_vlm_yes"])
    limit = int(cfg["fsm"]["fall_suspect_timeout_ms"])
    fall.suspect("yolox", T0)
    for n in range(need - 1):
        _answer(parts, T0 + 100 + n * gap)
    last = SimpleNamespace(jpeg=b"last")
    fall.ask(last, T0 + limit - 200)  # 판독을 걸었고 답이 슬롯에 와 있다 — 아직 줍지 않았다
    parts.vlm.slot = _down()
    fall.watch(T0 + limit)
    assert len(parts.records) == 1
    _kind, frame, judgement = parts.records[0]
    assert frame is last and judgement["vlm_yes"] == need


class _BusyThenDone(OneSlotVlm):
    """`busy` 를 물을 때마다 `answers` 에서 하나씩 꺼낸다 — 판독 스레드가 두 수거 사이에
    끝나는 경합을 흉내 낸다. 다 꺼내면 한가하다."""

    def __init__(self) -> None:
        super().__init__()
        self.answers: list[bool] = []

    @property  # type: ignore[override]
    def busy(self) -> bool:
        return self.answers.pop(0) if self.answers else False

    @busy.setter
    def busy(self, _value: bool) -> None:
        pass


def _rule_frame() -> SimpleNamespace:
    return SimpleNamespace(
        jpeg=b"rule", frame_seq=7, fallen=SimpleNamespace(fallen=True, aspect=2.0, still_ms=3000)
    )


def test_a_cross_check_confirmed_on_the_timeout_tick_keeps_the_alarm(cfg: dict) -> None:
    """제한 시간 틱의 두 번째 수거에서 교차검증이 «예» 로 끝나면 L3 를 올린 채 둔다 —
    같은 틱에 `FALL_RESOLVED` 로 순찰에 돌려보내지 않는다."""
    vlm = _BusyThenDone()
    behavior = behavior_from_config(Commander(), cfg)
    behavior.event(Event.START_PATROL, now_ms=T0)
    applied: list[Event] = []

    def apply(event: Event, now_ms: int) -> bool:
        applied.append(event)
        return behavior.event(event, now_ms=now_ms)

    fall = FallMonitor(
        cfg,
        behavior=behavior,
        mission=Mission(cfg, mode="factory"),
        escalation=Escalation(cfg),
        vlm=vlm,
        apply=apply,
        record=lambda *_args: None,
        zone_waiting=lambda: False,
    )
    limit = int(cfg["fsm"]["fall_suspect_timeout_ms"])
    fall.suspect("yolox", T0)
    fall.ask(_rule_frame(), T0 + limit - 500)  # 예산 안 — 제한 시간 틱에도 판독이 돈다
    vlm.answers = [True]  # 첫 수거에서는 돌고 있고, 두 번째 수거 직전에 끝난다
    vlm.slot = _down()
    fall.watch(T0 + limit)
    assert Event.PERSON_DOWN in applied
    assert Event.FALL_RESOLVED not in applied
    assert fall.confirmed


def test_a_cross_check_still_running_at_the_timeout_suppresses_the_review(parts, cfg: dict) -> None:
    """제한 시간에 규칙 프레임의 교차검증 판독이 예산 안에서 아직 돌면 반복 판독 기록을
    남기지 않는다 — 그 결과는 의심이 끝난 뒤에 도착해도 기록된다."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    need = int(cfg["fsm"]["fall_review_vlm_yes"])
    limit = int(cfg["fsm"]["fall_suspect_timeout_ms"])
    fall.suspect("yolox", T0)
    for n in range(need):
        _answer(parts, T0 + 100 + n * gap)
    fall.ask(_rule_frame(), T0 + limit - 500)
    parts.vlm.busy = True
    fall.watch(T0 + limit)
    assert parts.records == []


def test_a_suspicion_lost_before_the_timeout_leaves_no_review(parts, cfg: dict) -> None:
    """«확인 필요» 는 제한 시간 경로에서만 남긴다 — 대상을 잃어 끝난 의심은 남기지 않는다."""
    fall = parts.monitor
    gap = int(cfg["fsm"]["fall_confirm_gap_ms"])
    fall.suspect("yolox", T0)
    for n in range(int(cfg["fsm"]["fall_review_vlm_yes"])):
        _answer(parts, T0 + 100 + n * gap)
    parts.behavior.event(Event.TARGET_LOST, now_ms=T0 + 5000)
    fall.watch(T0 + 5000)
    assert not fall.suspected
    assert parts.records == []


def test_a_dead_worker_frees_the_slot_without_a_verdict(parts, cfg: dict) -> None:
    """워커가 죽어 `take()` 가 `None` 이면 기다림만 풀고 아무 판정도 하지 않는다."""
    fall = parts.monitor
    every = int(cfg["vision"]["vlm"]["patrol_interval_ms"])
    fall.ask(FRAME, T0)
    fall.ask(FRAME, T0 + every)
    assert fall.waiting
    fall.take_reading(T0 + every + 100)
    assert not fall.waiting
    assert not fall.suspected


def test_losing_the_target_ends_the_suspicion_without_a_cooldown(parts) -> None:
    """`ALERT`·`TRACK` 을 떠나 끝난 의심에는 쿨다운이 없다 — 곧바로 다시 의심할 수 있다."""
    fall = parts.monitor
    fall.suspect("yolox", T0)
    assert parts.escalation.level is Level.L1
    parts.behavior.event(Event.TARGET_LOST, now_ms=T0 + 100)
    fall.watch(T0 + 100)
    assert not fall.suspected
    assert Event.FALL_RESOLVED not in parts.applied
    fall.suspect("yolox", T0 + 200)
    assert fall.suspected, "상실로 끝난 의심 뒤에 쿨다운이 걸렸다"


def test_no_fall_reading_is_asked_while_the_zone_reading_waits(parts) -> None:
    """워커는 하나다 — 구역 판독이 기다리는 동안에는 쓰러짐 판독을 걸지 않는다."""
    fall = parts.monitor
    fall.suspect("yolox", T0)
    parts.zone.waiting = True
    fall.ask(FRAME, T0)
    assert parts.vlm.submitted == []
    assert not fall.waiting
    parts.zone.waiting = False
    fall.ask(FRAME, T0 + 100)
    assert parts.vlm.submitted == [T0 + 100]
    assert fall.waiting
