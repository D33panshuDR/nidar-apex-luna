"""Fusion and confirmation (ported from v1 tests/unit/test_gcs_modules.py)."""

from __future__ import annotations

import pytest
from rs_common.config import FusionPolicy
from rs_common.geo import EN
from rs_mission.fusion import CandidateManager, Target, TrackReport, authorize
from shapely.geometry import Polygon

BOUNDARY = Polygon([(0, 0), (300, 0), (300, 300), (0, 300)])
POLICY = FusionPolicy(max_sigma_m=0.8)


def rep(src: int, tid: int, e: float, n: float, sigma: float = 0.5, conf: float = 0.7, n_obs: int = 2,
        mult: int = 1, t: float = 0.0) -> TrackReport:
    return TrackReport(src, tid, EN(e, n), sigma, conf, n_obs, mult, t)


def target(**kw: float) -> Target:
    cm = CandidateManager(POLICY, BOUNDARY)
    e, n = kw.pop("e", 100), kw.pop("n", 100)
    t = cm.on_report(rep(1, 1, e, n, **kw))  # type: ignore[arg-type]
    assert t is not None
    return t


def test_same_person_seen_by_two_scouts_is_one_target() -> None:
    cm = CandidateManager(POLICY, BOUNDARY)

    a = cm.on_report(rep(1, 5, 100, 100, sigma=1.0))
    b = cm.on_report(rep(2, 9, 101, 100.5, sigma=0.5))

    assert a is not None and b is not None and a.tid == b.tid and len(cm.targets) == 1
    assert b.n_obs == 4
    assert b.pos.dist(EN(100.8, 100.4)) < 0.1  # inverse-variance weighted


def test_track_update_replaces_previous_report() -> None:
    cm = CandidateManager(POLICY, BOUNDARY)
    cm.on_report(rep(1, 5, 100, 100, n_obs=2))

    t = cm.on_report(rep(1, 5, 100.2, 100, n_obs=6))

    assert t is not None and t.n_obs == 6 and len(t.tracks) == 1


def test_far_reports_make_separate_targets() -> None:
    cm = CandidateManager(POLICY, BOUNDARY)

    cm.on_report(rep(1, 1, 50, 50))
    cm.on_report(rep(1, 2, 60, 50))

    assert len(cm.targets) == 2


def test_report_outside_boundary_is_ignored() -> None:
    cm = CandidateManager(POLICY, BOUNDARY)

    assert cm.on_report(rep(1, 3, 400, 50)) is None

    assert cm.ignored_outside == 1 and not cm.targets


def test_adopted_target_absorbs_nearby_reports_and_ids_continue() -> None:
    cm = CandidateManager(POLICY, BOUNDARY)
    cm.adopt(Target(tid=7, pos=EN(100, 100), sigma_m=0.5))

    near = cm.on_report(rep(1, 1, 101, 100))
    far = cm.on_report(rep(1, 2, 200, 200))

    assert near is not None and near.tid == 7
    assert far is not None and far.tid == 8


@pytest.mark.parametrize(("kw", "confirm"), [
    ({"n_obs": 2}, True),
    ({"n_obs": 1, "conf": 0.6}, False),
    ({"n_obs": 2, "conf": 0.55}, False),
    ({"n_obs": 3, "conf": 0.55}, True),
    ({"n_obs": 1, "conf": 0.9}, True),
    ({"e": 1.0, "n": 150}, False),       # inside the drop margin
    ({"sigma": 1.0}, False),
    ({"n_obs": 5, "conf": 0.2}, False),  # below the confidence floor
])
def test_authorize_rules(kw: dict[str, float], confirm: bool) -> None:
    d = authorize(target(**kw), POLICY, BOUNDARY, kits_available=5)

    assert d.confirm is confirm
    assert bool(d.reasons) is not confirm


def test_authorize_refuses_without_kits() -> None:
    d = authorize(target(), POLICY, BOUNDARY, kits_available=0)

    assert not d.confirm and "no kits" in d.reasons[0]


def test_a_reused_track_id_far_away_does_not_drag_the_first_person_along() -> None:
    """The scout restarted (or its ids wrapped): track 1 now reports a different person 50 m away."""
    cm = CandidateManager(POLICY, BOUNDARY)
    first = cm.on_report(rep(1, 1, 100, 100, n_obs=3))
    second = cm.on_report(rep(1, 1, 150, 100, n_obs=2))

    assert first is not None and second is not None and first.tid != second.tid
    assert first.pos.dist(EN(100, 100)) < 0.01        # the first person stays where they were found
    assert first.n_obs == 3                           # with the evidence already collected
    assert second.pos.dist(EN(150, 100)) < 0.01 and second.n_obs == 2
    third = cm.on_report(rep(1, 1, 150.5, 100, n_obs=4))
    assert third is not None and third.tid == second.tid   # and the new id keeps updating the new person
