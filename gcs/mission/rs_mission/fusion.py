"""Target fusion and confirmation (ported from v1 gcs/candidates.py and gcs/authorizer.py).

Each scout reports *tracks* with a cumulative ``n_obs``; a track's latest report replaces its earlier one.
A new track joins the nearest open target within ``merge_radius_m``, otherwise it starts a new target.
A target's estimate is the inverse-variance weighted mean of its tracks.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

from rs_common.config import FusionPolicy
from rs_common.geo import EN
from shapely.geometry import Point, Polygon


class TargetStatus(StrEnum):
    CANDIDATE = "CANDIDATE"
    CONFIRMED = "CONFIRMED"
    TASKED = "TASKED"
    DELIVERED = "DELIVERED"
    FAILED = "FAILED"
    REJECTED = "REJECTED"


@dataclass(frozen=True, slots=True)
class TrackReport:
    """One RS_TARGET_REPORT, already in the local frame."""

    src: int          # scout sysid
    track_id: int
    pos: EN
    sigma_m: float
    conf: float
    n_obs: int
    multiplicity: int
    t_last: float     # unix seconds


@dataclass
class Target:
    tid: int
    pos: EN
    sigma_m: float
    status: TargetStatus = TargetStatus.CANDIDATE
    tracks: dict[tuple[int, int], TrackReport] = field(default_factory=dict)
    first_seen: float = 0.0
    last_seen: float = 0.0
    note: str = ""
    task_id: int = 0

    @property
    def n_obs(self) -> int:
        return sum(t.n_obs for t in self.tracks.values())

    @property
    def conf_max(self) -> float:
        return max((t.conf for t in self.tracks.values()), default=0.0)

    @property
    def open(self) -> bool:
        return self.status in (TargetStatus.CANDIDATE, TargetStatus.CONFIRMED, TargetStatus.TASKED)


class CandidateManager:
    """Groups track reports into targets. Reports outside the boundary (plus drop margin) are ignored."""

    def __init__(self, policy: FusionPolicy, boundary: Polygon, first_id: int = 1) -> None:
        self.policy = policy
        self.boundary = boundary
        self.targets: dict[int, Target] = {}
        self._track_owner: dict[tuple[int, int], int] = {}
        self._next = max(1, first_id)
        self.ignored_outside = 0
        self._retired = 0

    def adopt(self, t: Target) -> None:
        """Take over a target that already exists in the core (rs_mission restarted)."""
        self.targets[t.tid] = t
        self._next = max(self._next, t.tid + 1)

    def on_report(self, r: TrackReport) -> Target | None:
        """Ingest a track report; returns the target it belongs to, or None if ignored."""
        if not self.boundary.buffer(self.policy.drop_margin_m).contains(Point(r.pos.e, r.pos.n)):
            self.ignored_outside += 1
            return None
        key = (r.src, r.track_id)
        tid = self._track_owner.get(key)
        if tid is not None and tid in self.targets:
            t = self.targets[tid]
            if r.pos.dist(t.pos) > 2 * self.policy.merge_radius_m:
                # The same (scout, track id) now reports far away: a new person that got the id of an old track (the
                # scout restarted, or its ids wrapped), or a track that drifted off its cluster. Never let it drag the
                # old target along (that would lose the person found first).
                if len(t.tracks) > 1:
                    del t.tracks[key]
                else:   # its only evidence: keep it with the old target, under a retired key
                    self._retired += 1
                    t.tracks[(r.src, -self._retired)] = t.tracks.pop(key)
                self._recompute(t)
                tid = None
        if tid is None:
            near = self._nearest(r.pos)
            if near is None:
                near = Target(tid=self._next, pos=r.pos, sigma_m=r.sigma_m, first_seen=r.t_last)
                self.targets[near.tid] = near
                self._next += 1
            self._track_owner[key] = near.tid
        t = self.targets[self._track_owner[key]]
        t.tracks[key] = r
        t.last_seen = max(t.last_seen, r.t_last)
        self._recompute(t)
        return t

    def _nearest(self, p: EN) -> Target | None:
        best, bd = None, self.policy.merge_radius_m
        for t in self.targets.values():
            if t.status is TargetStatus.REJECTED:
                continue
            d = t.pos.dist(p)
            if d <= bd:
                best, bd = t, d
        return best

    @staticmethod
    def _recompute(t: Target) -> None:
        if not t.tracks:
            return
        w = [(1.0 / max(tr.sigma_m, 0.05) ** 2, tr) for tr in t.tracks.values()]
        tot = sum(x for x, _ in w)
        t.pos = EN(sum(x * tr.pos.e for x, tr in w) / tot, sum(x * tr.pos.n for x, tr in w) / tot)
        t.sigma_m = (1.0 / tot) ** 0.5


@dataclass(frozen=True, slots=True)
class AuthDecision:
    confirm: bool
    reasons: tuple[str, ...]


def has_evidence(t: Target, p: FusionPolicy) -> bool:
    return (t.n_obs >= p.min_obs
            or (t.n_obs >= p.min_obs_confident and t.conf_max >= p.conf_confident)
            or t.conf_max >= p.conf_single)


def authorize(t: Target, p: FusionPolicy, boundary: Polygon, kits_available: int) -> AuthDecision:
    """Deterministic drop confirmation; every refusal says why (shown in the UI and logged)."""
    reasons: list[str] = []
    if not has_evidence(t, p):
        reasons.append(f"evidence n_obs={t.n_obs} conf={t.conf_max:.2f}")
    if t.conf_max < p.conf_min:
        reasons.append(f"confidence {t.conf_max:.2f} < {p.conf_min}")
    if not boundary.buffer(-p.drop_margin_m).contains(Point(t.pos.e, t.pos.n)):
        reasons.append("outside boundary minus drop margin")
    if t.sigma_m > p.max_sigma_m:
        reasons.append(f"sigma {t.sigma_m:.2f} m > {p.max_sigma_m}")
    if kits_available <= 0:
        reasons.append("no kits left in the fleet")
    return AuthDecision(confirm=not reasons, reasons=tuple(reasons))
