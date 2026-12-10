"""Onboard multi-frame tracker in ground coordinates.

Detections from consecutive frames are associated in ENU (gate 3 m, greedy
nearest-first). A track is reported once it has 2 hits (or 1 very confident
hit), then re-reported when it improves. ``multiplicity`` is the largest number
of separate people (> 1 m apart) one frame placed inside a single track gate.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from rs_common.geo import EN


@dataclass
class FrameDetection:
    pos: EN
    sigma_m: float
    conf: float


@dataclass
class Track:
    track_id: int
    pos: EN
    sigma_m: float
    n_obs: int = 1
    conf_max: float = 0.0
    multiplicity: int = 1
    t_first: float = 0.0
    t_last: float = 0.0
    reported_n_obs: int = 0
    reported_sigma: float = 1e9
    reported_t: float = -1e9
    mult_seen: dict[int, int] = field(default_factory=dict)  # people-in-gate count → frames seen
    _w: float = field(default=0.0, repr=False)
    _we: float = field(default=0.0, repr=False)
    _wn: float = field(default=0.0, repr=False)

    def add(self, d: FrameDetection, t: float) -> None:
        w = 1.0 / max(d.sigma_m, 0.05) ** 2
        self._w += w
        self._we += w * d.pos.e
        self._wn += w * d.pos.n
        self.pos = EN(self._we / self._w, self._wn / self._w)
        self.sigma_m = (1.0 / self._w) ** 0.5
        self.conf_max = max(self.conf_max, d.conf)
        self.t_last = t


class LocalTracker:
    def __init__(self, gate_m: float = 3.0, min_hits: int = 2, conf_single: float = 0.85,
                 report_every_s: float = 2.0, max_tracks: int = 250, max_gap_s: float = 4.0) -> None:
        self.gate = gate_m
        self.max_gap_s = max_gap_s  # a track only absorbs detections within this time of its last hit
        self.min_hits = min_hits
        self.conf_single = conf_single
        self.report_every_s = report_every_s
        self.max_tracks = max_tracks
        self.tracks: dict[int, Track] = {}
        self._next = 1

    def update(self, dets: list[FrameDetection], t: float) -> None:
        """Group the frame's detections (people closer than the gate are one group with a
        multiplicity), then associate groups with tracks nearest-first."""
        groups = _group(dets, self.gate)
        pairs = sorted((g_pos.dist(tr.pos), gi, tr.track_id)
                       for gi, (g_pos, _) in enumerate(groups) for tr in self.tracks.values()
                       if g_pos.dist(tr.pos) <= self.gate and t - tr.t_last <= self.max_gap_s)
        used_g: set[int] = set()
        used_t: set[int] = set()
        for _dist, gi, tid in pairs:
            if gi in used_g or tid in used_t:
                continue
            used_g.add(gi)
            used_t.add(tid)
            self._apply(self.tracks[tid], groups[gi][1], t)
        for tid in [k for k, tr in self.tracks.items()
                    if tr.reported_n_obs == 0 and t - tr.t_last > self.max_gap_s]:
            del self.tracks[tid]
        for gi, (_pos, members) in enumerate(groups):
            if gi in used_g:
                continue
            if len(self.tracks) >= self.max_tracks:
                self._evict()
            first = members[0]
            tr = Track(track_id=self._next, pos=first.pos, sigma_m=first.sigma_m, conf_max=first.conf,
                       t_first=t, t_last=t, n_obs=0)
            self.tracks[tr.track_id] = tr
            self._apply(tr, members, t)
            self._next = self._next % 255 + 1
            while self._next in self.tracks:
                self._next = self._next % 255 + 1

    @staticmethod
    def _apply(tr: Track, members: list[FrameDetection], t: float) -> None:
        for d in members:
            tr.add(d, t)
        tr.n_obs += 1
        k = _separate_people(members)
        if k > 1:
            # A second person must be seen in ≥ 2 frames (a false positive next to a person is not a pair).
            tr.mult_seen[k] = tr.mult_seen.get(k, 0) + 1
            if tr.mult_seen[k] >= 2:
                tr.multiplicity = max(tr.multiplicity, k)

    def _evict(self) -> None:
        # Drop the stalest unreported single-hit track first.
        cands = [t for t in self.tracks.values() if t.reported_n_obs == 0] or list(self.tracks.values())
        victim = min(cands, key=lambda t: t.t_last)
        del self.tracks[victim.track_id]

    def due_reports(self, t: float) -> list[Track]:
        out = []
        for tr in self.tracks.values():
            qualified = tr.n_obs >= self.min_hits or tr.conf_max >= self.conf_single
            if not qualified:
                continue
            first = tr.reported_n_obs == 0
            improved = tr.n_obs > tr.reported_n_obs and t - tr.reported_t >= self.report_every_s
            sharper = tr.sigma_m < 0.7 * tr.reported_sigma
            if first or improved or sharper:
                tr.reported_n_obs = tr.n_obs
                tr.reported_sigma = tr.sigma_m
                tr.reported_t = t
                out.append(tr)
        return out


def _group(dets: list[FrameDetection], gate: float) -> list[tuple[EN, list[FrameDetection]]]:
    """Single-link clustering of one frame's detections within ``gate``."""
    groups: list[list[FrameDetection]] = []
    for d in dets:
        near = [g for g in groups if any(d.pos.dist(x.pos) <= gate for x in g)]
        if not near:
            groups.append([d])
            continue
        merged = [d]
        for g in near:
            merged += g
            groups.remove(g)
        groups.append(merged)
    out = []
    for g in groups:
        out.append((EN(sum(x.pos.e for x in g) / len(g), sum(x.pos.n for x in g) / len(g)), g))
    return out


def _separate_people(ds: list[FrameDetection], min_sep_m: float = 1.0) -> int:
    reps: list[EN] = []
    for d in ds:
        if all(d.pos.dist(r) > min_sep_m for r in reps):
            reps.append(d.pos)
    return len(reps)
