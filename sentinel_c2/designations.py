"""Track designations and per-track timelines, for operators.

The fusion tracker numbers its tracks 1, 2, 3... and starts again every run; a drone that drops out
and comes back gets a new number. Operators need a name that holds. The TrackBook gives every
confirmed drone:

  designation   UAS-007: a running count for the day (short to say on a radio). Keeps counting
                across ROAREE restarts (state file), starts again at 001 each local day.
  first seen    when any sensor first picked it up, local and Zulu: 14:02:11 (1902Z)
  timeline      what happened to it, in order: confirmed by which sensors, camera label, lost,
                reacquired, operator selected it.

Reacquisition: when a new track is confirmed within `reacquire_s` of a designated drone being
lost or dropped, close to where it was lost (allowing for how far it could have flown) and with a
compatible rotor tone, it gets the old designation back ("Reacquired after 40 s, 60 m from where
it was lost") instead of a new number.

Possible drones (a single report, not confirmed) get no designation: noise shouldn't use up numbers.
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass, field
from pathlib import Path

FRESH_S = 5.0  # same as the dashboard: a sensor "sees it now" if it updated the track this recently
PREFIX = "UAS"


def source_name(src: str) -> str:
    kind, _, name = src.partition(":")
    return {"acoustic": "microphones", "visual": f"camera {name}", "radar": f"radar {name}"}.get(kind, src)


def clock(t: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(t))


def zulu(t: float) -> str:
    return time.strftime("%H%MZ", time.gmtime(t))


@dataclass
class Record:
    designation: str
    first_seen: float  # when the fused track first appeared (before it was confirmed)
    fused_id: int | None
    e: float = 0.0
    n: float = 0.0
    f0: float | None = None
    label: str = ""
    fresh: bool = True
    lost_at: float | None = None  # when it went quiet (coasting) or dropped
    dropped: bool = False
    sensors: set = field(default_factory=set)
    timeline: list = field(default_factory=list)  # [(t, text)]
    reacquired: int = 0

    def note(self, t: float, text: str):
        self.timeline.append((t, text))
        del self.timeline[:-40]  # an operator scrolls a card, not an archive

    def view(self) -> dict:
        return dict(designation=self.designation, first_seen=self.first_seen,
                    first_seen_text=f"{clock(self.first_seen)} ({zulu(self.first_seen)})",
                    reacquired=self.reacquired,
                    timeline=[dict(t=t, time=clock(t), text=x) for t, x in self.timeline])


class TrackBook:
    def __init__(self, state_path: str | os.PathLike | None = None, reacquire_s: float = 180.0,
                 gate_m: float = 60.0, max_speed_mps: float = 15.0, f0_tol_hz: float = 8.0, log=print):
        self.state_path = Path(state_path).expanduser() if state_path else None
        self.reacquire_s, self.gate_m, self.max_speed, self.f0_tol = reacquire_s, gate_m, max_speed_mps, f0_tol_hz
        self.log = log
        self.by_fused: dict[int, Record] = {}  # live fused track id -> its record
        self.closed: list[Record] = []  # dropped, waiting to be reacquired
        self._first_seen: dict[int, float] = {}  # fused ids not yet confirmed
        self._selected: str | None = None
        self._day, self._next = self._load()

    # -- the daily counter ----------------------------------------------------------------
    def _load(self) -> tuple[str, int]:
        today = time.strftime("%Y-%m-%d")
        if self.state_path and self.state_path.exists():
            try:
                d = json.loads(self.state_path.read_text())
                if d.get("date") == today:
                    return today, int(d.get("next", 1))
            except (ValueError, OSError):
                pass
        return today, 1

    def _new_designation(self, now: float) -> str:
        today = time.strftime("%Y-%m-%d", time.localtime(now))
        if today != self._day:
            self._day, self._next = today, 1
        d = f"{PREFIX}-{self._next:03d}"
        self._next += 1
        if self.state_path:
            try:
                self.state_path.parent.mkdir(parents=True, exist_ok=True)
                self.state_path.write_text(json.dumps({"date": self._day, "next": self._next}))
            except OSError as e:
                self.log(f"designations: can't save the day's count ({e}); numbers may repeat after a restart")
        return d

    # -- each fusion cycle ----------------------------------------------------------------
    def update(self, snap: list[dict], now: float, selected: int | None = None):
        self.closed = [r for r in self.closed if now - r.lost_at <= self.reacquire_s]  # too long gone: a new name
        live = {}
        for tr in snap:
            fid = tr["id"]
            live[fid] = tr
            self._first_seen.setdefault(fid, now)
            fresh = any(now - t <= FRESH_S for t in (tr.get("source_times") or {}).values())
            rec = self.by_fused.get(fid)
            if rec is None:
                if not tr["confirmed"]:
                    continue
                rec = self._open(tr, now, fresh)
            self._advance(rec, tr, now, fresh)

        for fid in list(self.by_fused):  # fused tracks the tracker dropped
            if fid not in live:
                rec = self.by_fused.pop(fid)
                rec.fused_id, rec.dropped = None, True
                if rec.lost_at is None:
                    rec.lost_at = now
                rec.note(now, "Dropped: no sensor for too long. Will keep its name if it comes back.")
                self.closed.append(rec)
        for fid in list(self._first_seen):
            if fid not in live:
                del self._first_seen[fid]

        if selected is not None and selected in self.by_fused:
            rec = self.by_fused[selected]
            if self._selected != rec.designation:
                rec.note(now, "Operator selected it.")
        self._selected = self.by_fused[selected].designation if selected in self.by_fused else None

    def _open(self, tr: dict, now: float, fresh: bool) -> Record:
        fid = tr["id"]
        old = self._match(tr, now)
        if old is not None:
            gap = now - old.lost_at
            dist = math.hypot(tr["e"] - old.e, tr["n"] - old.n)
            self.closed.remove(old)
            old.fused_id, old.dropped, old.lost_at, old.fresh = fid, False, None, True
            old.reacquired += 1
            old.note(now, f"Reacquired after {gap:.0f} s, {dist:.0f} m from where it was lost"
                          f" (seen by {self._who(tr, now)}).")
            old.sensors |= {source_name(s) for s in tr.get("sources", [])}
            self.by_fused[fid] = old
            return old
        rec = Record(self._new_designation(now), self._first_seen.get(fid, now), fid, tr["e"], tr["n"], tr.get("f0"),
                     tr.get("label") or "", fresh)
        rec.sensors = {source_name(s) for s in tr.get("sources", [])}
        if rec.first_seen < now - 0.5:
            rec.note(rec.first_seen, "First picked up (one sensor, not yet confirmed).")
        tone = f", rotor {tr['f0']:.0f} Hz" if tr.get("f0") else ""
        rec.note(now, f"Confirmed: seen by {self._who(tr, now)}{tone}.")
        if rec.label:
            rec.note(now, f"Camera identifies it as: {rec.label}.")
        self.by_fused[fid] = rec
        return rec

    def _advance(self, rec: Record, tr: dict, now: float, fresh: bool):
        names = {source_name(s) for s in tr.get("sources", [])}
        for name in sorted(names - rec.sensors):
            rec.note(now, f"Now also seen by {name}.")
        rec.sensors |= names
        label = tr.get("label") or ""
        if label and label != rec.label:
            rec.note(now, f"Camera identifies it as: {label}.")
            rec.label = label
        if tr.get("f0"):
            rec.f0 = tr["f0"]
        if rec.fresh and not fresh:
            rec.lost_at = now
            rec.note(now, "Lost contact: no sensor sees it; showing the last estimate.")
        elif not rec.fresh and fresh:
            gap = now - (rec.lost_at or now)
            rec.lost_at = None
            rec.note(now, f"Contact regained after {gap:.0f} s (seen by {self._who(tr, now)}).")
        rec.fresh = fresh
        if fresh:  # remember where it really was, not where the tracker guesses it drifted to
            rec.e, rec.n = tr["e"], tr["n"]

    def _match(self, tr: dict, now: float) -> Record | None:
        best, best_d = None, float("inf")
        for r in self.closed:
            gap = now - r.lost_at
            d = math.hypot(tr["e"] - r.e, tr["n"] - r.n)
            if d > self.gate_m + self.max_speed * gap:
                continue
            if tr.get("f0") and r.f0 and abs(tr["f0"] - r.f0) > self.f0_tol:
                continue
            if tr.get("label") and r.label and tr["label"] != r.label:
                continue
            if d < best_d:
                best, best_d = r, d
        return best

    @staticmethod
    def _who(tr: dict, now: float) -> str:
        names = sorted(source_name(s) for s, t in (tr.get("source_times") or {}).items() if now - t <= FRESH_S)
        return " + ".join(names) or "sensors"

    # -- lookups --------------------------------------------------------------------------
    def designation(self, fused_id: int) -> str | None:
        r = self.by_fused.get(fused_id)
        return r.designation if r else None

    def record(self, fused_id: int) -> dict | None:
        r = self.by_fused.get(fused_id)
        return r.view() if r else None
