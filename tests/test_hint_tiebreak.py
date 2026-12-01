"""Pins down HintPolicy.step()'s tie-break when one node could vouch for either of
two camera-confirmed tracks: it currently picks whichever track is geometrically
closer, even if a farther track is the one that node actually heard before and the
closer one it has never heard at all.

This is a regression/characterization test, not a claim that the behavior is wrong.
It documents what sentinel_c2/hints.py does today (as of commit f8abb92) so that any
future change to this tie-break is a deliberate decision instead of an accident.
"""
from types import SimpleNamespace

from sentinel_c2.hints import HintConfig, HintPolicy


class FakeLock:
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


def _rig():
    """One node that heard a drone at f0=200 Hz, 90s ago, 500 m away (track 101).
    A second, different drone at f0=900 Hz is right next to the node, 10 m away
    (track 102), but the node has never heard it. Both tracks are confirmed by the
    camera right now.
    """
    now = 1_000_000.0

    node1 = SimpleNamespace(e=0.0, n=0.0)
    last_det = SimpleNamespace(t=now - 90.0, f0=200.0)
    ns1 = SimpleNamespace(detecting=False, last_seen=now - 1.0, last_det=last_det)

    track_heard_far = {"id": 101, "e": 500.0, "n": 0.0, "f0": 200.0, "confirmed": True, "sigma_m": 5.0}
    track_unheard_near = {"id": 102, "e": 10.0, "n": 0.0, "f0": 900.0, "confirmed": True, "sigma_m": 5.0}

    live_far = SimpleNamespace(sources={"visual:post-1": now - 0.5})
    live_near = SimpleNamespace(sources={"visual:post-1": now - 0.5})

    base = SimpleNamespace(
        lock=FakeLock(),
        tracker=SimpleNamespace(tracks={101: live_far, 102: live_near}),
        site=SimpleNamespace(nodes={1: node1}),
        nodes={1: ns1},
    )
    return base, now, [track_heard_far, track_unheard_near]


def test_closer_track_wins_the_hint_even_when_the_node_never_heard_it():
    base, now, snapshot = _rig()
    sent = []
    policy = HintPolicy(base, send=lambda p: sent.append(p) or True, cfg=HintConfig(), log=lambda *_: None)

    out = policy.step(snapshot, now=now)

    assert len(out) == 1, out
    hint = out[0]
    # Current behavior: node 1 is hinted about track 102 (near, 10 m, never heard),
    # not track 101 (the drone it actually lost 90s ago, 500 m away).
    assert hint.node_id == 1
    assert hint.track_id == 102
    assert hint.reason == "near"
