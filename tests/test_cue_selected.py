"""The operator's selected drone is marked in the cues sent to chasers."""
import json
import socket

from sentinel_c2.tracker_link import TrackerLink

from scenario import load_site


def test_selected_track_is_marked():
    from cuas.base import Base
    base = Base(load_site())
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(1.0)
    link = TrackerLink(base, cue_port=rx.getsockname()[1], static=["127.0.0.1"], broadcast=None)
    tr = dict(id=4, e=10.0, n=20.0, alt_m=30.0, sigma_m=5.0, ve=1.0, vn=0.0, f0=None, confirmed=True,
              sources=["radar:r1"], source_times={"radar:r1": 100.0})
    other = {**tr, "id": 5}
    assert link.push_cues([tr, other], now=100.5, selected=5) == 2
    got = {m["track_id"]: m for m in (json.loads(rx.recvfrom(4096)[0]) for _ in range(2))}
    assert got[5].get("selected") is True and "selected" not in got[4]
    rx.close()
