"""Operators' names for drones (UAS-007), reacquisition, and per-track timelines."""
import json
import socket
import time
import xml.etree.ElementTree as ET

from sentinel_c2.designations import TrackBook
from sentinel_c2.tak import TakConfig, TakGateway
from sentinel_c2.ui import summary

from test_tak import Collect, feed, make_hub, parse


def trk(fid, e=0.0, n=0.0, confirmed=True, t=0.0, f0=None, label="", sources=("visual:post-1",)):
    return dict(id=fid, e=e, n=n, confirmed=confirmed, f0=f0, label=label, sources=list(sources),
                source_times={s: t for s in sources})


def test_confirmed_drones_get_running_names_and_noise_uses_none():
    book = TrackBook()
    book.update([trk(1, confirmed=False, t=100)], 100.0)
    assert book.designation(1) is None  # one report: a possible drone, no number used up
    book.update([trk(1, t=101), trk(2, 500, 500, t=101)], 101.0)
    assert (book.designation(1), book.designation(2)) == ("UAS-001", "UAS-002")
    rec = book.record(1)
    assert rec["first_seen"] == 100.0 and "(" in rec["first_seen_text"] and rec["first_seen_text"].endswith("Z)")
    texts = [e["text"] for e in rec["timeline"]]
    assert texts[0].startswith("First picked up") and texts[1].startswith("Confirmed: seen by camera post-1")


def test_the_days_count_survives_a_restart(tmp_path):
    state = tmp_path / "designations.json"
    a = TrackBook(state)
    now = time.time()
    a.update([trk(1, t=now), trk(2, 900, 900, t=now)], now)
    b = TrackBook(state)  # ROAREE restarted
    b.update([trk(1, t=now)], now)
    assert b.designation(1) == "UAS-003"
    state.write_text(json.dumps({"date": "1999-01-01", "next": 42}))  # yesterday's count
    assert TrackBook(state)._next == 1


def test_same_drone_coming_back_keeps_its_name_and_a_different_one_does_not():
    book = TrackBook()
    book.update([trk(1, 0, 0, t=100, f0=200.0)], 100.0)
    book.update([trk(1, 10, 0, t=110, f0=200.0)], 110.0)
    book.update([], 120.0)  # tracker dropped it
    assert book.designation(1) is None and book.closed[0].designation == "UAS-001"

    book.update([trk(7, 60, 0, t=160, f0=201.0)], 160.0)  # 40 s later, 50 m on, same rotor tone
    assert book.designation(7) == "UAS-001"
    last = book.record(7)["timeline"][-1]["text"]
    assert last.startswith("Reacquired after 40 s, 50 m from where it was lost")
    assert book.record(7)["reacquired"] == 1

    book.update([trk(7, 60, 0, t=160, f0=201.0), trk(8, 2000, 0, t=170)], 170.0)  # far away: someone else
    assert book.designation(8) == "UAS-002"
    book.update([trk(7, 60, 0, t=180, f0=201.0)], 180.0)
    book.update([trk(9, 0, 0, t=190, f0=260.0)], 190.0)  # right place, wrong rotor: a different drone
    assert book.designation(9) == "UAS-003"
    book.update([], 600.0)
    book.update([trk(10, 60, 0, t=1000)], 1000.0)  # too long gone: new name
    assert book.designation(10) == "UAS-004"


def test_timeline_follows_what_happens():
    book = TrackBook()
    book.update([trk(1, t=100)], 100.0)
    book.update([trk(1, t=101, label="quadcopter", sources=("visual:post-1", "acoustic"))], 101.0)
    book.update([trk(1, t=101, label="quadcopter")], 110.0)  # nobody for 9 s
    book.update([trk(1, t=115, label="quadcopter")], 115.0)
    book.update([trk(1, t=116, label="quadcopter")], 116.0, selected=1)
    book.update([trk(1, t=117, label="quadcopter")], 117.0, selected=1)  # still selected: noted once
    texts = [e["text"] for e in book.record(1)["timeline"]]
    assert "Now also seen by microphones." in texts
    assert "Camera identifies it as: quadcopter." in texts
    assert any(x.startswith("Lost contact") for x in texts)
    assert any(x.startswith("Contact regained after 5 s") for x in texts)
    assert texts.count("Operator selected it.") == 1


def test_through_the_real_c2_dashboard_cues_and_tak():
    hub = make_hub()
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(0.2)
    hub.trackers.cue_port = rx.getsockname()[1]
    hub.trackers.static = ["127.0.0.1"]
    out = Collect()
    gw = TakGateway(hub, TakConfig(), [out], log=lambda *_: None)

    feed(hub, 1000, 1010)
    gw.tick(1009.6)
    hub.events.observe(summary(hub, 1009.6), [])
    s = summary(hub, 1009.6)
    t = next(x for x in s["tracks"] if x["confirmed"])
    assert t["designation"] == "UAS-001" and t["name"] == "UAS-001" and t["timeline"]
    assert s["verdict"]["text"].startswith("UAS-001")
    first_uid = next(parse(m).get("uid") for m in out.msgs if parse(m).get("type").startswith("a-u-A"))
    assert first_uid == "roaree-uas-uas-001"

    cues = []
    while True:
        try:
            cues.append(json.loads(rx.recvfrom(4096)[0]))
        except socket.timeout:
            break
    assert any(c.get("designation") == "UAS-001" for c in cues)

    # it goes quiet until the tracker drops it, then comes back at the same spot
    t_ = 1010
    while any(x["id"] for x in hub.base.tracker.snapshot(t_)) and t_ < 1400:
        hub.step(float(t_))
        hub.events.observe(summary(hub, float(t_)), [])
        gw.tick(float(t_) + 0.1)
        t_ += 1
    assert hub.book.closed and hub.book.closed[0].designation == "UAS-001"
    out.msgs.clear()
    feed(hub, t_, t_ + 10)
    gw.tick(t_ + 9.6)
    hub.events.observe(summary(hub, t_ + 9.6), [])
    s = summary(hub, t_ + 9.6)
    t = next(x for x in s["tracks"] if x["confirmed"])
    assert t["designation"] == "UAS-001" and t["reacquired"] == 1
    texts = [e["text"] for e in hub.events.items]
    assert any(x.startswith("UAS-001 reacquired") for x in texts), texts[:6]
    assert any(x.startswith("UAS-001 dropped") for x in texts)
    uids = {parse(m).get("uid") for m in out.msgs if parse(m).get("type").startswith("a-u-A")}
    assert uids == {first_uid}  # same marker on the phone, not a new one
    chats = [parse(m).find("detail/remarks").text for m in out.msgs if parse(m).get("type") == "b-t-f"]
    assert any(c.startswith("DRONE REACQUIRED: UAS-001") for c in chats), chats
    rx.close()
    hub.close()
