"""The C2 half of the full-system demo: the real ROAREE hub and dashboard, with simulated
base sensors that all sense one target flying through a street grid.

  python -m sentinel_c2.city_demo --world ../Visual-Tracker/sim_out/world.json

The world file (written by Visual-Tracker's `scripts/sitl/view.py --demo`) holds the
buildings, where the sensors stand, and the frame. The target's true position arrives on
udp/47030 from that same process, which also flies the chaser's camera, so the C2's
sensors and the chaser see one and the same drone through the same buildings.

  - acoustic nodes -> a fake ESP32 receiver on a virtual serial port (real LoRa packet
                      format). Loudness falls with distance, and each building between the
                      node and the drone takes BUILDING_DB off; a landed drone is silent.
  - radar-1        -> the fake radar's detection model on the base's roof; a building in
                      the line of sight hides the drone (no shadow sectors needed)
  - post-1         -> the camera post on the base corner: sees the drone in line of sight
                      within 150 m

The chaser connects as itself (chaser-1, real reports over udp/47010) and gets cues back.
Nothing is transmitted over the air. The numbers are stand-ins to exercise the pipeline,
not predictions of field performance.
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import tempfile
import threading
import time

import numpy as np

TRUTH_PORT = 47030
BUILDING_DB = 6.0  # sound lost per building in the way (diffraction over/around it); a rough stand-in


def blocked(p, q, boxes) -> bool:
    """Whether the straight line p -> q (e, n, up) passes through any box [x0, y0, x1, y1, h]."""
    for x0, y0, x1, y1, h in boxes:
        lo, hi = 0.0, 1.0
        for a, d, b0, b1 in ((p[0], q[0] - p[0], x0, x1), (p[1], q[1] - p[1], y0, y1), (p[2], q[2] - p[2], 0.0, h)):
            if abs(d) < 1e-9:
                if not (b0 <= a <= b1):
                    break
                continue
            t0, t1 = (b0 - a) / d, (b1 - a) / d
            lo, hi = max(lo, min(t0, t1)), min(hi, max(t0, t1))
            if lo > hi:
                break
        else:
            return True
    return False


def crossed(p, q, boxes) -> int:
    """How many buildings the line p -> q passes through."""
    return sum(blocked(p, q, [b]) for b in boxes)


def site_from_world(world: dict) -> dict:
    """A sentinel site file for the world's sensors."""
    from cuas.geo import LocalFrame
    fr = LocalFrame(*world["origin"])
    nodes = []
    for nd in world["nodes"]:
        lat, lon = fr.to_ll(nd["e"], nd["n"])
        nodes.append({"id": nd["id"], "label": f"Corner {nd['id']}", "lat": lat, "lon": lon, "height_m": nd["height_m"]})
    post = world["post"]
    plat, plon = fr.to_ll(post["e"], post["n"])
    return {"name": world.get("name", "Full-system demo"), "origin": world["origin"],
            "drone_alt_m": world.get("cruise_alt_m", 25),  # the height the loudness fix assumes
            "nodes": nodes,
            "cameras": [{"id": post["id"], "label": "Camera post, base corner", "lat": plat, "lon": plon,
                         "height_m": post["height_m"]},
                        {"id": "chaser-1", "label": "Chaser drone (ArduPilot simulator)"}]}


class Truth:
    """The target's true position, from the world process."""

    def __init__(self, port: int = TRUTH_PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.last: dict | None = None
        self.at = 0.0
        threading.Thread(target=self._rx, daemon=True, name="truth").start()

    def _rx(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
                m = json.loads(data)
            except (OSError, ValueError):
                continue
            if m.get("type") == "truth":
                self.last, self.at = m, time.time()

    def now(self) -> dict | None:
        return self.last if self.last and time.time() - self.at < 2.0 else None


class _RadarTarget:
    """What the fake radar's model asks of a drone: position now (None if hidden) and altitude."""

    def __init__(self):
        self.p = None
        self.alt = 0.0
        self.v = (0.0, 0.0)
        self.t = 0.0

    def pos(self, t):
        if self.p is None:
            return None
        dt = t - self.t
        return self.p[0] + self.v[0] * dt, self.p[1] + self.v[1] * dt


def run_sensors(world: dict, site, rx, truth: Truth, visual_port: int, radar_port: int, stop: threading.Event,
                hub=None, seed: int = 0):
    from cuas.packet import FLAG_CONFIRMED, Packet, PktType
    from cuas.visual import make_visual

    from .fake_radar import FakeRadar, RadarModel
    from .radar import make_radar

    rng = np.random.default_rng(seed)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    boxes = world["boxes"]
    r = world["radar"]
    model = RadarModel(e=r["e"], n=r["n"], alt_m=r["height_m"], max_range_m=1500.0)
    rt = _RadarTarget()
    radar = FakeRadar(model, [rt], rng)
    rlat, rlon = site.frame.to_ll(r["e"], r["n"])
    rsensor = {"lat": rlat, "lon": rlon, "alt_m": r["height_m"], "max_range_m": model.max_range_m, "scan_s": 0.5,
               "shadows": []}
    post = world["post"]
    nodes = {nd["id"]: nd for nd in world["nodes"]}
    detecting = {i: False for i in nodes}
    seq = {i: 0 for i in nodes}
    next_rep = {i: 0.0 for i in nodes}
    next_hb = {i: 0.0 for i in nodes}
    floor_db, margin_db, source_db, f0 = 35.0, 8.0, 85.0, 200.0
    t0 = time.time()
    next_scan = next_cam = 0.0
    while not stop.is_set():
        time.sleep(0.05)
        t = time.time() - t0
        tr = truth.now()
        p = None if tr is None else (tr["e"], tr["n"], tr["u"])
        flying = p is not None and not tr.get("landed") and p[2] > 1.0
        if hub is not None:
            hub.truth = None if p is None else {"e": p[0], "n": p[1], "u": p[2], "landed": bool(tr.get("landed"))}

        # acoustic nodes, each on its own report clock (firmware REPORT_MS = 500)
        for nid, nd in nodes.items():
            pkt, heard, L = None, False, None
            if flying:
                q = (nd["e"], nd["n"], nd["height_m"])
                dist = max(1.0, math.dist(p, q))
                L = source_db - 20 * math.log10(dist) - 0.005 * dist - BUILDING_DB * crossed(q, p, boxes)
                heard = L > floor_db + margin_db
            if heard and (t >= next_rep[nid] or not detecting[nid]):
                pkt = Packet(PktType.DETECTION, nid, flags=FLAG_CONFIRMED, f0_hz=f0 + rng.normal(0, 1),
                             level_db=L + rng.normal(0, 3.0), score_db=12, n_harm=8, confidence=70, floor_db=floor_db)
                next_rep[nid] = t + 0.5 + rng.uniform(0, 0.1)
            elif detecting[nid] and not heard:
                pkt = Packet(PktType.LOST, nid, floor_db=floor_db)
            elif t >= next_hb[nid]:
                pkt = Packet(PktType.HEARTBEAT, nid, floor_db=floor_db)
                next_hb[nid] = t + 30
            detecting[nid] = heard
            if pkt is not None:
                pkt.seq, pkt.uptime_ms = seq[nid], int(t * 1000)
                seq[nid] += 1
                if rng.random() >= 0.05:  # LoRa packet loss
                    rx.write(f"PKT {-60 - 20 * rng.random():.0f} 9.0 {pkt.encode().hex()}\n")

        # radar on the roof, a scan every 0.5 s
        if t >= next_scan:
            los = flying and not blocked((r["e"], r["n"], r["height_m"]), p, boxes)
            rt.p, rt.alt, rt.t = ((p[0], p[1]) if los else None), (p[2] if p else 0.0), next_scan
            rt.v = (tr["ve"], tr["vn"]) if tr else (0.0, 0.0)
            plots, _ = radar.scan(next_scan, 0.5)
            sock.sendto(make_radar("radar-1", time.time(), rsensor, plots), ("127.0.0.1", radar_port))
            next_scan += 0.5

        # camera post: once a second, a sighting or a heartbeat
        if t >= next_cam:
            next_cam += 1.0
            tracks = []
            q = (post["e"], post["n"], post["height_m"])
            if flying and math.hypot(p[0] - q[0], p[1] - q[1]) <= 150 and not blocked(q, p, boxes):
                gr = math.hypot(p[0] - q[0], p[1] - q[1])
                az = (math.degrees(math.atan2(p[0] - q[0], p[1] - q[1])) + rng.normal(0, 0.7)) % 360
                el = math.degrees(math.atan2(p[2] - q[2], gr))
                tracks.append({"id": 1, "az_deg": round(az, 2), "el_deg": round(el, 2), "az_sigma_deg": 1.0,
                               "conf": 0.8, "class": "drone", "label": "quadcopter"})
            sensor = {} if tracks else {"yaw_deg": 0, "pitch_deg": 0, "hfov_deg": 60, "vfov_deg": 45}
            sock.sendto(make_visual(post["id"], time.time(), sensor, tracks), ("127.0.0.1", visual_port))


def main(argv=None):
    from cuas.config import Site

    from .__main__ import open_window
    from .demo import FakeReceiver
    from .hub import Hub
    from .ui import serve

    ap = argparse.ArgumentParser(prog="sentinel_c2.city_demo", description=__doc__.splitlines()[0])
    ap.add_argument("--world", required=True, help="world.json from Visual-Tracker's view.py --demo")
    ap.add_argument("--ui-port", type=int, default=8090)
    ap.add_argument("--truth-port", type=int, default=TRUTH_PORT)
    ap.add_argument("--visual-port", type=int, default=47010, help="where cameras and chasers report")
    ap.add_argument("--cue-port", type=int, default=47011, help="where chasers listen for cues")
    ap.add_argument("--radar-port", type=int, default=47012)
    ap.add_argument("--operator-port", type=int, default=47013, help="hand controller (tango run)")
    ap.add_argument("--no-open", action="store_true", help="don't open a window")
    ap.add_argument("--cot", nargs="?", const="udp://239.2.3.1:6969", help="also send CoT to TAK")
    a = ap.parse_args(argv)

    world = json.loads(open(a.world).read())
    site_file = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
    json.dump(site_from_world(world), site_file)
    site_file.close()
    site = Site.load(site_file.name)
    rx = FakeReceiver()
    hub = Hub(site, serial_port=rx.path, broadcast=None, visual_port=a.visual_port, cue_port=a.cue_port,
              radar_port=a.radar_port, operator_port=a.operator_port,
              log=lambda m: print(time.strftime("%H:%M:%S"), m, flush=True))
    hub.buildings = world["boxes"]
    hub.truth = None
    if a.cot:  # same wiring as the live C2: confirmed tracks to TAK, the hand controller can mute it
        from cuas.cot import CotSender
        cot, op = CotSender(a.cot), hub.operator
        hub.base.on_track.append(lambda tr: op.tak_out and tr["confirmed"] and cot.track(tr, site.frame))
        hub.base.on_node.append(lambda node, s: op.tak_out and node and cot.node(node, s))
        print(f"cot: sending to {a.cot}")
    hub.start()
    serve(hub, port=a.ui_port)
    truth = Truth(a.truth_port)
    stop = threading.Event()
    threading.Thread(target=run_sensors, daemon=True, name="sensors", args=(
        world, site, rx, truth, hub.trackers.visual_port, hub.radar.port, stop, hub)).start()
    url = f"http://127.0.0.1:{a.ui_port}"
    print(f"city demo C2: dashboard {url} · radar {url}/radar · waiting for the world on udp/{a.truth_port}",
          flush=True)
    if not a.no_open:
        open_window(url)
    try:
        hub.run_forever(1.0)
    except KeyboardInterrupt:
        stop.set()
        hub.close()


if __name__ == "__main__":
    main()
