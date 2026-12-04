"""TAK output: put ROAREE's picture on ATAK, iTAK and WinTAK.

What operators see
  UAS 3 · DJI Mavic      every confirmed drone track: position, course, speed, how sure (ce),
                         which sensors see it. "(LOST)" while it coasts, removed when it drops.
  Node 1, Cam post-1,    every sensor, with its status ("DOWN", "HEARING", "SEES DRONE") in the name, so a
  Radar r1               dead node is visible on the map.
  Chaser chaser-1        the chaser drone, where it says it is, pointing where its camera points.
  ROAREE                 the C2 itself, at the site origin.
  chat                   "DRONE TRACKED: UAS 3 ..." to All Chat Rooms when a track is confirmed,
                         so phones buzz instead of someone having to watch the map.

Three ways out, any combination
  server    ROAREE acts as a small TAK server. Phones add a server at <this laptop's IP>
            port 8087 (TCP), or 8089 (SSL, with a data package from `roaree tak-certs`).
            Works for ATAK and iTAK. Phones connected to it also see each other.
  mesh      ATAK's mesh SA multicast, 239.2.3.1:6969. ATAK/WinTAK on the same Wi-Fi see it with
            no setup at all. (iTAK should use the server.)
  upstream  forward everything to a real TAK server (tcp://host:8087 or tls://host:8089).

The operator's TAK switch on the hand controller (tak_out) turns all of it off and on.
"""
from __future__ import annotations

import math
import socket
import ssl
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from urllib.parse import urlparse

MESH = "udp://239.2.3.1:6969"
TCP_PORT, TLS_PORT = 8087, 8089
UNKNOWN_HAE = 9999999.0  # CoT's "not known"

# MIL-STD-2525 type codes, as CoT uses them
UAS = {"unknown": "a-u-A-M-F-Q", "suspect": "a-s-A-M-F-Q", "hostile": "a-h-A-M-F-Q"}
FRIENDLY_UAS = "a-f-A-M-F-Q"
SENSOR = "a-f-G-E-S"
RADAR = "a-f-G-E-S-R"
C2 = "a-f-G-U-C"
DELETE = "t-x-d-d"
PING, PONG = "t-x-c-t", "t-x-c-t-r"

_STATUS_TAG = {"down": "DOWN", "off": "OFF"}
_ALERT_TAG = {"node": "HEARING", "camera": "SEES DRONE", "radar": "CONTACT"}


def iso(t: float) -> str:
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def event(uid: str, cot_type: str, lat: float, lon: float, *, now: float, stale_s: float,
          hae: float = UNKNOWN_HAE, ce: float = 9999999.0, le: float = 9999999.0, how: str = "m-g",
          callsign: str | None = None, remarks: str | None = None, course: float | None = None,
          speed: float | None = None, extra=None) -> bytes:
    """One CoT event. ElementTree does the escaping, so labels from the VLM can't break the XML."""
    ev = ET.Element("event", version="2.0", uid=uid, type=cot_type, how=how, time=iso(now), start=iso(now),
                    stale=iso(now + stale_s))
    ET.SubElement(ev, "point", lat=f"{lat:.7f}", lon=f"{lon:.7f}", hae=f"{hae:.1f}", ce=f"{ce:.1f}", le=f"{le:.1f}")
    det = ET.SubElement(ev, "detail")
    if callsign is not None:
        ET.SubElement(det, "contact", callsign=callsign)
    if course is not None:
        ET.SubElement(det, "track", course=f"{course % 360:.1f}", speed=f"{speed or 0.0:.2f}")
    if extra is not None:
        extra(det)
    if remarks is not None:
        ET.SubElement(det, "remarks").text = remarks
    return b'<?xml version="1.0" encoding="UTF-8" standalone="yes"?>' + ET.tostring(ev)


def delete_event(uid: str, *, now: float) -> bytes:
    def link(det):
        ET.SubElement(det, "link", uid=uid, relation="none", type="none")
        ET.SubElement(det, "__forcedelete")
    return event(f"{uid}-delete", DELETE, 0.0, 0.0, now=now, stale_s=20, how="h-g-i-g-o", extra=link)


def chat_event(sender_uid: str, sender: str, text: str, lat: float, lon: float, *, now: float) -> bytes:
    """A GeoChat message to All Chat Rooms (shows as a notification on ATAK and iTAK)."""
    room, msg_id = "All Chat Rooms", uuid.uuid4().hex

    def body(det):
        chat = ET.SubElement(det, "__chat", parent="RootContactGroup", groupOwner="false", messageId=msg_id,
                             chatroom=room, id=room, senderCallsign=sender)
        ET.SubElement(chat, "chatgrp", uid0=sender_uid, uid1=room, id=room)
        ET.SubElement(det, "link", uid=sender_uid, type=C2, relation="p-p")
        ET.SubElement(det, "remarks", source=f"BAO.F.ATAK.{sender_uid}", to=room, time=iso(now)).text = text
    return event(f"GeoChat.{sender_uid}.{room}.{msg_id}", "b-t-f", lat, lon, now=now, stale_s=86400,
                 how="h-g-i-g-o", extra=body)


def pong(now: float) -> bytes:
    return event("takPong", PONG, 0.0, 0.0, now=now, stale_s=20, how="h-g-i-g-o")


# ---------------------------------------------------------------------------------------------
# ROAREE's picture as CoT
# ---------------------------------------------------------------------------------------------
@dataclass
class TakConfig:
    affiliation: str = "unknown"  # what a confirmed drone track is drawn as: unknown | suspect | hostile
    ground_hae_m: float | None = None  # site ground height above the ellipsoid; None = altitude unknown in TAK
    chat: bool = True  # chat alert when a track is confirmed or lost
    prefix: str = "roaree"
    track_stale_s: float = 15.0
    sensor_stale_s: float = 90.0
    sensor_every_s: float = 10.0  # resend unchanged sensors this often (new phones, dropped packets)


@dataclass
class Item:
    uid: str
    xml: bytes
    kind: str  # track | sensor | c2
    key: tuple = ()  # what counts as "changed" for sensors


class Picture:
    """Turns hub state into CoT and works out what to send each cycle."""

    def __init__(self, hub, cfg: TakConfig | None = None):
        self.hub, self.cfg = hub, cfg or TakConfig()
        self.c2_uid = f"{self.cfg.prefix}-c2"
        self.current: dict[str, Item] = {}
        self._sent_at: dict[str, float] = {}
        self._sent_key: dict[str, tuple] = {}
        self._announced: dict[str, str] = {}  # designation -> "tracked" | "lost" | "dropped"

    def _hae(self, agl: float | None) -> float:
        if self.cfg.ground_hae_m is None or agl is None:
            return UNKNOWN_HAE
        return self.cfg.ground_hae_m + agl

    def build(self, now: float) -> tuple[dict[str, Item], list[bytes]]:
        """Everything that should be on the map right now, plus chat alerts that just became due."""
        from .ui import summary

        cfg, site = self.cfg, self.hub.base.site
        s = summary(self.hub, now)
        items: dict[str, Item] = {}
        chats: list[bytes] = []
        olat, olon = site.frame.to_ll(0.0, 0.0)

        # ROAREE itself
        items[self.c2_uid] = Item(self.c2_uid, event(
            self.c2_uid, C2, olat, olon, now=now, stale_s=cfg.sensor_stale_s, callsign="ROAREE",
            remarks=f"Silent Sentinel C2. {s['verdict']['title']}. {s['health']}"), "c2",
            (s["verdict"]["title"], s["health"]))

        # sensors
        for x in s["sensors"]:
            if x.get("e") is None or x.get("n") is None:
                continue
            lat, lon = site.frame.to_ll(x["e"], x["n"])
            kind = x["kind"]
            tag = _ALERT_TAG.get(kind) if x["status"] == "alert" else _STATUS_TAG.get(x["status"])
            course = x.get("yaw")
            if kind == "camera" and x["id"].startswith("cam-chaser"):
                cot_type, name, how = FRIENDLY_UAS, "Chaser " + x["id"][4:], "m-g"
            elif kind == "camera":
                cot_type, name, how = SENSOR, "Cam " + x["id"][4:], "h-e"
            elif kind == "radar":
                cot_type, name, how = RADAR, x["name"], "h-e"
            elif kind == "node":
                cot_type, name, how = SENSOR, x["name"], "h-e"
            else:
                continue
            if x.get("label"):
                name += f" · {x['label']}"
            if tag:
                name += f" ({tag})"
            uid = f"{cfg.prefix}-{x['id']}"
            items[uid] = Item(uid, event(uid, cot_type, lat, lon, now=now, stale_s=cfg.sensor_stale_s, how=how,
                                         ce=5.0, le=5.0, callsign=name, remarks=x["text"],
                                         course=course, speed=0.0 if course is not None else None),
                              "sensor", (name, x["text"], round(lat, 6), round(lon, 6), course))

        # drone tracks: confirmed only (a single report is a "possible drone", not worth a symbol)
        fused = {t["id"]: t for t in (self.hub.snap or [])}
        live_ids = set()
        for t in s["tracks"]:
            if not t["confirmed"]:
                continue
            key = t.get("designation") or f"track-{t['id']}"  # the marker follows the drone, not the tracker's number
            live_ids.add(key)
            lat, lon = site.frame.to_ll(t["e"], t["n"])
            name = (t.get("designation") or f"UAS (track {t['id']})") + (f" · {t['label']}" if t.get("label") else "")
            f = fused.get(t["id"], {})
            agl = f.get("alt_m", getattr(site, "drone_alt_m", None))
            seen = " + ".join(t["seen_by"]) if t["seen_by"] else "no sensor right now (estimating)"
            if not t["fresh"]:
                name += " (LOST)"
            rem = [f"Seen by {seen}.", f"Position ±{t['sigma_m']:.0f} m."]
            if t.get("first_seen_text"):
                rem.insert(0, f"First seen {t['first_seen_text']}" + (f", reacquired {t['reacquired']}x." if t.get("reacquired") else "."))
            if agl is not None:
                rem.append(f"Altitude ~{agl:.0f} m above ground.")
            if t.get("f0"):
                rem.append(f"Rotor {t['f0']:.0f} Hz.")
            if not t["fresh"]:
                rem.append(f"Last seen {t['last_s']:.0f} s ago; this is the last estimate.")
            if t.get("timeline"):
                rem.append("Timeline: " + " | ".join(f"{e['time']} {e['text']}" for e in t["timeline"][-6:]))
            moving = t["speed_mps"] >= 0.5 and "ve" in f
            course = math.degrees(math.atan2(f["ve"], f["vn"])) % 360 if moving else None
            uid = f"{cfg.prefix}-uas-{key.lower()}"
            items[uid] = Item(uid, event(uid, UAS[cfg.affiliation], lat, lon, now=now,
                                         stale_s=cfg.track_stale_s, how="m-f", hae=self._hae(agl),
                                         ce=max(2 * t["sigma_m"], 1.0), le=30.0 if agl is not None else 9999999.0,
                                         callsign=name, remarks=" ".join(rem), course=course,
                                         speed=t["speed_mps"] if course is not None else None), "track")
            if cfg.chat:
                state = "tracked" if t["fresh"] else "lost"
                before = self._announced.get(key)
                if before != state and not (state == "lost" and before is None):
                    self._announced[key] = state
                    if state == "tracked" and before in ("lost", "dropped"):
                        state = "regained" if before == "lost" else "reacquired"
                    chats.append(chat_event(self.c2_uid, "ROAREE", _alert(t, s, state), lat, lon, now=now))
        for key in list(self._announced):
            if key not in live_ids:  # dropped: remembered, so a comeback reads as reacquired
                self._announced[key] = "dropped"
        return items, chats

    def step(self, now: float) -> list[bytes]:
        """What to send this cycle: moved tracks, changed (or due) sensors, deletes, chat alerts."""
        items, out = self.build(now)
        for uid, it in items.items():
            if it.kind == "track" or self._sent_key.get(uid) != it.key or \
                    now - self._sent_at.get(uid, float("-inf")) >= self.cfg.sensor_every_s:
                out.append(it.xml)
                self._sent_at[uid], self._sent_key[uid] = now, it.key
        for uid, it in self.current.items():
            if uid not in items:  # a track dropped (or a sensor went away): take it off the map now
                out.append(delete_event(uid, now=now))
                self._sent_at.pop(uid, None)
                self._sent_key.pop(uid, None)
        self.current = items
        return out

    def snapshot(self) -> list[bytes]:
        """The whole current picture, for a phone that just connected."""
        return [it.xml for it in self.current.values()]


def _alert(t: dict, s: dict, state: str) -> str:
    name = (t.get("designation") or f"UAS (track {t['id']})") + (f" ({t['label']})" if t.get("label") else "")
    by = " + ".join(t["seen_by"]) or "fused estimate"
    if state == "regained":
        return f"CONTACT REGAINED: {name}, seen by {by}."
    if state == "reacquired":
        last = t["timeline"][-1]["text"] if t.get("timeline") else "Reacquired."
        return f"DRONE REACQUIRED: {name}. {last}"
    if state == "lost":
        return f"DRONE LOST: {name}, no sensor for {t['last_s']:.0f} s. Last estimate on the map."
    near = s.get("proximity")
    where = f", {near['dist_m']:.0f} m from node {near['node']}" if near and near.get("track") == t["id"] else ""
    move = f", moving {t['heading']} at {t['speed_mps']:.0f} m/s" if t.get("heading") else ", hovering"
    return f"DRONE TRACKED: {name}{where}{move}. Seen by {by}."


# ---------------------------------------------------------------------------------------------
# Transports
# ---------------------------------------------------------------------------------------------
def split_events(buf: bytes) -> tuple[list[bytes], bytes]:
    """Cut a TCP stream into whole <event>...</event> messages; return (events, leftover)."""
    out = []
    while True:
        end = buf.find(b"</event>")
        if end < 0:
            return out, buf[-1_000_000:]  # don't let a client that never closes an event eat memory
        start = buf.find(b"<event")
        if start < 0 or start > end:
            buf = buf[end + 8:]
            continue
        head = buf.rfind(b"<?xml", 0, start)
        out.append(buf[head if head >= 0 and buf[head:start].strip().endswith(b"?>") else start:end + 8])
        buf = buf[end + 8:]


def peek(xml: bytes) -> tuple[str, str, str | None]:
    """(uid, type, callsign) of an incoming event, or ("", "", None) if it isn't CoT."""
    try:
        ev = ET.fromstring(xml[xml.find(b"<event"):])
    except ET.ParseError:
        return "", "", None
    c = ev.find("detail/contact")
    return ev.get("uid", ""), ev.get("type", ""), c.get("callsign") if c is not None else None


@dataclass
class Client:
    sock: socket.socket
    addr: str
    secure: bool
    lock: threading.Lock = field(default_factory=threading.Lock)
    callsign: str | None = None
    uid: str | None = None
    connected_at: float = field(default_factory=time.time)
    last_rx: float = field(default_factory=time.time)

    @property
    def name(self) -> str:
        return f"{self.callsign or '?'} ({self.addr}{', SSL' if self.secure else ''})"

    def send(self, data: bytes) -> bool:
        try:
            with self.lock:
                self.sock.sendall(data)
            return True
        except (OSError, ssl.SSLError):
            return False


class TakServer:
    """A small TAK server: phones connect, get ROAREE's picture, and see each other.

    Plain TCP (8087) needs nothing on the phone but the address. SSL (8089) needs the
    certificates and data packages made by `roaree tak-certs`; only phones holding a client
    certificate signed by that CA can connect.
    """

    def __init__(self, host: str = "0.0.0.0", tcp_port: int | None = TCP_PORT, tls_port: int | None = None,
                 tls: ssl.SSLContext | None = None, on_connect=None, log=print):
        self.log, self.on_connect = log, on_connect
        self.clients: list[Client] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.listeners: list[tuple[socket.socket, ssl.SSLContext | None]] = []
        if tcp_port is not None:
            self.listeners.append((self._listen(host, tcp_port), None))
        if tls_port is not None:
            if tls is None:
                raise ValueError("SSL port needs certificates: run `roaree tak-certs` first")
            self.listeners.append((self._listen(host, tls_port), tls))
        self.ports = [s.getsockname()[1] for s, _ in self.listeners]
        self._threads: list[threading.Thread] = []

    @staticmethod
    def _listen(host: str, port: int) -> socket.socket:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((host, port))
        s.listen(16)
        s.settimeout(0.5)
        return s

    def start(self) -> "TakServer":
        for sock, ctx in self.listeners:
            t = threading.Thread(target=self._accept, args=(sock, ctx), daemon=True, name="tak-accept")
            t.start()
            self._threads.append(t)
        return self

    def close(self):
        self._stop.set()
        for s, _ in self.listeners:
            s.close()
        with self._lock:
            for c in self.clients:
                try:
                    c.sock.close()
                except OSError:
                    pass
            self.clients.clear()

    def _accept(self, lsock: socket.socket, ctx: ssl.SSLContext | None):
        while not self._stop.is_set():
            try:
                sock, addr = lsock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            threading.Thread(target=self._serve, args=(sock, addr[0], ctx), daemon=True, name="tak-client").start()

    def _serve(self, sock: socket.socket, addr: str, ctx: ssl.SSLContext | None):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        if ctx is not None:
            try:
                sock.settimeout(10)
                sock = ctx.wrap_socket(sock, server_side=True)
            except (ssl.SSLError, OSError) as e:
                self.log(f"tak: refused SSL connection from {addr} ({getattr(e, 'reason', None) or e})")
                sock.close()
                return
        sock.settimeout(1.0)
        c = Client(sock, addr, ctx is not None)
        with self._lock:
            self.clients.append(c)
        self.log(f"tak: phone connected from {addr}{' over SSL' if c.secure else ''}")
        if self.on_connect:
            for xml in self.on_connect():
                c.send(xml)
        buf = b""
        try:
            while not self._stop.is_set():
                try:
                    data = sock.recv(65536)
                except socket.timeout:
                    continue
                if not data:
                    break
                c.last_rx = time.time()
                events, buf = split_events(buf + data)
                for xml in events:
                    self._handle(c, xml)
        except (OSError, ssl.SSLError):
            pass
        finally:
            self._drop(c)

    def _handle(self, c: Client, xml: bytes):
        uid, typ, callsign = peek(xml)
        if not typ:
            return
        if typ == PING:
            c.send(pong(time.time()))
            return
        if callsign and typ.startswith("a-") and c.callsign is None and uid:
            c.callsign, c.uid = callsign, uid
            self.log(f"tak: {c.name} is on the map")
        self.relay(xml, exclude=c)  # phones see each other's positions, markers and chat

    def _drop(self, c: Client):
        with self._lock:
            if c in self.clients:
                self.clients.remove(c)
            else:
                return
        try:
            c.sock.close()
        except OSError:
            pass
        self.log(f"tak: {c.name} disconnected")

    def relay(self, xml: bytes, exclude: Client | None = None):
        with self._lock:
            targets = [c for c in self.clients if c is not exclude]
        for c in targets:
            if not c.send(xml):
                self._drop(c)

    def send(self, xml: bytes):
        self.relay(xml)


class UdpOut:
    """UDP to the ATAK mesh multicast group (default) or to one address."""

    def __init__(self, url: str = MESH, iface: str | None = None):
        u = urlparse(url if "://" in url else f"udp://{url}")
        self.addr = (u.hostname, u.port or 6969)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
        if iface:  # which network card multicast leaves on (Macs often pick the wrong one)
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface))

    def send(self, xml: bytes):
        try:
            self.sock.sendto(xml, self.addr)
        except OSError:
            pass

    def close(self):
        self.sock.close()


class Upstream:
    """Forward to a real TAK server, reconnecting as needed. tcp://host:8087 or tls://host:8089."""

    def __init__(self, url: str, tls: ssl.SSLContext | None = None, log=print, retry_s: float = 5.0):
        u = urlparse(url)
        if u.scheme not in ("tcp", "tls", "ssl"):
            raise ValueError(f"upstream must be tcp://host:port or tls://host:port, not {url}")
        self.url, self.host, self.port = url, u.hostname, u.port or (TLS_PORT if u.scheme != "tcp" else TCP_PORT)
        self.tls = tls if u.scheme != "tcp" else None
        if u.scheme != "tcp" and self.tls is None:
            raise ValueError("tls:// upstream needs a client certificate (--tak-upstream-cert)")
        self.log, self.retry_s = log, retry_s
        self.sock: socket.socket | None = None
        self._next_try = 0.0
        self._lock = threading.Lock()

    def _connect(self) -> bool:
        now = time.time()
        if now < self._next_try:
            return False
        self._next_try = now + self.retry_s
        try:
            s = socket.create_connection((self.host, self.port), timeout=3)
            if self.tls is not None:
                s = self.tls.wrap_socket(s, server_hostname=self.host)
            s.settimeout(3)
            self.sock = s
            self.log(f"tak: connected to upstream TAK server {self.url}")
            return True
        except (OSError, ssl.SSLError) as e:
            self.log(f"tak: upstream {self.url} unreachable ({e}); retrying every {self.retry_s:.0f} s")
            return False

    def send(self, xml: bytes):
        with self._lock:
            if self.sock is None and not self._connect():
                return
            try:
                self.sock.sendall(xml)
            except (OSError, ssl.SSLError):
                self.log(f"tak: lost upstream {self.url}")
                self.close()

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


class TakGateway:
    """Runs alongside the hub: each fusion cycle (at most `rate_hz`), send what changed."""

    def __init__(self, hub, cfg: TakConfig | None = None, outputs=(), server: TakServer | None = None,
                 rate_hz: float = 2.0, log=print):
        self.hub, self.log = hub, log
        self.picture = Picture(hub, cfg)
        self.server = server
        self.outputs = list(outputs) + ([server] if server else [])
        if server is not None:
            server.on_connect = self.picture.snapshot
        self.period = 1.0 / rate_hz
        self.enabled = lambda: getattr(getattr(hub, "operator", None), "tak_out", True)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="tak")
        self.sent = 0

    def start(self) -> "TakGateway":
        if self.server:
            self.server.start()
        self._thread.start()
        return self

    def close(self):
        self._stop.set()
        for o in self.outputs:
            o.close()

    def tick(self, now: float | None = None) -> int:
        now = time.time() if now is None else now
        if not self.enabled():
            return 0
        msgs = self.picture.step(now)
        for xml in msgs:
            for o in self.outputs:
                o.send(xml)
        self.sent += len(msgs)
        return len(msgs)

    def _run(self):
        seen = -1
        while not self._stop.is_set():
            t0 = time.time()
            seen = self.hub.wait_version(seen, self.period)
            try:
                self.tick()
            except Exception as e:  # a TAK problem must never take the C2 down
                self.log(f"tak: {e!r}")
            self._stop.wait(max(0.0, self.period - (time.time() - t0)))


def lan_ips() -> list[str]:
    """This machine's addresses a phone on the same Wi-Fi could reach (best guess first)."""
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.append(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in ips and not ip.startswith("127."):
                ips.append(ip)
    except OSError:
        pass
    return ips or ["<this laptop's IP>"]
