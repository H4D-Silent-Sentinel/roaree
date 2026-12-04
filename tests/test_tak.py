"""TAK output: what ends up on ATAK/iTAK, and the ways it gets there."""
import json
import socket
import ssl
import time
import xml.etree.ElementTree as ET
import zipfile

import pytest

from sentinel_c2.hub import Hub
from sentinel_c2.tak import (MESH, PING, TakConfig, TakGateway, TakServer, UdpOut, Upstream, chat_event,
                             event, split_events)

from scenario import DRONE_E, DRONE_N, camera_obs, detection, load_site, visual_msg


def make_hub():
    return Hub(load_site(), serial_port=None, visual_port=0, cue_port=0, broadcast=None, radar_port=0,
               operator_port=0, log=lambda *_: None)


def feed(hub, t0, t1, camera=True):
    for t in range(t0, t1):
        for nid in hub.base.site.nodes:
            hub.base.on_packet(detection(hub.base.site, nid, t * 10 + nid), float(t))
        if camera:
            hub.trackers.on_datagram(json.dumps(visual_msg(t, [camera_obs(hub.base.site)])).encode(), "10.0.0.9", now=t)
        hub.step(float(t) + 0.5)


def parse(xml: bytes) -> ET.Element:
    return ET.fromstring(xml[xml.find(b"<event"):])


def by_type(msgs, prefix):
    return [parse(m) for m in msgs if parse(m).get("type").startswith(prefix)]


class Collect:
    def __init__(self):
        self.msgs = []

    def send(self, xml):
        self.msgs.append(xml)

    def close(self):
        pass


def quiet(**kw):
    return dict(kw, log=lambda *_: None)


# --------------------------------------------------------------------------------------------
# the picture
# --------------------------------------------------------------------------------------------
def test_confirmed_drone_shows_where_fusion_puts_it():
    hub = make_hub()
    out = Collect()
    gw = TakGateway(hub, TakConfig(), [out], **quiet())
    feed(hub, 1000, 1010)
    gw.tick(1009.6)
    uas = by_type(out.msgs, "a-u-A-M-F-Q")
    assert len(uas) == 1
    ev = uas[0]
    pt = ev.find("point")
    site = hub.base.site
    e, n = site.frame.to_en(float(pt.get("lat")), float(pt.get("lon")))
    assert abs(e - DRONE_E) < 15 and abs(n - DRONE_N) < 15, (e, n)
    assert ev.find("detail/contact").get("callsign").startswith("UAS-001")
    assert ev.get("how") == "m-f"
    assert "camera post-1" in ev.find("detail/remarks").text
    assert float(pt.get("hae")) == 9999999.0  # no ground height given: altitude "unknown", not wrong
    hub.close()


def test_sensors_c2_and_chaser_are_on_the_map():
    hub = make_hub()
    site = hub.base.site
    lat, lon = site.frame.to_ll(30.0, -50.0)
    hub.trackers.on_datagram(json.dumps({"v": 1, "type": "visual", "src": "chaser-1", "t": 1000.0,
                                         "sensor": {"lat": lat, "lon": lon, "yaw_deg": 135.0}, "tracks": []}).encode(),
                             "10.0.0.20", now=1000.0)
    out = Collect()
    TakGateway(hub, TakConfig(), [out], **quiet()).tick(1000.5)
    names = {parse(m).find("detail/contact").get("callsign"): parse(m) for m in out.msgs}
    assert "ROAREE" in names and names["ROAREE"].get("type") == "a-f-G-U-C"
    assert "Node 1 · NE corner (OFF)" in names  # no receiver: shown as off (same words as the dashboard)
    chaser = next(v for k, v in names.items() if k.startswith("Chaser chaser-1"))
    assert chaser.get("type") == "a-f-A-M-F-Q" and chaser.find("detail/track").get("course") == "135.0"
    assert any(n.startswith("Cam post-1") for n in names)
    hub.close()


def test_affiliation_and_altitude_options():
    hub = make_hub()
    out = Collect()
    gw = TakGateway(hub, TakConfig(affiliation="hostile", ground_hae_m=-10.0), [out], **quiet())
    feed(hub, 1000, 1010)
    gw.tick(1009.6)
    ev = by_type(out.msgs, "a-h-A-M-F-Q")[0]
    assert abs(float(ev.find("point").get("hae")) - 30.0) < 15  # -10 m ground + ~40 m above it
    hub.close()


def test_labels_cannot_break_the_xml():
    xml = event("x", "a-u-A", 40.0, -73.0, now=1000.0, stale_s=10, callsign='UAS 1 · <b>"Mavic" & co',
                remarks="</remarks><event>")
    ev = parse(xml)
    assert ev.find("detail/contact").get("callsign") == 'UAS 1 · <b>"Mavic" & co'
    assert ev.find("detail/remarks").text == "</remarks><event>"


def test_what_is_sent_each_cycle():
    hub = make_hub()
    out = Collect()
    gw = TakGateway(hub, TakConfig(sensor_every_s=10), [out], **quiet())
    gw.tick(1000.0)
    first = len(out.msgs)
    assert first > 5  # ROAREE, nodes, cameras
    out.msgs.clear()
    gw.tick(1001.0)
    assert out.msgs == []  # nothing changed: sensors aren't repeated every cycle
    gw.tick(1010.5)
    assert len(out.msgs) == first  # ...but are refreshed for phones that just joined the mesh

    feed(hub, 1011, 1021)
    out.msgs.clear()
    gw.tick(1020.6)
    chats = by_type(out.msgs, "b-t-f")
    assert len(by_type(out.msgs, "a-u-A")) == 1 and len(chats) == 1
    assert chats[0].find("detail/remarks").text.startswith("DRONE TRACKED: UAS-001")
    out.msgs.clear()
    gw.tick(1021.0)
    assert len(by_type(out.msgs, "a-u-A")) == 1 and not by_type(out.msgs, "b-t-f")  # alert once, track every cycle

    for t in range(1021, 1100):  # drone gone: lost, then dropped
        hub.step(float(t))
        out.msgs.clear()
        gw.tick(float(t) + 0.1)
        lost = [m for m in by_type(out.msgs, "a-u-A") if "(LOST)" in m.find("detail/contact").get("callsign")]
        if lost:
            break
    assert lost, "track should show as LOST while it coasts"
    assert any("DRONE LOST" in c.find("detail/remarks").text for c in by_type(out.msgs, "b-t-f"))
    for t in range(t + 1, t + 200):
        hub.step(float(t))
        out.msgs.clear()
        gw.tick(float(t) + 0.1)
        dels = by_type(out.msgs, "t-x-d-d")
        if dels:
            break
    assert dels and dels[0].find("detail/link").get("uid").startswith("roaree-uas-")
    assert gw.picture.snapshot() and not any(b"roaree-uas-" in x for x in gw.picture.snapshot())
    hub.close()


def test_operator_tak_switch_stops_everything():
    hub = make_hub()
    out = Collect()
    gw = TakGateway(hub, TakConfig(), [out], **quiet())
    hub.operator.tak_out = False
    assert gw.tick(1000.0) == 0 and out.msgs == []
    hub.operator.tak_out = True
    assert gw.tick(1000.5) > 0
    hub.close()


def test_stream_is_cut_into_events():
    a = event("a", "a-f-G", 1, 2, now=1, stale_s=1)
    b = event("b", "a-f-G", 1, 2, now=1, stale_s=1)
    evs, rest = split_events(a + b[:40])
    assert evs == [a] and rest == b[:40]
    evs, rest = split_events(rest + b[40:])
    assert evs == [b] and rest == b""


# --------------------------------------------------------------------------------------------
# getting it to phones
# --------------------------------------------------------------------------------------------
class Phone:
    """Something that talks TCP like ATAK/iTAK does."""

    def __init__(self, port, ctx=None):
        s = socket.create_connection(("127.0.0.1", port), timeout=3)
        self.sock = ctx.wrap_socket(s) if ctx else s
        self.buf = b""

    def send(self, xml):
        self.sock.sendall(xml)

    def read_until(self, pred, timeout=3.0):
        got, end = [], time.time() + timeout
        self.sock.settimeout(0.2)
        while time.time() < end:
            try:
                data = self.sock.recv(65536)
            except socket.timeout:
                continue
            if not data:
                break
            evs, self.buf = split_events(self.buf + data)
            got += evs
            if pred(got):
                return got
        raise AssertionError(f"timed out; got {[parse(g).get('type') for g in got]}")

    def close(self):
        self.sock.close()


def has(typ_prefix, callsign=None):
    return lambda got: any(parse(g).get("type").startswith(typ_prefix) and
                           (callsign is None or (parse(g).find("detail/contact") is not None and
                                                 parse(g).find("detail/contact").get("callsign") == callsign))
                           for g in got)


def test_phones_connect_over_tcp_get_the_picture_and_see_each_other():
    hub = make_hub()
    server = TakServer("127.0.0.1", tcp_port=0, log=lambda *_: None)
    gw = TakGateway(hub, TakConfig(), [], server, **quiet()).start()
    feed(hub, 1000, 1010)
    gw.tick(1009.6)
    port = server.ports[0]
    alpha, bravo = Phone(port), Phone(port)
    alpha.read_until(has("a-u-A-M-F-Q"))  # the track is there the moment you connect
    bravo.read_until(has("a-f-G-U-C", "ROAREE"))
    alpha.send(event("ANDROID-alpha", "a-f-G-U-C", 40.808, -73.964, now=time.time(), stale_s=60, callsign="ALPHA"))
    bravo.read_until(has("a-f-G-U-C", "ALPHA"))  # phones see each other through ROAREE
    alpha.send(event("ANDROID-alpha", PING, 0, 0, now=time.time(), stale_s=10))
    alpha.read_until(has("t-x-c-t-r"))  # keep-alive answered, or ATAK drops the connection
    assert any(c.callsign == "ALPHA" for c in server.clients)
    alpha.send(chat_event("ANDROID-alpha", "ALPHA", "eyes on", 40.808, -73.964, now=time.time()))
    bravo.read_until(has("b-t-f"))
    alpha.close()
    bravo.close()
    gw.close()
    hub.close()


def test_ssl_needs_a_certificate_from_the_package(tmp_path):
    pytest.importorskip("cryptography")
    from cryptography.hazmat.primitives.serialization import pkcs12

    from sentinel_c2.tak_certs import client_context, make, server_context

    out = make(tmp_path / "tak", "127.0.0.1", ["alpha"], password="atakatak")
    pkg = out["packages"][0]
    with zipfile.ZipFile(pkg) as z:
        names = set(z.namelist())
        assert names == {"MANIFEST/manifest.xml", "cert/config.pref", "cert/truststore-roaree.p12", "cert/alpha.p12"}
        pref = z.read("cert/config.pref").decode()
        assert "127.0.0.1:8089:ssl" in pref and "cert/alpha.p12" in pref
        ET.fromstring(pref.split("\n", 1)[1])
        ET.fromstring(z.read("MANIFEST/manifest.xml"))
        key, cert, _ = pkcs12.load_key_and_certificates(z.read("cert/alpha.p12"), b"atakatak")
        assert key is not None and "alpha" in cert.subject.rfc4514_string()
        p12 = tmp_path / "alpha.p12"
        p12.write_bytes(z.read("cert/alpha.p12"))
        trust = tmp_path / "trust.p12"
        trust.write_bytes(z.read("cert/truststore-roaree.p12"))

    hub = make_hub()
    server = TakServer("127.0.0.1", tcp_port=None, tls_port=0, tls=server_context(tmp_path / "tak"),
                       log=lambda *_: None)
    gw = TakGateway(hub, TakConfig(), [], server, **quiet()).start()
    gw.tick(1000.0)
    phone = Phone(server.ports[0], client_context(str(p12), password="atakatak", ca=str(trust)))
    phone.read_until(has("a-f-G-U-C", "ROAREE"))
    phone.close()

    stranger = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    stranger.check_hostname, stranger.verify_mode = False, ssl.CERT_NONE
    with pytest.raises((ssl.SSLError, ConnectionError, OSError, AssertionError)):
        p = Phone(server.ports[0], stranger)  # no client certificate: refused
        p.read_until(has("a-f-G-U-C"), timeout=1.5)

    # re-running keeps the CA, so packages already on phones still work
    again = make(tmp_path / "tak", "127.0.0.1", ["bravo"], password="atakatak")
    assert (tmp_path / "tak" / "clients" / "alpha.p12").exists() and len(again["packages"]) == 1
    phone = Phone(server.ports[0], client_context(str(p12), password="atakatak", ca=str(trust)))
    phone.read_until(has("a-f-G-U-C", "ROAREE"))
    phone.close()
    gw.close()
    hub.close()


def test_forward_to_a_real_tak_server_and_over_udp():
    hub = make_hub()
    real = TakServer("127.0.0.1", tcp_port=0, log=lambda *_: None).start()  # stands in for a TAK server
    watcher = Phone(real.ports[0])
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(3)
    up = Upstream(f"tcp://127.0.0.1:{real.ports[0]}", log=lambda *_: None)
    gw = TakGateway(hub, TakConfig(), [up, UdpOut(f"udp://127.0.0.1:{rx.getsockname()[1]}")], **quiet())
    time.sleep(0.2)
    gw.tick(1000.0)
    watcher.read_until(has("a-f-G-U-C", "ROAREE"))
    assert b"<event" in rx.recv(65536)
    assert UdpOut(MESH).addr == ("239.2.3.1", 6969)
    watcher.close()
    real.close()
    gw.close()
    hub.close()
