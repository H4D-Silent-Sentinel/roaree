"""ROAREE (Silent Sentinel C2): collection point between the ESP32 acoustic nodes and the Visual-Trackers.

  python -m sentinel_c2 --site sites/x.json --serial /dev/cu.usbserial-XXXX [--tracker 192.168.1.30] [--map] [--cot]
  python -m sentinel_c2 ports           # list serial ports (find the base receiver ESP32)
  python -m sentinel_c2 tak-certs --host <laptop IP> --user alpha   # SSL data packages for TAK phones
"""
from __future__ import annotations

import argparse
import sys
import time
from types import SimpleNamespace


def cmd_run(a):
    from cuas.config import Site

    from .hub import Hub

    site = Site.load(a.site)
    hub = Hub(site, a.serial, a.tracker, a.visual_port, a.cue_port,
              broadcast=None if a.no_broadcast else a.broadcast, hints_enabled=not a.no_hints,
              radar_port=None if a.no_radar else a.radar_port,
              operator_port=None if a.no_operator else a.operator_port, record_path=a.record,
              designations_state=None if a.designations_file == "none" else a.designations_file)
    if a.map:
        from cuas.__main__ import _outputs
        _outputs(SimpleNamespace(map=a.map, map_port=a.map_port, cot=None), hub.base)
    tak = start_tak(a, hub) if (a.tak or a.cot or a.tak_upstream) else None
    hub.start()
    if a.ui:
        from .ui import TrackerControl, _find_visual_tracker, serve
        serve(hub, host=a.ui_host, port=a.ui_port,
              tracker=TrackerControl(a.visual_tracker or _find_visual_tracker(), url=a.tracker_url))
        if a.open:
            open_window(f"http://127.0.0.1:{a.ui_port}")
    print(f"ROAREE up: {len(site.nodes)} nodes, ESP32 {'on ' + a.serial if a.serial else 'off'}, "
          f"trackers {a.tracker or 'auto'}. Ctrl-C to stop.", flush=True)

    def show(out):
        st, snap = out["status"], out["snap"]
        peers = hub.trackers.check_health()
        trk = ", ".join(f"{p.src}{'' if p.up else '(DOWN)'}" for p in peers) or "none yet"
        tracks = " | ".join(f"{t.get('designation') or 'T' + str(t['id'])} ±{t['sigma_m']:.0f}m {'/'.join(t['sources'])}"
                            for t in snap if t["confirmed"]) or "no tracks"
        rad = ", ".join(f"{k}{'' if up else '(DOWN)'}" for k, up in st["radars"].items()) or "none"
        print(f"{time.strftime('%H:%M:%S')} esp32 {st['esp32']} nodes {st['nodes_online']}/{st['nodes_total']} "
              f"trackers [{trk}] radars [{rad}]  {tracks}", flush=True)

    try:
        hub.run_forever(1.0, show)
    except KeyboardInterrupt:
        if tak:
            tak.close()
        hub.close()


def start_tak(a, hub):
    """TAK output (see sentinel_c2/tak.py). The hand controller's TAK switch turns it off and on."""
    from .tak import MESH, TakConfig, TakGateway, TakServer, UdpOut, Upstream, lan_ips

    cfg = TakConfig(affiliation=a.tak_affiliation, ground_hae_m=a.tak_ground_hae, chat=not a.tak_no_chat)
    outputs, server = [], None
    if a.tak:
        tls = None
        if a.tak_ssl:
            from .tak_certs import server_context
            tls = server_context(a.tak_certs)
        server = TakServer(a.tak_host, tcp_port=None if a.tak_ssl_only else a.tak_port,
                           tls_port=a.tak_ssl_port if a.tak_ssl else None, tls=tls)
        if not a.tak_no_mesh:
            outputs.append(UdpOut(MESH, a.tak_mesh_iface))
    if a.cot:
        outputs.append(UdpOut(a.cot, a.tak_mesh_iface))
    if a.tak_upstream:
        ctx = None
        if not a.tak_upstream.startswith("tcp://"):
            from .tak_certs import client_context
            ctx = client_context(a.tak_upstream_cert, a.tak_upstream_key, a.tak_upstream_password,
                                 a.tak_upstream_ca)
        outputs.append(Upstream(a.tak_upstream, ctx))
    gw = TakGateway(hub, cfg, outputs, server).start()
    ip = lan_ips()[0]
    if server:
        if not a.tak_ssl_only:
            print(f"tak: phones add a TAK server {ip} port {a.tak_port}, protocol TCP (no SSL)")
        if a.tak_ssl:
            print(f"tak: SSL on {ip}:{a.tak_ssl_port}; give each phone its package from {a.tak_certs}/packages/")
    for o in outputs:
        if isinstance(o, UdpOut):
            print(f"tak: CoT over UDP to {o.addr[0]}:{o.addr[1]}" + (" (ATAK mesh)" if o.addr == ("239.2.3.1", 6969) else ""))
        elif isinstance(o, Upstream):
            print(f"tak: forwarding to TAK server {o.url}")
    return gw


def add_tak_args(ap):
    ap.add_argument("--cot", nargs="?", const="udp://239.2.3.1:6969",
                    help="send CoT over UDP only (default: ATAK mesh multicast); --tak does more")
    tak = ap.add_argument_group("TAK (ATAK / iTAK / WinTAK), see sentinel_c2/tak.py")
    tak.add_argument("--tak", action="store_true",
                     help="be a TAK server phones connect to (TCP 8087) and send to the ATAK mesh")
    tak.add_argument("--tak-port", type=int, default=8087)
    tak.add_argument("--tak-host", default="0.0.0.0", help="interface the TAK server listens on")
    tak.add_argument("--tak-ssl", action="store_true", help="also serve SSL on 8089 (run `tak-certs` first)")
    tak.add_argument("--tak-ssl-only", action="store_true", help="with --tak-ssl: no plain TCP port")
    tak.add_argument("--tak-ssl-port", type=int, default=8089)
    tak.add_argument("--tak-certs", default="tak-certs", help="folder made by `tak-certs`")
    tak.add_argument("--tak-no-mesh", action="store_true", help="don't send to the ATAK mesh multicast group")
    tak.add_argument("--tak-mesh-iface", help="this laptop's IP on the network the phones are on (multicast)")
    tak.add_argument("--tak-upstream", help="also forward to a TAK server: tcp://host:8087 or tls://host:8089")
    tak.add_argument("--tak-upstream-cert", help="for tls://: client certificate, .p12 or PEM")
    tak.add_argument("--tak-upstream-key", help="for a PEM --tak-upstream-cert: its key")
    tak.add_argument("--tak-upstream-password", help="for a .p12 --tak-upstream-cert")
    tak.add_argument("--tak-upstream-ca", help="for tls://: the server's trust store (.p12 or PEM)")
    tak.add_argument("--tak-affiliation", choices=["unknown", "suspect", "hostile"], default="unknown",
                     help="how a confirmed drone is drawn (default unknown, yellow)")
    tak.add_argument("--tak-ground-hae", type=float,
                     help="site ground height above the WGS84 ellipsoid, m (else TAK shows altitude unknown)")
    tak.add_argument("--tak-no-chat", action="store_true", help="no chat alert when a drone is tracked or lost")


def cmd_tak_certs(argv):
    from .tak import lan_ips
    from .tak_certs import DEFAULT_DIR, DEFAULT_PASSWORD, make

    ap = argparse.ArgumentParser(prog="sentinel_c2 tak-certs",
                                 description="Certificates and phone data packages for ROAREE's SSL TAK port.")
    ap.add_argument("--host", help=f"address phones use to reach this laptop (default: {lan_ips()[0]})")
    ap.add_argument("--also", action="append", default=[], help="another address the laptop may have (repeatable)")
    ap.add_argument("--user", action="append", help="one per operator phone (repeatable; default operator1)")
    ap.add_argument("--port", type=int, default=8089)
    ap.add_argument("--dir", default=DEFAULT_DIR)
    ap.add_argument("--password", default=DEFAULT_PASSWORD, help="for the .p12 files in the packages")
    a = ap.parse_args(argv)
    out = make(a.dir, a.host or lan_ips()[0], a.user, a.port, a.password, a.also)
    print(f"certificates in {out['dir']}/ (holds private keys, keep it out of git and off shared drives)")
    print(f"server certificate valid for: {', '.join(out['hosts'])}")
    for p in out["packages"]:
        print(f"  send to the phone: {p}")
    print("ATAK: open the zip (Import Manager). iTAK: Settings > Network > Servers > + > Upload Server Package.")
    print(f"then run ROAREE with --tak --tak-ssl")


def open_window(url: str):
    """Open the dashboard in its own app-style window (Chrome/Edge --app), else the default browser."""
    import shutil
    import subprocess
    import webbrowser
    mac = ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
           "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"]
    for exe in mac + [shutil.which(n) for n in ("google-chrome", "chromium", "chromium-browser", "msedge")]:
        if exe and shutil.os.path.exists(exe):
            subprocess.Popen([exe, f"--app={url}", "--window-size=1440,900"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
    webbrowser.open(url)


def cmd_ports(_):
    from serial.tools import list_ports
    for p in list_ports.comports():
        print(p.device, "-", p.description)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ["ports"]:
        return cmd_ports(None)
    if argv[:1] == ["tak-certs"]:
        return cmd_tak_certs(argv[1:])
    ap = argparse.ArgumentParser(prog="sentinel_c2", description=__doc__.splitlines()[0],
                                 epilog="`python -m sentinel_c2 ports` lists serial ports.")
    ap.add_argument("--site", required=True, help="sentinel site file (node + camera positions)")
    ap.add_argument("--designations-file", default="~/.roaree/designations.json", metavar="FILE",
                    help="keeps the day's UAS-### count across restarts ('none' to start at UAS-001 each run)")
    ap.add_argument("--record", metavar="FILE", help="record sensor reports, follower status and cues to a new JSONL file")
    ap.add_argument("--serial", help="base receiver ESP32 port; omit to run trackers-only")
    ap.add_argument("--tracker", action="append", help="Visual-Tracker IP (repeatable; also auto-learned)")
    ap.add_argument("--visual-port", type=int, default=47010)
    ap.add_argument("--cue-port", type=int, default=47011)
    ap.add_argument("--broadcast", default="255.255.255.255", help="where to announce before any tracker is heard")
    ap.add_argument("--no-broadcast", action="store_true")
    ap.add_argument("--no-hints", action="store_true", help="don't send re-acquire hints to the nodes")
    ap.add_argument("--radar-port", type=int, default=47012, help="where radar reports arrive")
    ap.add_argument("--no-radar", action="store_true")
    ap.add_argument("--operator-port", type=int, default=47013, help="where the tango hand controller sends")
    ap.add_argument("--no-operator", action="store_true")
    ap.add_argument("--ui", action="store_true", help="serve the operator dashboard")
    ap.add_argument("--ui-port", type=int, default=8090)
    ap.add_argument("--ui-host", default="127.0.0.1", help="0.0.0.0 to view the dashboard from other machines")
    ap.add_argument("--open", action="store_true", help="with --ui: open the dashboard in its own window")
    ap.add_argument("--visual-tracker", help="Visual-Tracker folder, for the Camera tab's Start button "
                                             "(default: ../Visual-Tracker next to this repo)")
    ap.add_argument("--tracker-url", default="http://127.0.0.1:8001", help="Visual-Tracker dashboard address")
    ap.add_argument("--map", action="store_true", help="serve sentinel's live map")
    ap.add_argument("--map-port", type=int, default=8080)
    add_tak_args(ap)
    cmd_run(ap.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
