"""Certificates and phone data packages for ROAREE's SSL TAK port (8089).

  roaree tak-certs --host 192.168.1.20 --user alpha --user bravo

makes, in ./tak-certs/ (keep it out of git, it holds private keys):
  ca.pem, ca.key.pem              the CA that signs everything below
  server.pem, server.key.pem      ROAREE's certificate (lists --host so phones can check it)
  clients/<user>.p12              each operator's certificate
  packages/ROAREE-<user>.zip      what you send to that operator's phone: server address,
                                  trust store and their certificate. ATAK: open the zip
                                  (Import Manager). iTAK: Settings > Network > Servers > + >
                                  Upload Server Package.

Re-running adds users and re-issues the server certificate (for a new --host) but keeps the CA,
so packages already on phones keep working. Delete the folder to start over.

The .p12 files use the old SHA1/3DES encryption on purpose: iOS (iTAK) can't open the modern kind.
"""
from __future__ import annotations

import datetime as dt
import ipaddress
import ssl
import uuid
import zipfile
from pathlib import Path

DEFAULT_DIR = "tak-certs"
DEFAULT_PASSWORD = "atakatak"  # the TAK convention; the files are only as safe as where you keep them


def _crypto():
    try:
        from cryptography import x509
        from cryptography.hazmat.primitives import hashes, serialization
        from cryptography.hazmat.primitives.asymmetric import rsa
        from cryptography.hazmat.primitives.serialization import pkcs12
        from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID
    except ImportError as e:  # pragma: no cover
        raise SystemExit("TAK SSL needs the cryptography package: pip install cryptography") from e
    return x509, hashes, serialization, rsa, pkcs12, ExtendedKeyUsageOID, NameOID


def _write_key(path: Path, key):
    _, _, serialization, *_ = _crypto()
    path.write_bytes(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                       serialization.NoEncryption()))
    path.chmod(0o600)


def _load(path: Path):
    x509, _, serialization, *_ = _crypto()
    data = path.read_bytes()
    if b"PRIVATE KEY" in data:
        return serialization.load_pem_private_key(data, None)
    return x509.load_pem_x509_certificate(data)


def _issue(cn: str, *, ca=None, ca_key=None, server_hosts: list[str] | None = None, client: bool = False,
           days: int = 730):
    x509, hashes, _, rsa, _, EKU, NameOID = _crypto()
    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    name = x509.Name([x509.NameAttribute(NameOID.ORGANIZATION_NAME, "Silent Sentinel"),
                      x509.NameAttribute(NameOID.COMMON_NAME, cn)])
    now = dt.datetime.now(dt.timezone.utc) - dt.timedelta(days=1)
    b = (x509.CertificateBuilder().subject_name(name).issuer_name(ca.subject if ca else name)
         .public_key(key.public_key()).serial_number(x509.random_serial_number())
         .not_valid_before(now).not_valid_after(now + dt.timedelta(days=days)))
    if ca is None:
        b = b.add_extension(x509.BasicConstraints(ca=True, path_length=0), critical=True) \
             .add_extension(x509.KeyUsage(digital_signature=True, key_cert_sign=True, crl_sign=True,
                                          content_commitment=False, key_encipherment=False,
                                          data_encipherment=False, key_agreement=False,
                                          encipher_only=False, decipher_only=False), critical=True)
    else:
        b = b.add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
    if server_hosts:
        sans = []
        for h in server_hosts:
            try:
                sans.append(x509.IPAddress(ipaddress.ip_address(h)))
            except ValueError:
                sans.append(x509.DNSName(h))
        b = b.add_extension(x509.SubjectAlternativeName(sans), critical=False) \
             .add_extension(x509.ExtendedKeyUsage([EKU.SERVER_AUTH]), critical=False)
    if client:
        b = b.add_extension(x509.ExtendedKeyUsage([EKU.CLIENT_AUTH]), critical=False)
    cert = b.sign(ca_key or key, hashes.SHA256())
    return key, cert


def _p12(name: str, key, cert, cas, password: str) -> bytes:
    _, hashes, serialization, _, pkcs12, *_ = _crypto()
    enc = (serialization.PrivateFormat.PKCS12.encryption_builder().kdf_rounds(2048)
           .key_cert_algorithm(pkcs12.PBES.PBESv1SHA1And3KeyTripleDESCBC).hmac_hash(hashes.SHA1())
           .build(password.encode()))
    return pkcs12.serialize_key_and_certificates(name.encode(), key, cert, cas, enc)


def _pref(host: str, port: int, user: str, password: str) -> str:
    def e(k, cls, v):
        return f'<entry key="{k}" class="class java.lang.{cls}">{v}</entry>'
    return ("<?xml version='1.0' standalone='yes'?>\n<preferences>\n"
            '<preference version="1" name="cot_streams">\n'
            + e("count", "Integer", 1) + e("description0", "String", "ROAREE") + e("enabled0", "Boolean", "true")
            + e("connectString0", "String", f"{host}:{port}:ssl") + "\n</preference>\n"
            '<preference version="1" name="com.atakmap.app_preferences">\n'
            + e("displayServerConnectionWidget", "Boolean", "true")
            + e("caLocation", "String", "cert/truststore-roaree.p12") + e("caPassword", "String", password)
            + e("certificateLocation", "String", f"cert/{user}.p12") + e("clientPassword", "String", password)
            + "\n</preference>\n</preferences>\n")


def _manifest(pkg_name: str, entries: list[str]) -> str:
    contents = "".join(f'<Content ignore="false" zipEntry="{z}"/>' for z in entries)
    return (f'<MissionPackageManifest version="2"><Configuration>'
            f'<Parameter name="uid" value="{uuid.uuid4()}"/><Parameter name="name" value="{pkg_name}"/>'
            f'<Parameter name="onReceiveDelete" value="true"/></Configuration>'
            f'<Contents>{contents}</Contents></MissionPackageManifest>')


def make(directory: str | Path = DEFAULT_DIR, host: str = "", users: list[str] | None = None,
         port: int = 8089, password: str = DEFAULT_PASSWORD, extra_hosts: list[str] | None = None) -> dict:
    """Create (or extend) the CA, server certificate and one data package per user."""
    if not host:
        raise ValueError("--host: the address phones will use to reach this laptop")
    users = users or ["operator1"]
    d = Path(directory)
    (d / "clients").mkdir(parents=True, exist_ok=True)
    (d / "packages").mkdir(exist_ok=True)
    (d / ".gitignore").write_text("*\n")
    if (d / "ca.pem").exists():
        ca, ca_key = _load(d / "ca.pem"), _load(d / "ca.key.pem")
    else:
        ca_key, ca = _issue("ROAREE TAK CA", days=3650)
        (d / "ca.pem").write_bytes(_pem(ca))
        _write_key(d / "ca.key.pem", ca_key)
    hosts = [host] + [h for h in (extra_hosts or []) if h != host] + ["localhost", "127.0.0.1"]
    skey, scert = _issue("ROAREE", ca=ca, ca_key=ca_key, server_hosts=hosts)
    (d / "server.pem").write_bytes(_pem(scert) + _pem(ca))
    _write_key(d / "server.key.pem", skey)

    _, _, _, _, pkcs12, *_ = _crypto()
    _, hashes, serialization, *_ = _crypto()
    trust = pkcs12.serialize_key_and_certificates(
        b"roaree-ca", None, None, [ca],
        serialization.PrivateFormat.PKCS12.encryption_builder().kdf_rounds(2048)
        .key_cert_algorithm(pkcs12.PBES.PBESv1SHA1And3KeyTripleDESCBC).hmac_hash(hashes.SHA1())
        .build(password.encode()))
    packages = []
    for user in users:
        p12_path = d / "clients" / f"{user}.p12"
        if p12_path.exists():
            p12 = p12_path.read_bytes()
        else:
            ckey, ccert = _issue(user, ca=ca, ca_key=ca_key, client=True)
            p12 = _p12(user, ckey, ccert, [ca], password)
            p12_path.write_bytes(p12)
            p12_path.chmod(0o600)
        pkg = d / "packages" / f"ROAREE-{user}.zip"
        entries = {"cert/config.pref": _pref(host, port, user, password).encode(),
                   "cert/truststore-roaree.p12": trust, f"cert/{user}.p12": p12}
        with zipfile.ZipFile(pkg, "w", zipfile.ZIP_DEFLATED) as z:
            for name, data in entries.items():
                z.writestr(name, data)
            z.writestr("MANIFEST/manifest.xml", _manifest(pkg.name, list(entries)))
        packages.append(pkg)
    return {"dir": d, "packages": packages, "hosts": hosts}


def _pem(cert) -> bytes:
    _, _, serialization, *_ = _crypto()
    return cert.public_bytes(serialization.Encoding.PEM)


def server_context(directory: str | Path = DEFAULT_DIR) -> ssl.SSLContext:
    """SSL for ROAREE's 8089 port: only phones with a certificate from this CA get in."""
    d = Path(directory)
    if not (d / "server.pem").exists():
        raise SystemExit(f"no TAK certificates in {d}/: run `python -m sentinel_c2 tak-certs --host <laptop IP>`")
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(d / "server.pem", d / "server.key.pem")
    ctx.load_verify_locations(d / "ca.pem")
    ctx.verify_mode = ssl.CERT_REQUIRED
    return ctx


def client_context(cert: str, key: str | None = None, password: str | None = None,
                   ca: str | None = None) -> ssl.SSLContext:
    """SSL for connecting ROAREE to a real TAK server. cert is a .p12 (with password) or a PEM
    file (with key). ca is the server's trust store (.p12 or PEM); without it the server's
    certificate is not checked, which is common with self-signed TAK servers."""
    import tempfile

    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.check_hostname = False
    tmp = Path(tempfile.mkdtemp(prefix="roaree-tak-"))
    if cert.endswith((".p12", ".pfx")):
        _, _, serialization, _, pkcs12, *_ = _crypto()
        k, c, more = pkcs12.load_key_and_certificates(Path(cert).read_bytes(), (password or "").encode() or None)
        cert_pem, key_pem = tmp / "c.pem", tmp / "k.pem"
        cert_pem.write_bytes(_pem(c) + b"".join(_pem(x) for x in more))
        _write_key(key_pem, k)
        ctx.load_cert_chain(cert_pem, key_pem)
    else:
        ctx.load_cert_chain(cert, key)
    if ca:
        if ca.endswith((".p12", ".pfx")):
            _, _, _, _, pkcs12, *_ = _crypto()
            _, c, more = pkcs12.load_key_and_certificates(Path(ca).read_bytes(), (password or "").encode() or None)
            pem = tmp / "ca.pem"
            pem.write_bytes(b"".join(_pem(x) for x in ([c] if c else []) + list(more)))
            ctx.load_verify_locations(pem)
        else:
            ctx.load_verify_locations(ca)
        ctx.verify_mode = ssl.CERT_REQUIRED
    else:
        ctx.verify_mode = ssl.CERT_NONE
    return ctx
