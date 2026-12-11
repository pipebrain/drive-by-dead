#!/usr/bin/env python3
"""Serve DRIVE-BY DEAD Prototype v0 over HTTP (localhost) or self-signed HTTPS (for Quest 3 WebXR on LAN)."""

import argparse
import http.server
import os
from pathlib import Path
import socket
import ssl
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
WEB_DIR = ROOT / "web"


def detect_lan_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def create_self_signed_cert(cert_dir: Path, lan_ip: str) -> tuple[Path, Path]:
    cert_file = cert_dir / "quest_dev_cert.pem"
    key_file = cert_dir / "quest_dev_key.pem"
    san = f"DNS:localhost,IP:127.0.0.1,IP:{lan_ip}"
    subprocess.run(
        [
            "openssl",
            "req",
            "-x509",
            "-newkey",
            "rsa:2048",
            "-nodes",
            "-keyout",
            str(key_file),
            "-out",
            str(cert_file),
            "-days",
            "30",
            "-subj",
            "/CN=drive-by-dead.local",
            "-addext",
            f"subjectAltName={san}",
        ],
        check=True,
        capture_output=True,
    )
    return cert_file, key_file


class NoCacheHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEB_DIR), **kwargs)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--https", action="store_true", help="Enable self-signed HTTPS for Quest 3 LAN WebXR")
    parser.add_argument("--host", default="0.0.0.0")
    args = parser.parse_args()

    os.chdir(WEB_DIR)
    lan_ip = detect_lan_ip()
    httpd = http.server.ThreadingHTTPServer((args.host, args.port), NoCacheHandler)

    if args.https:
        with tempfile.TemporaryDirectory(prefix="dbd-tls-") as tmp:
            cert_file, key_file = create_self_signed_cert(Path(tmp), lan_ip)
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(certfile=str(cert_file), keyfile=str(key_file))
            httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)
            print(f"Serving DRIVE-BY DEAD (HTTPS for Quest 3 WebXR):")
            print(f"  Desktop: https://localhost:{args.port}")
            print(f"  Quest 3: https://{lan_ip}:{args.port}  (accept local dev cert warning once)")
            httpd.serve_forever()
    else:
        print(f"Serving DRIVE-BY DEAD (HTTP):")
        print(f"  Desktop: http://localhost:{args.port}")
        print(f"  (Tip: pass --https to unlock WebXR on Quest 3 over Wi-Fi at https://{lan_ip}:{args.port})")
        httpd.serve_forever()


if __name__ == "__main__":
    main()
