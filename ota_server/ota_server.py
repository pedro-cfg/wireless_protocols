#!/usr/bin/env python3

import os
import sys
import json
import socket
import hashlib
from http.server import HTTPServer, SimpleHTTPRequestHandler
from socketserver import ThreadingMixIn
import datetime

PORT = 8080
VERSION = "2.0.2"

FILES_MAP = {
    "sink_bin": "sink.bin",
    "sensor_bin": "sensor.bin",
    "repeater_bin": "repeater.bin"
}

MANIFEST_FILE = "manifest.json"

def get_local_ip() -> str:

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('10.255.255.255', 1))
        ip = s.getsockname()[0]
    except Exception:
        ip = '127.0.0.1'
    finally:
        s.close()
    return ip


def get_file_sha256(filepath: str) -> str:
    sha256 = hashlib.sha256()
    with open(filepath, "rb") as f:
        while chunk := f.read(65536):
            sha256.update(chunk)
    return sha256.hexdigest()


def generate_manifest():
    manifest_data = {
        "version": VERSION,
        "timestamp": datetime.datetime.now().isoformat(),
        "binaries": {}
    }

    print("\n" + "=" * 60)
    print(f"GENERATING MANIFEST (Deploy Version: {VERSION})")
    print("=" * 60)

    for role_key, filename in FILES_MAP.items():
        if os.path.exists(filename):
            size_bytes = os.path.getsize(filename)
            size_kib = size_bytes / 1024
            sha256 = get_file_sha256(filename)
            
            manifest_data[role_key] = f"/{filename}"
            manifest_data["binaries"][role_key] = {
                "file": filename,
                "size_bytes": size_bytes,
                "size_kib": f"{size_kib:.1f} KiB",
                "sha256": sha256
            }
            print(f"  ✔ {role_key:<12} -> {filename:<13} [{size_kib:>7.1f} KiB] (SHA: {sha256[:8]}...)")
        else:
            print(f"  ✖ {role_key:<12} -> {filename:<13} [NOT FOUND!]")
            manifest_data[role_key] = None

    with open(MANIFEST_FILE, "w", encoding="utf-8") as f:
        json.dump(manifest_data, f, indent=2)

    print(f"📄 '{MANIFEST_FILE}' saved successfully!")
    print("=" * 60 + "\n")


class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class OTARequestHandler(SimpleHTTPRequestHandler):

    def log_message(self, format, *args):
        now = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        client_ip = self.client_address[0]
        request_line = args[0]
        code = args[1] if len(args) > 1 else "-"
        
        color = "\033[92m" if str(code).startswith("2") else "\033[93m"
        reset = "\033[0m"

        print(f"[{now}] [{client_ip}] {color}{request_line} -> {code}{reset}")


def run_server():
    local_ip = get_local_ip()
    generate_manifest()

    server_address = ('0.0.0.0', PORT)
    httpd = ThreadedHTTPServer(server_address, OTARequestHandler)

    print(f"OTA server started!")
    print(f"Listening on: http://{local_ip}:{PORT}")
    print(f"Configure in your C code:\n   #define OTA_SERVER_BASE_URL \"http://{local_ip}:{PORT}\"")
    print("\nWaiting for requests from ESP32-C6 nodes... (Ctrl+C to stop)\n")

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down OTA server...")
        httpd.server_close()
        sys.exit(0)


if __name__ == "__main__":
    run_server()