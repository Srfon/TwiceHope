"""Save a RoboCup LiDAR log from the Pi web viewer to this PC."""
from __future__ import annotations

import argparse
from html import escape
from http import client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import time

HOST = "127.0.0.1"
PORT = 18765
DESTINATION = Path(__file__).resolve().parents[2] / "log_datafile"
DOWNLOAD_PATH = "/download/wall-lidar.jsonl"
MAX_LOG_BYTES = 96 * 1024 * 1024


def save_log(pi_address: str, pi_port: int, directory: Path) -> tuple[Path, str]:
    connection = client.HTTPConnection(pi_address, pi_port, timeout=8)
    temporary = None
    try:
        connection.request("GET", DOWNLOAD_PATH)
        with connection.getresponse() as response:
            if response.status == 404:
                raise ValueError("Piに保存できるLiDAR走行ログがまだありません。")
            if response.status != 200 or response.headers.get_content_type() != "application/x-ndjson":
                raise ValueError("PiからLiDARログを取得できませんでした。")
            size = response.length
            if size is not None and not 0 < size <= MAX_LOG_BYTES:
                raise ValueError("ログが空か、保存上限を超えています。")

            directory.mkdir(parents=True, exist_ok=True)
            name = f"wall_lidar_{time.strftime('%Y%m%d-%H%M%S')}-{time.time_ns()}.jsonl"
            destination = directory / name
            received = 0
            last_byte = b""
            with NamedTemporaryFile(mode="wb", suffix=".part", dir=directory, delete=False) as output:
                temporary = Path(output.name)
                while chunk := response.read(64 * 1024):
                    received += len(chunk)
                    if received > MAX_LOG_BYTES:
                        raise ValueError("ログが保存上限を超えています。")
                    output.write(chunk)
                    last_byte = chunk[-1:]
            if not received or (size is not None and received != size) or last_byte != b"\n":
                raise ValueError("ログの受信が途中で終了しました。")
            os.replace(temporary, destination)
            temporary = None
            return destination, response.headers.get("X-Wall-Log-Dropped", "0")
    finally:
        connection.close()
        if temporary is not None:
            temporary.unlink(missing_ok=True)


class LogSaveHandler(BaseHTTPRequestHandler):
    def send_page(self, status: int, title: str, message: str) -> None:
        body = (f'<!doctype html><html lang="ja"><meta charset="utf-8">'
                f'<meta name="viewport" content="width=device-width, initial-scale=1">'
                f'<title>{escape(title)}</title><h1>{escape(title)}</h1><p>{escape(message)}</p>'
                f'<p>このタブを閉じると走行画面に戻れます。</p></html>').encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        if self.path != "/" or self.headers.get("Host") != self.server.local_host:
            self.send_page(404, "ページがありません", "")
            return
        self.send_page(200, "LiDARログのPC保存を待機中", str(self.server.directory))

    def do_POST(self) -> None:
        if self.path != "/save" or self.headers.get("Host") != self.server.local_host:
            self.send_page(404, "ページがありません", "")
            return
        origin = self.headers.get("Origin")
        pi_port = self.server.pi_ports.get(origin)
        if pi_port is None:
            self.send_page(403, "保存先PCの設定を確認してください",
                           f"このPCは {self.server.pi_address} のWeb画面からの保存を受け付けます。")
            return
        try:
            path, dropped = save_log(self.server.pi_address, pi_port, self.server.directory)
        except (ValueError, OSError, client.HTTPException) as error:
            self.send_page(502, "LiDAR走行ログを保存できませんでした", str(error))
            return
        warning = f" 記録上限により先頭 {dropped} 件は含まれません。" if dropped.isdecimal() and dropped != "0" else ""
        self.send_page(200, "LiDAR走行ログを保存しました", f"{path}{warning}")

    def log_message(self, format: str, *args) -> None:
        return


def make_server(pi_address: str, base_port: int, directory: Path,
                local_port: int = PORT) -> ThreadingHTTPServer:
    address = str(IPv4Address(pi_address))
    if not 1 <= base_port <= 65535:
        raise ValueError("PiのWebポートは1〜65535で指定してください。")
    server = ThreadingHTTPServer((HOST, local_port), LogSaveHandler)
    server.local_host = f"{HOST}:{server.server_port}"
    server.pi_address = address
    server.pi_ports = {
        f"http://{address}:{port}": port for port in range(base_port, min(65535, base_port + 10) + 1)
    }
    server.directory = directory
    return server


def main() -> None:
    parser = argparse.ArgumentParser(description="PC側のlog_datafileへLiDAR走行ログを保存します。")
    parser.add_argument("--pi", required=True, help="Raspberry PiのIPv4アドレス")
    parser.add_argument("--pi-port", type=int, default=8000, help="Web開始ポート")
    args = parser.parse_args()
    with make_server(args.pi, args.pi_port, DESTINATION) as server:
        print(f"PC保存を待機中 http://{server.local_host}/")
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
