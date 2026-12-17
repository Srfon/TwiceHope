"""Test PC log saving with an HTTP server standing in for the Pi."""
from contextlib import contextmanager
from http import client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest

from tools.pc.save_lidar_log_pc import DOWNLOAD_PATH, HOST, make_server


LOG = b'{"schema_version":1,"seq":1,"event":"STOPPED_WALL_OBSERVATION"}\n'


@contextmanager
def running(server):
    with server:
        thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": .02}, daemon=True)
        thread.start()
        try:
            yield server
        finally:
            server.shutdown()
            thread.join()


class FakePi(BaseHTTPRequestHandler):
    def do_GET(self):
        self.server.requests.append(self.path)
        self.send_response(self.server.status)
        self.send_header("Content-Type", "application/x-ndjson")
        self.send_header("Content-Length", str(len(LOG) + self.server.missing_bytes))
        self.send_header("X-Wall-Log-Dropped", "2")
        self.end_headers()
        self.wfile.write(LOG)

    def log_message(self, format, *args):
        return


class PcLogSaveTests(unittest.TestCase):
    def request(self, destination, origin, host=None):
        connection = client.HTTPConnection(HOST, destination.server_port, timeout=3)
        try:
            headers = {"Origin": origin}
            if host:
                headers["Host"] = host
            connection.request("POST", "/save", headers=headers)
            with connection.getresponse() as response:
                return response.status, response.read().decode()
        finally:
            connection.close()

    def test_pc_saves_two_downloads_and_keeps_both_files(self):
        with TemporaryDirectory() as temp, running(ThreadingHTTPServer((HOST, 0), FakePi)) as pi:
            pi.requests, pi.status, pi.missing_bytes = [], 200, 0
            directory = Path(temp) / "log_datafile"
            origin = f"http://{HOST}:{pi.server_port}"
            with running(make_server(HOST, pi.server_port, directory, local_port=0)) as pc:
                status, body = self.request(pc, origin)
                self.assertEqual(status, 200)
                self.assertIn(str(directory), body)
                self.assertIn("先頭 2 件", body)
                self.assertEqual(self.request(pc, origin)[0], 200)
            self.assertEqual(pi.requests, [DOWNLOAD_PATH] * 2)
            files = sorted(directory.glob("*.jsonl"))
            self.assertEqual(len(files), 2)
            self.assertTrue(all(path.read_bytes() == LOG for path in files))

    def test_other_origin_or_host_cannot_save_or_contact_pi(self):
        with TemporaryDirectory() as temp, running(ThreadingHTTPServer((HOST, 0), FakePi)) as pi:
            pi.requests = []
            directory = Path(temp) / "log_datafile"
            with running(make_server(HOST, pi.server_port, directory, local_port=0)) as pc:
                self.assertEqual(self.request(pc, "http://192.168.1.7:8000")[0], 403)
                origin = f"http://{HOST}:{pi.server_port}"
                self.assertEqual(self.request(pc, origin, "wrong.example")[0], 404)
            self.assertEqual(pi.requests, [])
            self.assertFalse(directory.exists())

    def test_incomplete_log_never_produces_a_final_or_partial_file(self):
        with TemporaryDirectory() as temp, running(ThreadingHTTPServer((HOST, 0), FakePi)) as pi:
            pi.requests, pi.status, pi.missing_bytes = [], 200, 5
            directory = Path(temp) / "log_datafile"
            with running(make_server(HOST, pi.server_port, directory, local_port=0)) as pc:
                origin = f"http://{HOST}:{pi.server_port}"
                self.assertEqual(self.request(pc, origin)[0], 502)
                self.assertEqual(list(directory.iterdir()), [])
                pi.status, pi.missing_bytes = 404, 0
                self.assertEqual(self.request(pc, origin)[0], 502)
            self.assertEqual(list(directory.iterdir()), [])
