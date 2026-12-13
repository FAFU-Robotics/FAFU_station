"""用临时录制目录和本机只读 HTTP 服务验证导出与旧写入口。"""
from __future__ import annotations

import http.client
import socket
import threading
import time
import unittest
from unittest.mock import Mock
from urllib.parse import quote, urlencode

from robot_station.config import StationConfig
from robot_station.web.server import serve_http
from tests.test_traj import recordings_tmpdir


class WebTrajQueryTests(unittest.TestCase):
    def request(self, method, url):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=2)
        try:
            conn.request(method, url)
            res = conn.getresponse()
            return res.status, res.getheader("Content-Disposition"), res.read()
        finally:
            conn.close()

    def test_export_one_name_and_refuse_http_writes(self):
        with recordings_tmpdir() as root, socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            self.port = sock.getsockname()[1]
            sock.close()
            stop = threading.Event()
            cfg = StationConfig(arm="sim", camera="mock", arm_watch=False,
                                open_browser=False, http_port=self.port)
            target = root / "第一段 + 末点.jsonl"
            sample = b'{"t":0}\n'
            target.write_bytes(sample)
            station = Mock(spec=["on_command"])
            web = threading.Thread(target=serve_http, args=(station, cfg, stop), daemon=True)
            web.start()
            try:
                base = "/api/traj/download"
                query = "?" + urlencode({"name": target.name})
                for _ in range(100):
                    try:
                        status, disp, data = self.request("GET", base + query)
                        break
                    except ConnectionRefusedError:
                        time.sleep(.02)
                else:
                    self.fail("只读服务未就绪")
                self.assertEqual((status, data), (200, sample))
                self.assertEqual(disp, "attachment; filename*=UTF-8''" + quote(target.name))
                for invalid in ("", "?name=", "?name=../x", query + "&name=second", query + "&name="):
                    with self.subTest(query=invalid):
                        self.assertIn(self.request("GET", base + invalid)[0], (400, 404))
                for method in ("DELETE", "PATCH"):
                    with self.subTest(method=method):
                        try:
                            status = self.request(method, "/api/traj" + query + "&to=new")[0]
                        except http.client.RemoteDisconnected:
                            # 部分 websockets 版本会在请求分发前直接拒绝非 GET 方法。
                            continue
                        self.assertIn(status, (400, 405))
                station.on_command.assert_not_called()
                self.assertEqual(list(root.iterdir()), [target])
                self.assertEqual(self.request("GET", base + query)[2], sample)
            finally:
                stop.set()
                web.join(3)
                self.assertFalse(web.is_alive())
