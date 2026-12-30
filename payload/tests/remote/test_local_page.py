"""The remote laptop serves its own dashboard page and passes the robot's config through."""

import http.server
import json
import threading
import urllib.error
import urllib.request

import pytest

from lerobot.robots.xlerobot_2wheels.remote import local_page


def get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.read().decode()


def test_page_points_at_robot_and_config_passes_through():
    config = {"cameras": ["head"], "video_port": 8889, "video_note": ""}

    class Robot(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps(config).encode())

        def log_message(self, *args):
            pass

    robot = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Robot)
    threading.Thread(target=robot.serve_forever, daemon=True).start()
    url = local_page.start("127.0.0.1", robot.server_port, port=0)
    page = get(url)
    assert f'const ROBOT = {{"host": "127.0.0.1", "port": {robot.server_port}}}' in page
    assert json.loads(get(url + "/config.json")) == config
    robot.shutdown()
    robot.server_close()
    with pytest.raises(urllib.error.HTTPError) as e:  # robot gone: an error, not a crash
        get(url + "/config.json")
    assert e.value.code == 502
    assert local_page.ROBOT_MARK not in page and "<html" in get(url)


def test_busy_port_falls_back_to_a_free_one():
    first = local_page.start("robot", port=0)
    port = int(first.rsplit(":", 1)[1])
    second = local_page.start("robot", port=port)
    assert second != first and "<html" in get(second)
