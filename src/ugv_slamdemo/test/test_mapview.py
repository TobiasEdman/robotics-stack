import json
import struct
import types
import urllib.error
import urllib.request
import zlib

import pytest

from ugv_slamdemo.mapview import MapViewServer, STOP_FAILED_HINT, disarm_wall_follower, occupancy_to_png


def test_png_is_valid_and_flipped():
    png = occupancy_to_png(3, 2, [-1, 0, 100, 100, 100, 100])  # bottom row first
    assert png.startswith(b"\x89PNG\r\n\x1a\n")
    w, h = struct.unpack(">II", png[16:24])
    assert (w, h) == (3, 2)
    idat = png[png.index(b"IDAT") + 4:png.index(b"IEND") - 8]
    raw = zlib.decompress(idat)
    assert raw[0:4] == b"\x00\xeb\xeb\xeb"  # top image row = top map row (all walls)


def test_server_serves_map_and_state():
    srv = MapViewServer("127.0.0.1", 0)
    srv.start()
    try:
        base = f"http://127.0.0.1:{srv.port}"
        page = urllib.request.urlopen(base + "/", timeout=5).read().decode()
        assert "SLAM" in page and 'id="stop"' in page and 'id="reset"' in page
        assert 'id="alert"' in page and "STOP FAILED" in page
        srv.update_map(2, 2, 0.05, -1.0, -2.0, [0, 100, -1, 0])
        srv.update_state(pose=[1, 2, 0.5], trail=[[0, 0]])
        meta = json.loads(urllib.request.urlopen(base + "/map.json", timeout=5).read())
        assert meta["version"] == 1 and meta["origin"] == [-1.0, -2.0]
        assert urllib.request.urlopen(base + "/map.png", timeout=5).read().startswith(b"\x89PNG")
        state = json.loads(urllib.request.urlopen(base + "/state", timeout=5).read())
        assert state["pose"] == [1, 2, 0.5] and state["map_version"] == 1
        assert state["can_stop"] is False and state["can_reset"] is False
        for endpoint in ("/stop", "/reset"):
            req = urllib.request.Request(base + endpoint, method="POST")
            with pytest.raises(urllib.error.HTTPError) as e:
                urllib.request.urlopen(req, timeout=5)
            assert e.value.code == 404
    finally:
        srv.stop()


def test_stop_and_reset_endpoints_and_clear_map():
    events = []
    srv = MapViewServer(
        "127.0.0.1",
        0,
        on_stop=lambda: events.append("stop"),
        on_reset=lambda: (events.append("reset"), srv.clear_map()),
    )
    srv.start()
    try:
        base = f"http://127.0.0.1:{srv.port}"
        srv.update_map(2, 2, 0.05, -1.0, -2.0, [0, 100, -1, 0])
        srv.update_state(pose=[1, 2, 0.5], trail=[[0, 0], [1, 2]])
        state = json.loads(urllib.request.urlopen(base + "/state", timeout=5).read())
        assert state["can_stop"] is True and state["can_reset"] is True and state["reset_count"] == 0

        res_stop = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/stop", method="POST"), timeout=5).read())
        assert res_stop == {"ok": True} and events == ["stop"]

        res_reset = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/reset", method="POST"), timeout=5).read())
        assert res_reset == {"ok": True} and events == ["stop", "reset"]

        state2 = json.loads(urllib.request.urlopen(base + "/state", timeout=5).read())
        assert state2["map_version"] == 0 and state2["reset_count"] == 1 and state2["trail"] == [] and state2["pose"] is None
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(base + "/map.png", timeout=5)
        assert e.value.code == 404
    finally:
        srv.stop()


def test_post_error_codes_and_reset_label():
    srv = MapViewServer(
        "127.0.0.1",
        0,
        on_stop=lambda: (False, f"{STOP_FAILED_HINT} (not ready)"),
        on_reset=lambda: (_ for _ in ()).throw(RuntimeError("boom")),
        reset_label="Clear trail",
        reset_title="Clear trail only",
    )
    srv.start()
    try:
        base = f"http://127.0.0.1:{srv.port}"
        state = json.loads(urllib.request.urlopen(base + "/state", timeout=5).read())
        assert state["reset_label"] == "Clear trail" and state["reset_title"] == "Clear trail only"

        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(urllib.request.Request(base + "/stop", method="POST"), timeout=5)
        assert e.value.code == 503
        body = json.loads(e.value.read())
        assert body["ok"] is False and "STOP FAILED" in body["error"]

        with pytest.raises(urllib.error.HTTPError) as e2:
            urllib.request.urlopen(urllib.request.Request(base + "/reset", method="POST"), timeout=5)
        assert e2.value.code == 500
        body2 = json.loads(e2.value.read())
        assert body2["ok"] is False and "boom" in body2["error"]
    finally:
        srv.stop()


class _FakeFuture:
    def __init__(self, *, done=True, result=None, exc=None, cancelled=False):
        self._done = done
        self._result = result
        self._exc = exc
        self._cancelled = cancelled
        self._cbs = []

    def add_done_callback(self, cb):
        self._cbs.append(cb)
        if self._done:
            cb(self)

    def done(self):
        return self._done

    def cancelled(self):
        return self._cancelled

    def exception(self):
        return self._exc

    def result(self):
        return self._result


def test_disarm_wall_follower_paths():
    zeros = []
    ok, msg = disarm_wall_follower(lambda: zeros.append(1), lambda _t: False, lambda: None, service_timeout=0.01)
    assert not ok and "STOP FAILED" in msg and len(zeros) == 3

    zeros.clear()
    good_resp = types.SimpleNamespace(results=[types.SimpleNamespace(successful=True, reason="")])
    ok, msg = disarm_wall_follower(
        lambda: zeros.append(1),
        lambda _t: True,
        lambda: _FakeFuture(done=True, result=good_resp),
        service_timeout=0.01,
        call_timeout=0.05,
    )
    assert ok and msg == "" and len(zeros) == 4

    bad_resp = types.SimpleNamespace(results=[types.SimpleNamespace(successful=False, reason="denied")])
    ok, msg = disarm_wall_follower(
        lambda: None,
        lambda _t: True,
        lambda: _FakeFuture(done=True, result=bad_resp),
        service_timeout=0.01,
        call_timeout=0.05,
    )
    assert not ok and "denied" in msg

    ok, msg = disarm_wall_follower(
        lambda: None,
        lambda _t: True,
        lambda: _FakeFuture(done=False),
        service_timeout=0.01,
        call_timeout=0.02,
    )
    assert not ok and "timed out" in msg
