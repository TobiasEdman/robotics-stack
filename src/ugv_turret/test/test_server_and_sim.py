import json
import urllib.error
import urllib.request

import pytest

from ugv_turret.server import STOP_FAILED_HINT, TurretWebServer, parse_sim_target


def test_parse_sim_target_validation():
    assert parse_sim_target(b'{"pan_deg": 250, "tilt_deg": -90, "auto": false}') == {
        "pan_deg": 180.0,
        "tilt_deg": -60.0,
        "auto": False,
    }
    assert parse_sim_target(b'{"present": true}') == {"present": True}
    for bad in (b"not json", b"[]", b"{}", b'{"auto": "yes"}', b'{"pan_deg": true}', b'{"pan_deg": "x"}'):
        with pytest.raises(ValueError):
            parse_sim_target(bad)


def test_server_endpoints_and_rover_mode_blocks_target():
    events = []
    srv = TurretWebServer(
        "127.0.0.1",
        0,
        sim_mode=False,
        on_stop=lambda: (events.append("stop"), (True, ""))[1],
        on_center=lambda: (events.append("center"), (True, ""))[1],
    )
    srv.start()
    try:
        base = f"http://127.0.0.1:{srv.port}"
        html = urllib.request.urlopen(base + "/", timeout=5).read().decode()
        assert 'id="stop"' in html and 'id="alert"' in html and "STOP FAILED" in html

        srv.update_state(armed=False, pan_deg=12.5, tilt_deg=-5.0, led_head=0, mode="disarmed")
        st = json.loads(urllib.request.urlopen(base + "/state", timeout=5).read())
        assert st["pan_deg"] == 12.5 and st["can_stop"] is True and st["can_target"] is False

        # No frame yet -> 404; after update_frame -> 200 image/jpeg
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(base + "/frame.jpg", timeout=5)
        assert e.value.code == 404
        srv.update_frame(b"\xff\xd8\xff\xd9")
        assert urllib.request.urlopen(base + "/frame.jpg", timeout=5).read() == b"\xff\xd8\xff\xd9"

        # POST /stop & /center succeed
        res = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/stop", method="POST"), timeout=5).read())
        assert res == {"ok": True} and events == ["stop"]
        res2 = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/center", method="POST"), timeout=5).read())
        assert res2 == {"ok": True} and events == ["stop", "center"]

        # POST /target disabled in rover mode -> 404
        req = urllib.request.Request(base + "/target", data=b'{"pan_deg": 10}', method="POST")
        with pytest.raises(urllib.error.HTTPError) as e2:
            urllib.request.urlopen(req, timeout=5)
        assert e2.value.code == 404
    finally:
        srv.stop()


def test_server_error_codes_and_sim_target():
    received = []
    srv = TurretWebServer(
        "127.0.0.1",
        0,
        sim_mode=True,
        on_stop=lambda: (False, STOP_FAILED_HINT),
        on_center=lambda: (_ for _ in ()).throw(RuntimeError("center boom")),
        on_target=lambda data: received.append(data),
    )
    srv.start()
    try:
        base = f"http://127.0.0.1:{srv.port}"
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(urllib.request.Request(base + "/stop", method="POST"), timeout=5)
        assert e.value.code == 503
        assert "STOP FAILED" in json.loads(e.value.read())["error"]

        with pytest.raises(urllib.error.HTTPError) as e2:
            urllib.request.urlopen(urllib.request.Request(base + "/center", method="POST"), timeout=5)
        assert e2.value.code == 500
        assert "center boom" in json.loads(e2.value.read())["error"]

        req_ok = urllib.request.Request(
            base + "/target",
            data=b'{"pan_deg": 30, "tilt_deg": 10, "auto": false}',
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req_ok, timeout=5).read()) == {"ok": True}
        assert received == [{"pan_deg": 30.0, "tilt_deg": 10.0, "auto": False}]

        req_bad = urllib.request.Request(base + "/target", data=b"{}", method="POST")
        with pytest.raises(urllib.error.HTTPError) as e3:
            urllib.request.urlopen(req_bad, timeout=5)
        assert e3.value.code == 400
    finally:
        srv.stop()


def test_server_rover_cmd_endpoint():
    cmds = []
    srv = TurretWebServer(
        "127.0.0.1",
        0,
        sim_mode=False,
        on_cmd=lambda c: (cmds.append(c), (True, ""))[1],
    )
    srv.start()
    try:
        base = f"http://127.0.0.1:{srv.port}"
        st = json.loads(urllib.request.urlopen(base + "/state", timeout=5).read())
        assert st["can_cmd"] is True
        html = urllib.request.urlopen(base + "/", timeout=5).read().decode()
        assert 'id="rover-stop"' in html and 'id="rover-follow"' in html

        req = urllib.request.Request(
            base + "/cmd",
            data=b'{"cmd": "STOP"}',
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req, timeout=5).read()) == {"ok": True}
        assert cmds == ["stop"]

        bad = urllib.request.Request(base + "/cmd", data=b'{}', method="POST")
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(bad, timeout=5)
        assert e.value.code == 400
    finally:
        srv.stop()

