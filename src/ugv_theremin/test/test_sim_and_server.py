import json
import math
import socket
import time
import urllib.error
import urllib.request

import pytest

from ugv_theremin.mapping import ThereminConfig, play
from ugv_theremin.server import ThereminServer, parse_hands
from ugv_theremin.simscan import HAND_RADIUS_M, synth_scan


def test_synthetic_hand_is_found_where_it_was_placed():
    cfg = ThereminConfig()
    v = play(synth_scan([(0.0, -0.35)], cfg), cfg)  # right of the rover, 35 cm out
    assert v.pitch_hand is not None
    assert v.pitch_hand.distance == pytest.approx(0.35 - HAND_RADIUS_M, abs=0.01)
    assert v.pitch_hand.angle_deg == pytest.approx(-90, abs=8)
    assert v.amp == 1.0 and v.freq_hz > 0


def test_synthetic_scan_works_with_other_offsets():
    cfg = ThereminConfig(forward_offset_deg=37.0, angle_sign=-1.0)
    v = play(synth_scan([(0.0, -0.3), (0.0, 0.3)], cfg), cfg)
    assert v.pitch_hand is not None and v.volume_hand is not None


def test_parse_hands_validates_and_clamps():
    assert parse_hands({"hands": [[0.1, -0.2], [9, -9]]}) == [(0.1, -0.2), (3.0, -3.0)]
    with pytest.raises(ValueError):
        parse_hands({"hands": [[math.nan, 0]]})
    with pytest.raises(ValueError):
        parse_hands({"hands": [[0, 0]] * 5})
    with pytest.raises(KeyError):
        parse_hands({})
    for bad in ([[]], [[1.0]], [[1, 2, 3]], [5]):
        with pytest.raises(ValueError):
            parse_hands({"hands": bad})


@pytest.fixture
def sim_server():
    cfg = ThereminConfig()
    received = []
    srv = ThereminServer(cfg, "127.0.0.1", 0, on_hands=received.append)
    srv.start()
    yield srv, cfg, received
    srv.stop()


def _url(srv, path):
    return f"http://127.0.0.1:{srv.port}{path}"


def test_page_and_config(sim_server):
    srv, cfg, _ = sim_server
    page = urllib.request.urlopen(_url(srv, "/"), timeout=5).read().decode()
    assert "LiDAR theremin" in page
    conf = json.loads(urllib.request.urlopen(_url(srv, "/config"), timeout=5).read())
    assert conf["sim"] is True and conf["far_m"] == cfg.far_m


def test_post_hands_reaches_simulator(sim_server):
    srv, _, received = sim_server
    req = urllib.request.Request(_url(srv, "/hands"), data=b'{"hands": [[0, -0.3]]}', method="POST",
                                 headers={"Content-Type": "application/json"})
    assert urllib.request.urlopen(req, timeout=5).status == 204
    assert received == [[(0.0, -0.3)]]


@pytest.mark.parametrize(
    "body",
    [
        b'{"nope": 1}',
        b'{"hands": [[]]}',
        b'not json',
        b'{"hands": [[' + b'9' * 400 + b', 0]]}',
        b'[' * 2000 + b']' * 2000,
    ],
)
def test_bad_post_is_rejected(sim_server, body):
    srv, _, received = sim_server
    req = urllib.request.Request(
        _url(srv, "/hands"),
        data=body,
        method="POST",
        headers={"Content-Type": "application/json"},
    )
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req, timeout=5)
    assert e.value.code == 400 and received == []
    assert e.value.headers.get("Connection", "").lower() == "close"


def test_post_hands_handles_recursion_error(sim_server, monkeypatch):
    import ugv_theremin.server as server_mod

    def boom(_raw):
        raise RecursionError("maximum recursion depth exceeded")

    srv, _, received = sim_server
    monkeypatch.setattr(server_mod.json, "loads", boom)
    req = urllib.request.Request(
        _url(srv, "/hands"),
        data=b'{"hands": [[0, -0.3]]}',
        method="POST",
        headers={"Content-Type": "application/json"},
    )
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req, timeout=5)
    assert e.value.code == 400 and received == []
    assert e.value.headers.get("Connection", "").lower() == "close"


@pytest.mark.parametrize("headers", [{}, {"Content-Type": "text/plain"}])
def test_post_hands_requires_json_content_type(sim_server, headers):
    srv, _, received = sim_server
    req = urllib.request.Request(
        _url(srv, "/hands"),
        data=b'{"hands": [[0, -0.3]]}',
        method="POST",
        headers=headers,
    )
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req, timeout=5)
    assert e.value.code == 415 and received == []
    assert e.value.headers.get("Connection", "").lower() == "close"


def test_connection_cap_rejects_excess_clients_and_recovers():
    cfg = ThereminConfig()
    srv = ThereminServer(cfg, "127.0.0.1", 0, max_connections=2, request_timeout=5.0)
    srv.start()
    streams = []
    try:
        streams.append(urllib.request.urlopen(_url(srv, "/events"), timeout=5))
        streams.append(urllib.request.urlopen(_url(srv, "/events"), timeout=5))
        srv.publish(play(synth_scan([(0.0, -0.3)], cfg), cfg))
        for resp in streams:
            line = b""
            while not line.startswith(b"data: "):
                line = resp.readline()
            assert line.startswith(b"data: ")
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(_url(srv, "/config"), timeout=5)
        assert e.value.code == 503
        streams.pop().close()
        deadline = time.monotonic() + 2.0
        while True:
            # Writing into a closed socket triggers RST on the first write and
            # raises BrokenPipeError/ConnectionResetError on the next write.
            srv.publish(play(synth_scan([(0.0, -0.3)], cfg), cfg))
            time.sleep(0.05)
            try:
                conf = json.loads(urllib.request.urlopen(_url(srv, "/config"), timeout=5).read())
                assert conf["sim"] is False
                break
            except urllib.error.HTTPError as exc:
                if exc.code != 503 or time.monotonic() >= deadline:
                    raise
    finally:
        for resp in streams:
            resp.close()
        srv.stop()


def test_idle_connection_times_out_and_frees_slot():
    srv = ThereminServer(ThereminConfig(), "127.0.0.1", 0, max_connections=1, request_timeout=0.3)
    srv.start()
    try:
        sock = socket.create_connection(("127.0.0.1", srv.port), timeout=2.0)
        try:
            assert sock.recv(1) == b""
        finally:
            sock.close()
        conf = json.loads(urllib.request.urlopen(_url(srv, "/config"), timeout=5).read())
        assert conf["sim"] is False
    finally:
        srv.stop()


def test_events_stream_a_voice(sim_server):
    srv, cfg, _ = sim_server
    resp = urllib.request.urlopen(_url(srv, "/events"), timeout=5)
    srv.publish(play(synth_scan([(0.0, -0.3)], cfg), cfg))
    line = b""
    while not line.startswith(b"data: "):
        line = resp.readline()
    msg = json.loads(line[len(b"data: "):])
    assert msg["freq_hz"] > 0 and msg["note"] and msg["pitch_hand"]["y"] < 0
    resp.close()


def test_host_header_rejects_dns_rebinding(sim_server):
    srv, _, _ = sim_server
    for path in ("/", "/config", "/events"):
        req = urllib.request.Request(_url(srv, path), headers={"Host": "evil.example"})
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(req, timeout=5)
        assert e.value.code == 403
        assert e.value.headers.get("Connection", "").lower() == "close"
    post_req = urllib.request.Request(
        _url(srv, "/hands"),
        data=b'{"hands": [[0, -0.3]]}',
        method="POST",
        headers={"Content-Type": "application/json", "Host": "evil.example"},
    )
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(post_req, timeout=5)
    assert e.value.code == 403
    ok_req = urllib.request.Request(_url(srv, "/config"), headers={"Host": f"localhost:{srv.port}"})
    assert json.loads(urllib.request.urlopen(ok_req, timeout=5).read())["sim"] is True


def test_rover_mode_has_no_hands_endpoint():
    srv = ThereminServer(ThereminConfig(), "127.0.0.1", 0)  # no on_hands: real LiDAR mode
    srv.start()
    try:
        req = urllib.request.Request(_url(srv, "/hands"), data=b'{"hands": []}', method="POST")
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(req, timeout=5)
        assert e.value.code == 404
        conf = json.loads(urllib.request.urlopen(_url(srv, "/config"), timeout=5).read())
        assert conf["sim"] is False
    finally:
        srv.stop()
