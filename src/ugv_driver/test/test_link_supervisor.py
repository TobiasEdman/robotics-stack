"""Tests for ``ugv_driver.link_supervisor``: bounded connect retry and reconnect.

No ROS and no hardware. The TCP tests use a local endpoint that, like
mock_esp32 in sim CI, may start listening after the driver first tries
it. They run over two link implementations: a raw-socket stand-in for
pyserial's ``socket://`` port (always), and real pyserial through
``SerialLink.open`` (skipped when pyserial is not installed).

Every step is ordered by an observed event (a logged attempt, an
accepted connection, a state change), never by a sleep; ``wait_for``
only bounds how long a test waits for that event before failing.
"""
from __future__ import annotations

import socket
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver import protocol  # noqa: E402
from ugv_driver.link_supervisor import (  # noqa: E402
    ConnectPolicy,
    LinkSupervisor,
    connect_with_retry,
)
from ugv_driver.serial_link import SerialLink  # noqa: E402

FAST = ConnectPolicy(timeout_sec=10.0, initial_delay_sec=0.02, max_delay_sec=0.1)


class RecordingLogger:
    def __init__(self) -> None:
        self.records: list[tuple[str, str]] = []
        self._lock = threading.Lock()

    def _add(self, level: str, msg: str) -> None:
        with self._lock:
            self.records.append((level, msg))

    def debug(self, msg: str) -> None:
        self._add("debug", msg)

    def info(self, msg: str) -> None:
        self._add("info", msg)

    def warning(self, msg: str) -> None:
        self._add("warning", msg)

    def error(self, msg: str) -> None:
        self._add("error", msg)

    def at(self, level: str) -> list[str]:
        with self._lock:
            return [m for lvl, m in self.records if lvl == level]


def wait_for(predicate, timeout: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _shut(sock: socket.socket) -> None:
    """Shut down, then close.

    On Linux, close() alone does not end a TCP connection while another
    thread is blocked in recv() on it: no FIN is sent and the peer never
    sees EOF. shutdown() always sends it and wakes the blocked recv().
    """
    try:
        sock.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass  # not connected, or a listening socket on macOS
    sock.close()


class Endpoint:
    """TCP stand-in for mock_esp32 that can listen late and drop clients.

    ``accept_gate``, when given, holds the accept thread until it is set,
    so a client is connected (by the kernel backlog) before the endpoint
    has recorded it.
    """

    def __init__(self, port: int, accept_gate: threading.Event | None = None) -> None:
        self.port = port
        self.accept_gate = accept_gate
        self._lock = threading.Lock()
        self._connections: list[bytearray] = []
        self._clients: list[tuple[socket.socket, threading.Thread]] = []
        self._server: socket.socket | None = None
        self._acceptor: threading.Thread | None = None

    def listen(self) -> None:
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", self.port))
        srv.listen()
        srv.settimeout(0.05)
        self._server = srv
        self._acceptor = threading.Thread(target=self._accept, args=(srv,), daemon=True)
        self._acceptor.start()

    def stop_listening(self) -> None:
        """Return only once the port no longer accepts connections."""
        srv, self._server = self._server, None
        if srv is not None:
            _shut(srv)
        acceptor, self._acceptor = self._acceptor, None
        if acceptor is not None:
            acceptor.join(5.0)
            assert not acceptor.is_alive(), "accept thread did not stop"

    def drop_clients(self) -> None:
        """Close every accepted connection and wait for its reader to end."""
        with self._lock:
            clients, self._clients = self._clients, []
        for sock, reader in clients:
            _shut(sock)
            reader.join(5.0)
            assert not reader.is_alive(), "client reader did not stop"

    def wait_clients(self, count: int) -> None:
        """Wait until ``count`` connections have been accepted and recorded."""
        assert wait_for(lambda: self.connection_count() >= count), (
            f"expected {count} accepted connection(s), have {self.connection_count()}"
        )

    def connection_count(self) -> int:
        with self._lock:
            return len(self._connections)

    def received(self, index: int) -> bytes:
        self.wait_clients(index + 1)
        with self._lock:
            return bytes(self._connections[index])

    def client_socket(self, index: int) -> socket.socket:
        self.wait_clients(index + 1)
        with self._lock:
            return self._clients[index][0]

    def close(self) -> None:
        if self.accept_gate is not None:
            self.accept_gate.set()
        self.stop_listening()
        self.drop_clients()

    def _accept(self, srv: socket.socket) -> None:
        if self.accept_gate is not None:
            self.accept_gate.wait()
        while self._server is srv:
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            buf = bytearray()
            reader = threading.Thread(target=self._read, args=(conn, buf), daemon=True)
            with self._lock:
                self._connections.append(buf)
                self._clients.append((conn, reader))
            reader.start()

    def _read(self, conn: socket.socket, buf: bytearray) -> None:
        while True:
            try:
                data = conn.recv(4096)
            except OSError:
                return
            if not data:
                return
            with self._lock:
                buf.extend(data)


class SocketStream:
    """Raw-socket stand-in for pyserial's ``socket://`` port.

    Same semantics the supervisor relies on: a non-blocking read that
    returns b"" when idle and raises once the peer has closed.
    """

    def __init__(self, sock: socket.socket) -> None:
        sock.setblocking(False)
        self._sock = sock

    def read(self, n: int) -> bytes:
        try:
            data = self._sock.recv(n)
        except BlockingIOError:
            return b""
        if not data:
            raise ConnectionError("socket disconnected")
        return data

    def write(self, data: bytes) -> int:
        self._sock.sendall(data)
        return len(data)

    def flush(self) -> None:
        pass

    def close(self) -> None:
        _shut(self._sock)


def raw_socket_opener(port: int):
    def open_link() -> SerialLink:
        return SerialLink(SocketStream(socket.create_connection(("127.0.0.1", port), 1.0)))
    return open_link


def pyserial_opener(port: int):
    pytest.importorskip("serial")
    return lambda: SerialLink.open(f"socket://127.0.0.1:{port}", 115200)


@pytest.fixture(params=["raw-socket", "pyserial"])
def opener_factory(request):
    return raw_socket_opener if request.param == "raw-socket" else pyserial_opener


@pytest.fixture
def endpoint():
    ep = Endpoint(free_port())
    yield ep
    ep.close()


def refused_attempts(log: RecordingLogger) -> int:
    return sum("failed" in m for m in log.at("warning"))


# --- ConnectPolicy ------------------------------------------------------------


def test_backoff_doubles_up_to_the_cap():
    delays = ConnectPolicy(timeout_sec=1.0, initial_delay_sec=0.1, max_delay_sec=0.5).delays()
    assert [round(next(delays), 6) for _ in range(5)] == [0.1, 0.2, 0.4, 0.5, 0.5]


@pytest.mark.parametrize(
    "kwargs",
    [
        {"timeout_sec": -1.0},
        {"timeout_sec": float("nan")},
        {"timeout_sec": float("inf")},
        {"initial_delay_sec": 0.0},
        {"initial_delay_sec": 1.0, "max_delay_sec": 0.5},
    ],
)
def test_policy_rejects_invalid_values(kwargs):
    with pytest.raises(ValueError):
        ConnectPolicy(**kwargs)


# --- connect_with_retry on a simulated clock --------------------------------


class SimClock:
    """Fake monotonic clock; ``wait`` advances it like a slightly late timer."""

    def __init__(self, overshoot: float = 0.005) -> None:
        self.now = 0.0
        self.overshoot = overshoot

    def __call__(self) -> float:
        return self.now

    # The two Event methods connect_with_retry uses.
    def is_set(self) -> bool:
        return False

    def wait(self, delay: float) -> bool:
        self.now += delay + self.overshoot
        return False


def test_no_attempt_starts_after_the_deadline():
    """Regression: an attempt at 0.105 s was accepted for a 0.1 s budget."""
    clock = SimClock()
    starts: list[float] = []

    def opener():
        starts.append(clock.now)
        if len(starts) == 1:
            raise ConnectionRefusedError(111, "Connection refused")
        return "link"

    log = RecordingLogger()
    result = connect_with_retry(opener, ConnectPolicy(timeout_sec=0.1), clock, log, "t",
                                clock=clock)
    assert starts == [0.0]
    assert result is None
    assert "giving up after 1 attempt in 0.1 s" in log.at("error")[0]


@pytest.mark.parametrize("timeout", [0.0, 0.05, 0.1, 0.25, 1.0, 3.7, 30.0])
@pytest.mark.parametrize("overshoot", [0.0, 0.005])
def test_every_attempt_starts_inside_the_budget(timeout, overshoot):
    clock = SimClock(overshoot)
    starts: list[float] = []

    def opener():
        starts.append(clock.now)
        raise ConnectionRefusedError(111, "Connection refused")

    log = RecordingLogger()
    assert connect_with_retry(opener, ConnectPolicy(timeout_sec=timeout), clock, log, "t",
                              clock=clock) is None
    assert starts[0] == 0.0
    assert all(s < timeout for s in starts[1:]), starts
    assert len(log.at("error")) == 1


def test_an_attempt_started_in_budget_may_finish_after_it():
    """The deadline bounds when attempts start, not how long an open takes."""
    clock = SimClock(overshoot=0.0)

    def slow_opener():
        clock.now += 2.0  # e.g. a TCP connect that takes 2 s to succeed
        return "link"

    assert connect_with_retry(slow_opener, ConnectPolicy(timeout_sec=0.5), clock,
                              RecordingLogger(), "t", clock=clock) == "link"


def test_retries_refused_connection_until_it_opens():
    log = RecordingLogger()
    calls = []

    def opener():
        calls.append(1)
        if len(calls) < 3:
            raise ConnectionRefusedError(111, "Connection refused")
        return "link"

    clock = SimClock()
    link = connect_with_retry(opener, FAST, clock, log, "socket://x @ 115200", clock=clock)
    assert link == "link"
    assert len(calls) == 3
    assert len(log.at("warning")) == 2
    assert "attempt 1 failed" in log.at("warning")[0]
    assert log.at("info") == ["opened serial socket://x @ 115200 after 3 attempts"]
    assert log.at("error") == []


def test_gives_up_after_the_time_budget():
    clock = SimClock()
    calls = []

    def opener():
        calls.append(clock.now)
        raise ConnectionRefusedError(111, "Connection refused")

    log = RecordingLogger()
    policy = ConnectPolicy(timeout_sec=0.3, initial_delay_sec=0.02, max_delay_sec=0.05)
    assert connect_with_retry(opener, policy, clock, log, "t", clock=clock) is None
    assert len(calls) >= 3
    assert clock.now >= 0.3
    assert len(log.at("error")) == 1
    assert f"giving up after {len(calls)} attempts in 0.3 s" in log.at("error")[0]


def test_zero_timeout_is_a_single_attempt():
    log = RecordingLogger()
    calls = []

    def opener():
        calls.append(1)
        raise ConnectionRefusedError(111, "Connection refused")

    assert connect_with_retry(opener, ConnectPolicy(timeout_sec=0.0), threading.Event(),
                              log, "t") is None
    assert len(calls) == 1
    assert log.at("warning") == []
    assert "giving up after 1 attempt in 0 s" in log.at("error")[0]


def test_configuration_errors_are_not_retried():
    log = RecordingLogger()
    calls = []

    def opener():
        calls.append(1)
        raise ValueError("invalid URL, protocol 'bogus' not known")

    assert connect_with_retry(opener, FAST, threading.Event(), log, "t") is None
    assert len(calls) == 1
    assert "not retrying" in log.at("error")[0]


def test_stop_interrupts_the_backoff_wait():
    stop = threading.Event()
    waiting = threading.Event()

    def opener():
        waiting.set()
        raise ConnectionRefusedError(111, "Connection refused")

    policy = ConnectPolicy(timeout_sec=600.0, initial_delay_sec=300.0, max_delay_sec=300.0)
    result: list = []
    worker = threading.Thread(
        target=lambda: result.append(
            connect_with_retry(opener, policy, stop, RecordingLogger(), "t")
        )
    )
    worker.start()
    assert waiting.wait(10.0)
    stop.set()
    worker.join(10.0)  # without the interrupt this would take 300 s
    assert not worker.is_alive()
    assert result == [None]


# --- LinkSupervisor with scripted links -------------------------------------


class ScriptedLink:
    def __init__(self, fail_writes: bool = False) -> None:
        self.fail_writes = fail_writes
        self.written: list[dict] = []
        self.close_calls = 0

    @property
    def closed(self) -> bool:
        return self.close_calls > 0

    def write_command(self, command: dict) -> int:
        if self.fail_writes:
            raise OSError(32, "Broken pipe")
        self.written.append(command)
        return 1

    def read_command(self):
        return None

    def close(self) -> None:
        self.close_calls += 1


class BlockingWriteLink(ScriptedLink):
    """A write that hangs until the link is closed, like a stalled port."""

    def __init__(self) -> None:
        super().__init__()
        self.entered = threading.Event()
        self._released = threading.Event()

    def write_command(self, command: dict) -> int:
        self.entered.set()
        self._released.wait()
        raise OSError(9, "Bad file descriptor")  # the port was closed under us

    def close(self) -> None:
        super().close()
        self._released.set()

    def release(self) -> None:
        self._released.set()


def test_stop_closes_a_link_blocked_in_write():
    """Regression: stop() waited on send()'s lock and never closed the link."""
    link = BlockingWriteLink()
    sup = LinkSupervisor(lambda: link, FAST, RecordingLogger(), "blocked")
    sup.start()
    sent: list[bool] = []
    writer = threading.Thread(target=lambda: sent.append(sup.send(protocol.build_drive(0.1, 0.1))))
    stopper = threading.Thread(target=lambda: sup.stop(timeout=0.05))
    try:
        assert wait_for(lambda: sup.connected)
        writer.start()
        assert link.entered.wait(10.0)
        stopper.start()
        stopper.join(10.0)
        assert not stopper.is_alive(), "stop() blocked behind the stalled write"
        assert link.close_calls == 1
        writer.join(10.0)
        assert not writer.is_alive()
        assert sent == [False]
        assert not sup.is_alive()
    finally:
        link.release()
        for thread in (writer, stopper):
            if thread.ident is not None:
                thread.join(1.0)


def test_each_link_is_closed_exactly_once():
    links = [ScriptedLink(fail_writes=True), ScriptedLink()]
    opened = []

    def opener():
        link = links[len(opened)]
        opened.append(link)
        return link

    log = RecordingLogger()
    sup = LinkSupervisor(opener, FAST, log, "w")
    sup.start()
    try:
        assert wait_for(lambda: sup.connected)
        assert not sup.send(protocol.build_drive(0.1, 0.1))
        assert wait_for(lambda: len(opened) == 2 and sup.connected)
        assert sup.send(protocol.build_drive(0.3, 0.3))
        assert links[1].written == [protocol.build_drive(0.3, 0.3)]
        assert any("write failed" in m for m in log.at("error"))
    finally:
        sup.stop()
    assert [link.close_calls for link in links] == [1, 1]


class FeedbackLink(ScriptedLink):
    """Delivers a fixed list of feedback messages, then nothing."""

    def __init__(self, messages: list[dict]) -> None:
        super().__init__()
        self._messages = list(messages)
        self._lock = threading.Lock()

    def read_command(self):
        with self._lock:
            return self._messages.pop(0) if self._messages else None


def test_a_raising_feedback_handler_does_not_end_the_link():
    """Regression: an exception in on_message ended the supervisor thread."""
    messages = [{"T": 1001, "n": i} for i in range(6)]
    link = FeedbackLink(messages)
    seen: list[int] = []

    def handler(msg: dict) -> None:
        if msg["n"] in (1, 2, 4):
            raise RuntimeError("publish after shutdown")
        seen.append(msg["n"])

    log = RecordingLogger()
    sup = LinkSupervisor(lambda: link, FAST, log, "fb", on_message=handler)
    sup.start()
    try:
        assert wait_for(lambda: seen == [0, 3, 5])
        assert sup.is_alive() and sup.connected
        assert sup.send(protocol.build_drive(0.0, 0.0))
        failures = [m for m in log.at("error") if "feedback handler failed" in m]
        # Logged once per run of failures: n=1..2 is one run, n=4 another.
        assert len(failures) == 2, failures
    finally:
        sup.stop()
    assert link.close_calls == 1


def test_a_link_that_opens_after_stop_is_closed_and_never_used():
    may_open = threading.Event()
    opening = threading.Event()
    link = ScriptedLink()

    def opener():
        opening.set()
        may_open.wait()
        return link

    sup = LinkSupervisor(opener, FAST, RecordingLogger(), "late-open")
    sup.start()
    try:
        assert opening.wait(10.0)
        sup.stop(timeout=0.05)  # the open is still in progress
        may_open.set()
        assert wait_for(lambda: not sup.is_alive())
        assert link.close_calls == 1
        assert not sup.connected
        assert not sup.send(protocol.build_drive(0.1, 0.1))
        assert link.written == []
    finally:
        may_open.set()


def test_send_without_a_link_is_dry():
    sup = LinkSupervisor(lambda: ScriptedLink(), FAST, RecordingLogger(), "dry")
    assert not sup.connected
    assert not sup.send(protocol.build_drive(0.1, 0.1))


# --- LinkSupervisor against a TCP endpoint ----------------------------------


def test_connects_once_a_late_endpoint_listens(endpoint, opener_factory):
    log = RecordingLogger()
    sup = LinkSupervisor(opener_factory(endpoint.port), FAST, log, "late")
    sup.start()
    try:
        # Listen only after the driver has been refused at least once.
        assert wait_for(lambda: refused_attempts(log) >= 1)
        assert not sup.connected
        endpoint.listen()
        assert wait_for(lambda: sup.connected)
        cmd = protocol.build_drive(0.4, 0.4)
        assert sup.send(cmd)
        # The bytes on the wire are exactly the unchanged protocol encoding.
        assert wait_for(lambda: endpoint.received(0) == protocol.encode(cmd))
    finally:
        sup.stop()
    assert not sup.is_alive()


def test_late_endpoint_with_a_delayed_accept(opener_factory):
    """Regression: the client connects before the endpoint records it."""
    gate = threading.Event()
    ep = Endpoint(free_port(), accept_gate=gate)
    log = RecordingLogger()
    sup = LinkSupervisor(opener_factory(ep.port), FAST, log, "gated")
    try:
        ep.listen()
        sup.start()
        assert wait_for(lambda: sup.connected)  # via the kernel backlog
        assert ep.connection_count() == 0  # not accepted yet
        cmd = protocol.build_drive(0.2, 0.2)
        assert sup.send(cmd)
        gate.set()
        assert wait_for(lambda: ep.received(0) == protocol.encode(cmd))
    finally:
        sup.stop()
        ep.close()


def test_gives_up_cleanly_when_nothing_ever_listens(endpoint, opener_factory):
    log = RecordingLogger()
    policy = ConnectPolicy(timeout_sec=0.3, initial_delay_sec=0.02, max_delay_sec=0.05)
    sup = LinkSupervisor(opener_factory(endpoint.port), policy, log, "never")
    sup.start()
    assert wait_for(lambda: not sup.is_alive())
    assert not sup.connected
    assert not sup.send(protocol.build_drive(0.4, 0.4))
    assert any("giving up" in m for m in log.at("error"))
    sup.stop()


def test_stop_ends_the_retry_loop(endpoint, opener_factory):
    log = RecordingLogger()
    policy = ConnectPolicy(timeout_sec=600.0, initial_delay_sec=300.0, max_delay_sec=300.0)
    sup = LinkSupervisor(opener_factory(endpoint.port), policy, log, "stop")
    sup.start()
    assert wait_for(lambda: refused_attempts(log) >= 1)  # now in a 300 s backoff
    sup.stop(timeout=10.0)
    assert not sup.is_alive()


def test_reconnects_after_a_loss_without_replaying_commands(endpoint, opener_factory):
    log = RecordingLogger()
    sup = LinkSupervisor(opener_factory(endpoint.port), FAST, log, "flaky")
    endpoint.listen()
    sup.start()
    try:
        assert wait_for(lambda: sup.connected)
        endpoint.wait_clients(1)
        # The peer goes away: no listener, and the accepted connection is
        # shut down. Both calls return only when that has happened.
        endpoint.stop_listening()
        endpoint.drop_clients()
        assert wait_for(lambda: not sup.connected)
        assert wait_for(lambda: refused_attempts(log) >= 1)
        dropped = protocol.build_drive(1.0, 1.0)
        assert not sup.send(dropped)
        endpoint.listen()
        assert wait_for(lambda: sup.connected)
        endpoint.wait_clients(2)
        fresh = protocol.build_drive(0.2, 0.2)
        assert sup.send(fresh)
        # Exactly the fresh command: a replayed `dropped` would precede it.
        assert wait_for(lambda: endpoint.received(1) == protocol.encode(fresh))
        assert any("link lost; reconnecting" in m for m in log.at("warning"))
    finally:
        sup.stop()


def test_feedback_lines_reach_on_message(endpoint, opener_factory):
    got: list[dict] = []
    sup = LinkSupervisor(
        opener_factory(endpoint.port), FAST, RecordingLogger(), "fb", on_message=got.append
    )
    endpoint.listen()
    sup.start()
    try:
        endpoint.client_socket(0).sendall(b'{"T":1003}\n')
        assert wait_for(lambda: got == [{"T": 1003}])
    finally:
        sup.stop()
