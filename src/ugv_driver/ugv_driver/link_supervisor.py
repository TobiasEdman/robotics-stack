"""Keep the ESP32 link open: bounded retry at startup and after a loss.

The driver used to open the link once, in its constructor. If the ESP32
(or, in sim, mock_esp32's TCP listener) was not ready at that instant, the
driver stayed in dry mode for good. ``LinkSupervisor`` owns the link on a
background thread instead:

* It opens the link with exponential backoff (``initial_delay_sec``,
  doubling, capped at ``max_delay_sec``). No attempt starts once
  ``timeout_sec`` has passed; then it gives up, logs an error and leaves
  the driver in dry mode. An open already in progress at the deadline is
  allowed to finish (pyserial bounds a ``socket://`` connect at 5 s), and
  its link is used if it succeeds.
* After a read or write failure it closes the link and starts a new,
  equally bounded, connection attempt.
* A command sent while no link is open is dropped, never queued, so
  nothing stale reaches the motors after a reconnect.
* ``stop()`` interrupts a backoff wait at once, and closes the link even
  while a write is blocked on it, which makes that write fail.

Each link has one owner that closes it: whoever detaches it from the
supervisor (``stop()``, a failed ``send()``, or a failed read), or the
supervisor thread itself for a link that finished opening after
``stop()``. Writes are serialized by their own lock; ``stop()`` never
takes it.

Only ``OSError`` (pyserial's ``SerialException`` is one) is retried. Any
other exception from the opener, such as a missing pyserial or an
unknown URL scheme, is a configuration error that waiting cannot fix.

The module has no ROS imports, so it is unit tested without rclpy. The
logger is any object with ``debug``/``info``/``warning``/``error``
methods: an rclpy logger or a ``logging.Logger``.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Iterator, Optional


@dataclass(frozen=True)
class ConnectPolicy:
    """How long, and how often, to try opening the link.

    ``timeout_sec`` is the budget for one connection episode (startup, or
    recovery after a loss): the first attempt always runs, and no later
    attempt starts once it has passed. 0 means a single attempt. It does
    not cut short an open that is already in progress.
    """

    timeout_sec: float = 30.0
    initial_delay_sec: float = 0.1
    max_delay_sec: float = 2.0

    def __post_init__(self) -> None:
        for name in ("timeout_sec", "initial_delay_sec", "max_delay_sec"):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and >= 0, got {value!r}")
        if self.initial_delay_sec <= 0:
            raise ValueError("initial_delay_sec must be > 0")
        if self.max_delay_sec < self.initial_delay_sec:
            raise ValueError("max_delay_sec must be >= initial_delay_sec")

    def delays(self) -> Iterator[float]:
        """Yield the backoff schedule: initial, doubling, capped (endless)."""
        delay = self.initial_delay_sec
        while True:
            yield delay
            delay = min(delay * 2.0, self.max_delay_sec)


def connect_with_retry(
    opener: Callable[[], Any],
    policy: ConnectPolicy,
    stop: threading.Event,
    logger: Any,
    target: str,
    clock: Callable[[], float] = time.monotonic,
) -> Optional[Any]:
    """Call ``opener`` until it returns a link, the budget ends or ``stop`` is set.

    Returns the link, or ``None`` when giving up or stopping. Every attempt
    after the first starts strictly before the deadline.
    """
    deadline = clock() + policy.timeout_sec
    delays = policy.delays()
    attempt = 0
    last_error: Optional[OSError] = None
    while not stop.is_set():
        if attempt and clock() >= deadline:
            plural = "s" if attempt > 1 else ""
            logger.error(
                f"serial {target}: giving up after {attempt} attempt{plural} in "
                f"{policy.timeout_sec:g} s, last error {last_error!r}; driver stays "
                "in dry mode (restart the node to retry)"
            )
            return None
        attempt += 1
        try:
            link = opener()
        except OSError as exc:
            last_error = exc
            remaining = deadline - clock()
            if remaining > 0:
                delay = min(next(delays), remaining)
                logger.warning(
                    f"serial {target}: attempt {attempt} failed: {exc!r}; "
                    f"retrying in {delay:.2f} s ({remaining:.1f} s left)"
                )
                stop.wait(delay)
            continue
        except Exception as exc:  # noqa: BLE001 — e.g. pyserial missing, bad URL
            logger.error(
                f"serial {target}: cannot open: {exc!r}; not retrying, "
                "driver stays in dry mode"
            )
            return None
        suffix = f" after {attempt} attempts" if attempt > 1 else ""
        logger.info(f"opened serial {target}{suffix}")
        return link
    return None


class LinkSupervisor:
    """Own the link on a background thread; reconnect after a loss.

    ``opener`` returns an object with ``write_command(dict)``,
    ``read_command() -> dict | None`` and ``close()``, such as a
    ``SerialLink``. ``on_message`` receives each decoded feedback line on
    the supervisor thread.
    """

    def __init__(
        self,
        opener: Callable[[], Any],
        policy: ConnectPolicy,
        logger: Any,
        target: str,
        on_message: Optional[Callable[[dict], None]] = None,
        poll_sec: float = 0.01,
    ) -> None:
        self._opener = opener
        self._policy = policy
        self._log = logger
        self._target = target
        self._on_message = on_message
        self._poll = poll_sec
        self._lock = threading.Lock()  # guards _link only; never held during I/O
        self._write_lock = threading.Lock()  # one write at a time; stop() never takes it
        self._link: Optional[Any] = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="ugv-link", daemon=True)

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._link is not None

    def is_alive(self) -> bool:
        """Whether the supervisor thread is still connecting or reading."""
        return self._thread.is_alive()

    def start(self) -> None:
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        """Stop retrying and reading, close the link, then join the thread.

        The link is closed before the join and without the write lock, so a
        write blocked on it fails instead of holding up shutdown. ``timeout``
        bounds only the join: an open still in progress may outlast it, and
        the thread closes that link when it arrives.
        """
        self._stop.set()
        link = self._detach()
        if link is not None:
            self._close(link)
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout)

    def send(self, command: dict) -> bool:
        """Write ``command`` if a link is open. Returns whether it was written."""
        with self._write_lock:
            with self._lock:
                link = self._link
            if link is None:
                self._log.debug(f"dry: {command}")
                return False
            try:
                link.write_command(command)
                return True
            except Exception as exc:  # noqa: BLE001
                error = exc
        if self._detach(link) is link:
            self._log.error(f"write failed: {error!r}; dropping the link to reconnect")
            self._close(link)
        else:  # stop() or a failed read detached and closed it first
            self._log.debug(f"write failed on a link already closed: {error!r}")
        return False

    def _detach(self, expected: Optional[Any] = None) -> Optional[Any]:
        """Take the current link out of service; the caller then owns closing it.

        With ``expected``, detach only if that link is still the current
        one. Returns the detached link, or ``None`` if there was nothing to
        detach (someone else already owns it).
        """
        with self._lock:
            link = self._link
            if link is None or (expected is not None and link is not expected):
                return None
            self._link = None
            return link

    # --- supervisor thread ------------------------------------------------

    def _run(self) -> None:
        while not self._stop.is_set():
            link = connect_with_retry(
                self._opener, self._policy, self._stop, self._log, self._target
            )
            if link is None:
                return
            with self._lock:
                # Checked under the lock stop() takes to detach, so either
                # stop() sees this link and closes it, or this thread does.
                stopping = self._stop.is_set()
                if not stopping:
                    self._link = link
            if stopping:
                self._close(link)
                return
            self._pump(link)
            if not self._stop.is_set():
                self._log.warning(f"serial {self._target}: link lost; reconnecting")

    def _pump(self, link: Any) -> None:
        """Read feedback until stop, a read failure, or someone detaches the link.

        A handler that raises does not end the loop: the message is dropped,
        and the failure is logged once per run of consecutive failures.
        """
        handler_failing = False
        while not self._stop.is_set():
            with self._lock:
                if self._link is not link:
                    return
            try:
                msg = link.read_command()
            except Exception as exc:  # noqa: BLE001
                if self._detach(link) is link:
                    self._log.error(f"feedback read failed: {exc!r}")
                    self._close(link)
                return
            if msg is None:
                self._stop.wait(self._poll)
            elif self._on_message is not None:
                try:
                    self._on_message(msg)
                except Exception as exc:  # noqa: BLE001
                    if not handler_failing:
                        self._log.error(f"feedback handler failed: {exc!r}")
                    handler_failing = True
                else:
                    handler_failing = False

    def _close(self, link: Any) -> None:
        try:
            link.close()
        except Exception as exc:  # noqa: BLE001
            self._log.debug(f"close failed: {exc!r}")
