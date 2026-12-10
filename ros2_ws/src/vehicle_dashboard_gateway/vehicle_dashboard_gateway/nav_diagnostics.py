"""Bounded best-effort logging outside navigation control callbacks."""

from collections import deque
from collections.abc import Callable
from threading import Condition, Thread


NAV_LOG_QUEUE_CAPACITY = 256
NAV_LOG_SHUTDOWN_WAIT_S = 0.25


class NavDiagnosticSink:
    def __init__(self, warning: Callable[[str], object], *, capacity: int = NAV_LOG_QUEUE_CAPACITY):
        if capacity < 1:
            raise ValueError('navigation diagnostic capacity must be positive')
        self._warning = warning
        self._capacity = capacity
        self._queue: deque[str] = deque()
        self._condition = Condition()
        self._closed = False
        self._dropped = 0
        self._thread = Thread(target=self._run, name='nav-diagnostic-log', daemon=True)
        self._thread.start()

    def submit(self, message: str) -> None:
        """Enqueue without ever waiting for the logging destination."""
        with self._condition:
            if self._closed:
                return
            if len(self._queue) >= self._capacity:
                self._dropped += 1
                return
            self._queue.append(message)
            self._condition.notify()

    def close(self) -> None:
        """Drain if possible, but do not let a broken sink delay shutdown."""
        with self._condition:
            self._closed = True
            self._condition.notify()
        self._thread.join(timeout=NAV_LOG_SHUTDOWN_WAIT_S)

    def _emit(self, message: str) -> None:
        try:
            self._warning(message)
        except Exception:
            # A failing diagnostic destination cannot affect motion control.
            pass

    def _run(self) -> None:
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._queue or self._closed)
                if not self._queue:
                    return
                message = self._queue.popleft()
                dropped = self._dropped
                self._dropped = 0
            if dropped:
                self._emit(f'nav_gateway_diagnostics_dropped count={dropped}')
            self._emit(message)
