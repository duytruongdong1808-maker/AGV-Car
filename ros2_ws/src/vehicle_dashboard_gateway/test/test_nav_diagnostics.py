"""Backpressure tests for navigation diagnostics."""

from threading import Event

from vehicle_dashboard_gateway.nav_diagnostics import NavDiagnosticSink


def test_full_queue_drops_new_logs_and_reports_count_without_blocking():
    entered, release = Event(), Event()
    seen = []

    def warning(message):
        if message == 'in flight':
            entered.set()
            release.wait(timeout=3)
        seen.append(message)

    sink = NavDiagnosticSink(warning, capacity=1)
    try:
        sink.submit('in flight')
        assert entered.wait(timeout=2)
        sink.submit('queued')
        sink.submit('discard 1')
        sink.submit('discard 2')
    finally:
        release.set()
        sink.close()

    assert seen == ['in flight', 'nav_gateway_diagnostics_dropped count=2', 'queued']
    sink.submit('closed')
    assert len(seen) == 3
