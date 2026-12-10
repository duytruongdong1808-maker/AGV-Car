import pytest

from vehicle_dashboard_gateway.protocol import ProtocolError
from vehicle_dashboard_gateway.security import load_json_object


def test_json_parser_rejects_duplicate_fields_and_oversize_messages():
    with pytest.raises(ProtocolError, match='duplicate'):
        load_json_object('{"type":"soft_stop","type":"navigate_goal"}')
    with pytest.raises(ProtocolError, match='too large'):
        load_json_object('{"padding":"' + ('x' * 66_000) + '"}')


def test_only_current_goal_stamp_can_label_operator_admission_diagnostic():
    import json
    from threading import Lock
    from types import SimpleNamespace

    pytest.importorskip('rclpy')
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    state = SimpleNamespace(
        _lock=Lock(),
        _current_nav_attempt={'goal_stamp': '42.000000123', 'request_id': 'attempt-1'},
        _last_admission_diagnostic=None,
    )

    def publish(stamp, reason='goal_fence_present'):
        DashboardGateway._on_admission_diagnostic(state, SimpleNamespace(data=json.dumps({
            'goal_stamp': stamp, 'reason': reason, 'detail': '',
        })))

    publish('42.000000122')
    assert state._last_admission_diagnostic is None
    publish('42.000000123')
    assert state._last_admission_diagnostic == {
        'request_id': 'attempt-1', 'reason': 'goal_fence_present', 'detail': '',
    }
    publish('42.000000124', 'smoother_handoff_pending')
    assert state._last_admission_diagnostic['reason'] == 'goal_fence_present'
