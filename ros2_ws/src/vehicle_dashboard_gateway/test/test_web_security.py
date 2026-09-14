import pytest

from vehicle_dashboard_gateway.protocol import ProtocolError
from vehicle_dashboard_gateway.security import load_json_object, valid_origin


@pytest.mark.parametrize(
    'origin',
    ['http://127.0.0.1:8765', 'http://localhost:8765'],
)
def test_only_loopback_dashboard_origins_are_allowed(origin):
    assert valid_origin(origin)


@pytest.mark.parametrize(
    'origin',
    [None, 'null', 'https://127.0.0.1:8765', 'http://127.0.0.1:9000', 'http://example.com:8765'],
)
def test_nonlocal_or_mismatched_origins_are_rejected(origin):
    assert not valid_origin(origin)


def test_json_parser_rejects_duplicate_fields_and_oversize_messages():
    with pytest.raises(ProtocolError, match='duplicate'):
        load_json_object('{"type":"soft_stop","type":"navigate_goal"}')
    with pytest.raises(ProtocolError, match='too large'):
        load_json_object('{"padding":"' + ('x' * 66_000) + '"}')
