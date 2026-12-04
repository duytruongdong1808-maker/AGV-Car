import pytest

from vehicle_dashboard_gateway.protocol import ProtocolError
from vehicle_dashboard_gateway.security import load_json_object


def test_json_parser_rejects_duplicate_fields_and_oversize_messages():
    with pytest.raises(ProtocolError, match='duplicate'):
        load_json_object('{"type":"soft_stop","type":"navigate_goal"}')
    with pytest.raises(ProtocolError, match='too large'):
        load_json_object('{"padding":"' + ('x' * 66_000) + '"}')
