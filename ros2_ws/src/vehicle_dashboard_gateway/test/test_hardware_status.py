import json

from vehicle_dashboard_gateway.hardware_status import HardwareStatusCache


def _sample(age_s=0.25):
    return json.dumps({'version': 1, 'age_s': age_s, 'status': {'battery_v': 12.5}})


def test_hardware_status_accepts_valid_and_rejects_bad_json():
    cache = HardwareStatusCache()
    assert cache.message(0.0) == {'type': 'hardware_status', 'payload': None}
    assert cache.update(_sample(), 0.0)
    for data in ('{', '[]', '{"version": 2, "status": {}}', '{"version": 1, "status": []}'):
        assert not cache.update(data, 0.0)
    assert cache.message(0.0) == {
        'type': 'hardware_status',
        'payload': {'age_s': 0.25, 'status': {'battery_v': 12.5}},
    }


def test_hardware_status_expires():
    cache = HardwareStatusCache()
    assert cache.update(_sample(), 0.0)
    assert cache.message(1.4)['payload'] is not None
    assert not cache.update('{', 1.4)
    assert cache.message(1.6)['payload'] is None


def test_age_includes_time_since_receipt():
    cache = HardwareStatusCache()
    assert cache.update(_sample(), 10.0)
    assert cache.message(10.5)['payload']['age_s'] == 0.75


def test_hardware_status_rejects_invalid_age():
    cache = HardwareStatusCache()
    for age in (None, True, -1, float('nan'), float('inf'), '0.25'):
        assert not cache.update(_sample(age), 0.0)
