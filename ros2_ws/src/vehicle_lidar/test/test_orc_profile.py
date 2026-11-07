import copy
import math
import pytest
from vehicle_lidar.protocol import check_start_safety, ProtocolError, orc_power_allowed, validate_scan
from test_reference_host import make_scan


def identity():
    common = dict(protocol="lds02rr-usb.v1", firmware="orc-lds02rr-8", target_board="ORC_K2",
                  lidar_model="LDS02RR", motor="STOP", rx_gpio=9, pwm_gpio=8, dir_gpio=-1,
                  motor_port="D5", motor_driver="TB6612FNG", motor_power_validated=False,
                  motor_bench_override=True, motor_control="pid", max_duty=1.0, target_hz=5.0,
                  firmware_control_revision=3,
                  uart_baud=115200, scan_slots=360, range_unit="mm",
                  angle_mapping="driver_callback_degrees", invalid_range_mm=0,
                  mac="00:11:22:33:44:55", pwm_ready=True, pwm_fault=False)
    return dict(common, type="hello"), dict(common, type="status")


def test_v8_pid_bench_profile_defaults_to_5hz_without_voltage_validation():
    hello, status = identity()
    check_start_safety(hello, status, "ORC_K2")
    assert status["motor_power_validated"] is False
    assert status["motor_bench_override"] is True
    assert status["motor_control"] == "pid" and status["target_hz"] == 5.0 and status["max_duty"] == 1.0


@pytest.mark.parametrize("field,value", [
    # The retired M4/A1 mapping and neighbouring pins must all be refused.
    # So must the abandoned D3/D4 (RX7/PWM6) and D4/D6 (RX7/PWM9) mappings.
    ("rx_gpio", 2), ("rx_gpio", 7), ("pwm_gpio", 14), ("pwm_gpio", 6), ("pwm_gpio", 9),
    ("dir_gpio", 13), ("dir_gpio", 0), ("motor_port", "M4"), ("motor_port", "D3"),
    ("motor_port", "D6"),
    ("motor_driver", "MDV2"), ("motor_driver", None),
    ("firmware", "orc-lds02rr-1"), ("firmware", "orc-lds02rr-2"),
    ("firmware", "orc-lds02rr-3"), ("firmware", "orc-lds02rr-4"),
    ("firmware", "orc-lds02rr-5"),
    ("firmware", "orc-lds02rr-6"), ("firmware", "orc-lds02rr-7"),
    ("motor_power_validated", True), ("motor_power_validated", None),
    ("motor_bench_override", False), ("motor_bench_override", None),
    ("motor_control", "fixed_full"), ("target_hz", 4.0),
    ("target_hz", 6.01), ("target_hz", 7.0),
    ("target_hz", math.nan), ("target_hz", math.inf), ("target_hz", True),
    ("max_duty", 0), ("max_duty", 0.7), ("max_duty", 0.8),
    ("max_duty", 1.01), ("max_duty", math.nan), ("max_duty", True),
])
def test_start_requires_v8_pid_range_and_both_matching_identities(field, value):
    hello, status = identity()
    check_start_safety(hello, status, "ORC_K2")
    for index in (0, 1):
        pair = [copy.deepcopy(hello), copy.deepcopy(status)]
        pair[index][field] = value
        with pytest.raises(ProtocolError):
            check_start_safety(*pair, "ORC_K2")


@pytest.mark.parametrize("field,value", [
    ("firmware_control_revision", None),
    ("firmware_control_revision", 2),
    ("firmware_control_revision", 4),
    ("firmware_control_revision", True),
])
def test_orc_start_requires_exact_integer_control_revision_three(field, value):
    hello, status = identity()
    check_start_safety(hello, status, "ORC_K2")
    for index in (0, 1):
        pair = [copy.deepcopy(hello), copy.deepcopy(status)]
        if value is None:
            pair[index].pop(field)
        else:
            pair[index][field] = value
        with pytest.raises(ProtocolError, match="control revision 3"):
            check_start_safety(*pair, "ORC_K2")
        assert not orc_power_allowed(pair[index])


def test_missing_control_revision_still_allows_read_only_identity_discovery():
    from vehicle_lidar.protocol import validate_hello, validate_status

    hello, status = identity()
    hello.pop("firmware_control_revision")
    status.pop("firmware_control_revision")
    assert validate_hello(hello) is hello
    assert validate_status(status) is status
    with pytest.raises(ProtocolError, match="control revision 3"):
        check_start_safety(hello, status, "ORC_K2")


def test_orc_scan_uses_same_geometry_and_rejects_unknown_board():
    scan = make_scan()
    scan["target_board"] = "ORC_K2"
    assert len(validate_scan(scan)["ranges_mm"]) == 360
    scan["target_board"] = "UNKNOWN"
    with pytest.raises(ProtocolError):
        validate_scan(scan)


def test_explicit_pid_5hz_default_bench_override_allows_start_without_calibration():
    hello, status = identity()
    check_start_safety(hello, status, "ORC_K2")
    assert hello["motor_power_validated"] is False
    assert status["motor_control"] == "pid" and status["target_hz"] == 5.0
    status["motor_bench_override"] = False
    with pytest.raises(ProtocolError):
        check_start_safety(hello, status, "ORC_K2")


@pytest.mark.parametrize("maximum", [0, 0.3, 0.7, 0.8, 0.99, 1.01, math.nan, True])
def test_unverified_bench_pid_requires_exact_full_duty_ceiling(maximum):
    hello, status = identity()
    status["max_duty"] = maximum
    with pytest.raises(ProtocolError):
        check_start_safety(hello, status, "ORC_K2")


def test_calibrated_v8_profile_keeps_pid_ceiling_at_eighty_percent():
    hello, status = identity()
    for record in (hello, status):
        record.update(motor_power_validated=True, motor_bench_override=False,
                      motor_control="pid", max_duty=0.8, target_hz=5.0)
    check_start_safety(hello, status, "ORC_K2")
    assert orc_power_allowed(status)
    status["max_duty"] = 0.81
    with pytest.raises(ProtocolError):
        check_start_safety(hello, status, "ORC_K2")


def test_v8_pid_bench_profile_requires_d3_d4_mapping_and_is_not_generalized():
    _, status = identity()
    assert orc_power_allowed(status)
    for field, value in (("firmware", "orc-lds02rr-7"), ("rx_gpio", 2),
                         ("pwm_gpio", 14), ("dir_gpio", 13), ("motor_port", "M4"),
                         ("motor_driver", "MDV2")):
        incompatible = copy.deepcopy(status)
        incompatible[field] = value
        assert not orc_power_allowed(incompatible)

    other_board = copy.deepcopy(status)
    other_board.update(target_board="S3_N16R8", firmware="other", rx_gpio=16,
                       pwm_gpio=15, dir_gpio=0, motor_port="M4",
                       motor_control="pid", motor_power_validated=False,
                       motor_bench_override=True, max_duty=0.3)
    assert orc_power_allowed(other_board)
    other_board["max_duty"] = 0.31
    assert not orc_power_allowed(other_board)


@pytest.mark.parametrize("target_hz", [4.99, 5.0, 5.5, 6.0, 6.01, math.inf, math.nan, True])
def test_calibrated_pid_must_stay_within_recommended_range(target_hz):
    _, status = identity()
    status.update(motor_power_validated=True, motor_bench_override=False,
                  motor_control="pid", max_duty=0.8, target_hz=target_hz)
    assert orc_power_allowed(status) is (5.0 <= target_hz <= 6.0)


@pytest.mark.parametrize("target_hz", [5.0, 5.5, 6.0])
def test_bench_pid_accepts_recommended_5_to_6_hz_targets(target_hz):
    hello, status = identity()
    hello["target_hz"] = status["target_hz"] = target_hz
    check_start_safety(hello, status, "ORC_K2")
    assert orc_power_allowed(status)


@pytest.mark.parametrize("target_hz", [5.0, 5.5, 6.0])
def test_calibrated_pid_accepts_recommended_5_to_6_hz_targets(target_hz):
    _, status = identity()
    status.update(motor_power_validated=True, motor_bench_override=False,
                  motor_control="pid", max_duty=0.8, target_hz=target_hz)
    assert orc_power_allowed(status)
