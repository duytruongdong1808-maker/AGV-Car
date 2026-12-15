"""Cross-language regression tests for the bounded USB record format."""

from pathlib import Path

import pytest

from vehicle_lidar.usb_wire import (
    Channel,
    Record,
    ScanReassembler,
    decode_lidar_result,
    decode_lidar_status,
    encode_lidar_request,
    StreamDecoder,
    _cobs_decode,
    _cobs_encode,
    derive_usb_key,
    encode_discovery_record,
    encode_record,
    fragment_scan,
)


FIXTURE_SECRET = b"fixture-only-secret-not-for-robots-2026"
FIXTURE_PATH = (
    Path(__file__).resolve().parents[4]
    / "tests"
    / "fixtures"
    / "usb_link"
    / "vectors.tsv"
)


def _vectors():
    rows = {}
    for line in FIXTURE_PATH.read_text(encoding="ascii").splitlines():
        if not line or line.startswith("#"):
            continue
        name, channel, epoch, sequence, payload_hex, frame_hex = line.split("|")
        rows[name] = (
            Record(
                Channel(int(channel)),
                int(epoch, 16),
                int(sequence, 16),
                bytes.fromhex(payload_hex),
                authenticated=name != "discovery_caps",
            ),
            bytes.fromhex(frame_hex),
        )
    return rows


def test_cross_language_vectors():
    vectors = _vectors()
    assert {"python_to_cpp", "cpp_to_python", "drive_stop", "drive_state",
            "scan_fragment_0", "scan_fragment_1", "discovery_caps",
            "negative_bad_tag"} <= vectors.keys()

    for name, (record, frame) in vectors.items():
        if name == "negative_bad_tag":
            decoder = StreamDecoder(FIXTURE_SECRET, expected_epoch=record.epoch)
            assert decoder.feed(frame) == []
            continue
        if name == "discovery_caps":
            assert encode_discovery_record(record) == frame
            assert StreamDecoder(None).feed(frame) == [record]
            continue
        assert encode_record(record, FIXTURE_SECRET) == frame
        decoder = StreamDecoder(
            FIXTURE_SECRET,
            expected_epoch=record.epoch,
            after_seq=(record.seq - 1) & 0xFFFFFFFF,
        )
        assert decoder.feed(frame) == [record]


def test_partial_coalesced_and_garbage():
    vectors = _vectors()
    first, first_frame = vectors["python_to_cpp"]
    second, second_frame = vectors["cpp_to_python"]

    for split in range(len(first_frame) + 1):
        decoder = StreamDecoder(FIXTURE_SECRET)
        result = decoder.feed(first_frame[:split])
        result.extend(decoder.feed(first_frame[split:]))
        assert result == [first]

    decoder = StreamDecoder(FIXTURE_SECRET, expected_epoch=first.epoch)
    stream = b"console boot text\x00" + first_frame + second_frame
    result = []
    for offset in range(0, len(stream), 7):
        result.extend(decoder.feed(stream[offset:offset + 7]))
    assert result == [first, second]

    decoder = StreamDecoder(FIXTURE_SECRET)
    assert decoder.feed(first_frame[: len(first_frame) // 2]) == []
    decoder.reset_partial()
    assert decoder.feed(first_frame[len(first_frame) // 2 :]) == []
    assert decoder.feed(first_frame) == [first]

    raw = bytearray(_cobs_decode(first_frame[:-1]))
    raw[4] = 2  # unsupported protocol version
    malformed_version = _cobs_encode(bytes(raw)) + b"\x00"
    truncated_tag = _cobs_encode(_cobs_decode(first_frame[:-1])[:-8]) + b"\x00"
    decoder = StreamDecoder(FIXTURE_SECRET)
    assert decoder.feed(malformed_version + truncated_tag + first_frame) == [first]


def test_wrong_epoch_tamper_and_replay():
    record, frame = _vectors()["python_to_cpp"]
    wrong_epoch = Record(record.channel, record.epoch + 1, record.seq, record.payload)

    decoder = StreamDecoder(FIXTURE_SECRET, expected_epoch=record.epoch)
    assert decoder.feed(encode_record(wrong_epoch, FIXTURE_SECRET)) == []

    tampered = bytearray(frame)
    tampered[-3] ^= 0x40
    assert decoder.feed(bytes(tampered)) == []

    assert decoder.feed(frame) == [record]
    assert decoder.feed(frame) == []
    assert decoder.sequence_reorders == 1

    wrapped = Record(Channel.DRIVE, record.epoch, 0, b"wrap")
    decoder = StreamDecoder(FIXTURE_SECRET, expected_epoch=record.epoch, after_seq=0xFFFFFFFF)
    assert decoder.feed(encode_record(wrapped, FIXTURE_SECRET)) == [wrapped]


def test_sequence_metrics_count_gaps_reorders_and_wrap_separately():
    """Expose authenticated sequence gaps without misclassifying uint32 wrap."""
    decoder = StreamDecoder(FIXTURE_SECRET, expected_epoch=0x12345678)
    first = Record(Channel.HARDWARE, 0x12345678, 1, b"first")
    third = Record(Channel.HARDWARE, 0x12345678, 3, b"third")
    second = Record(Channel.HARDWARE, 0x12345678, 2, b"second")

    assert decoder.feed(encode_record(first, FIXTURE_SECRET)) == [first]
    assert decoder.feed(encode_record(third, FIXTURE_SECRET)) == [third]
    assert decoder.sequence_gaps == 1
    assert decoder.feed(encode_record(second, FIXTURE_SECRET)) == []
    assert decoder.sequence_reorders == 1

    wrapped = StreamDecoder(
        FIXTURE_SECRET, expected_epoch=0x12345678, after_seq=0xFFFFFFFF,
    )
    zero = Record(Channel.HARDWARE, 0x12345678, 0, b"wrapped")
    assert wrapped.feed(encode_record(zero, FIXTURE_SECRET)) == [zero]
    assert wrapped.sequence_gaps == 0
    assert wrapped.sequence_reorders == 0


def test_unsigned_discovery_is_minimal_and_transport_key_is_separate():
    record, frame = _vectors()["discovery_caps"]
    assert record.payload[:4] == bytes.fromhex("324b0100")
    assert not record.authenticated

    decoder = StreamDecoder(None)
    assert decoder.feed(frame) == [record]
    assert decoder.feed(_vectors()["python_to_cpp"][1]) == []

    raw = bytearray(_cobs_decode(frame[:-1]))
    raw[5] = int(Channel.DRIVE)
    forged_drive = _cobs_encode(bytes(raw)) + b"\x00"
    assert decoder.feed(forged_drive) == []

    raw = bytearray(_cobs_decode(frame[:-1]))
    raw[18 + 8] ^= 1  # unsigned discovery cannot choose a build identity
    forged_caps = _cobs_encode(bytes(raw)) + b"\x00"
    assert decoder.feed(forged_caps) == []
    with pytest.raises(ValueError, match="fixed discovery"):
        Record(Channel.BOOT_CAPS, 0, 0, bytes(32), authenticated=False)

    assert derive_usb_key(FIXTURE_SECRET).decode("ascii") == (
        "128f041b7e462bb15aaf3f16139d8f7dfbf805c1b7e9a9f440254ceada4bfece"
    )


def test_fragment_order_and_limits():
    scan = bytes(index % 251 for index in range(1200))
    fragments = fragment_scan(0xAABBCCDD, 0x11223344, 0x01020304, 0x01020305, scan)
    assert len(fragments) == 3

    reassembler = ScanReassembler()
    result = None
    for sequence, payload in enumerate(fragments, 10):
        result = reassembler.add(Record(Channel.SCAN, 0x12345678, sequence, payload))
    assert result == (0xAABBCCDD, 0x11223344, 0x01020304, 0x01020305, scan)

    reassembler.reset()
    with pytest.raises(ValueError, match="order"):
        reassembler.add(Record(Channel.SCAN, 0x12345678, 11, fragments[1]))
    assert reassembler.add(Record(Channel.SCAN, 0x12345678, 12, fragments[0])) is None
    reassembler.reset()  # a USB epoch/reboot cannot complete the old scan
    with pytest.raises(ValueError, match="order"):
        reassembler.add(Record(Channel.SCAN, 0x12345679, 1, fragments[1]))
    assert len(fragment_scan(2, 3, 4, 5, bytes(4096))) == 9
    with pytest.raises(ValueError, match="maximum"):
        fragment_scan(1, 2, 3, 4, bytes(4097))

    altered_metadata = bytearray(fragments[1])
    altered_metadata[8] ^= 1  # start_us is identical across all fragments
    reassembler.add(Record(Channel.SCAN, 0x12345678, 13, fragments[0]))
    with pytest.raises(ValueError, match="generation"):
        reassembler.add(Record(Channel.SCAN, 0x12345678, 14, bytes(altered_metadata)))

    short_first = fragment_scan(9, 10, 11, 12, bytes(1000))[0][:20] + b"x"
    with pytest.raises(ValueError, match="full sized"):
        reassembler.add(Record(Channel.SCAN, 1, 1, short_first))

    record = Record(Channel.HARDWARE, 1, 1, bytes(512))
    assert encode_record(record, FIXTURE_SECRET)
    with pytest.raises(ValueError, match="payload"):
        encode_record(Record(Channel.HARDWARE, 1, 1, bytes(513)), FIXTURE_SECRET)
    assert encode_record(Record(Channel.HARDWARE, 1, 1, b""), FIXTURE_SECRET)


def test_lidar_request_matches_fixed_little_endian_firmware_contract():
    payload = encode_lidar_request(0x0102030405060708, 0xA1B2C3D4, "start")
    assert len(payload) == 15
    assert payload == bytes.fromhex("0807060504030201d4c3b2a1017c15")
    assert Channel.LIDAR_REQUEST == 5
    assert encode_lidar_request(9, 0, "stop") == bytes.fromhex(
        "090000000000000000000000020000"
    )
    with pytest.raises(ValueError):
        encode_lidar_request(0, 1, "start")
    with pytest.raises(ValueError):
        encode_lidar_request(1, 1, "move")


def test_lidar_result_and_status_reject_unknown_values():
    result = decode_lidar_result(bytes.fromhex(
        "0807060504030201d4c3b2a103000000"
    ))
    assert result == {
        "request_id": 0x0102030405060708,
        "generation": 0xA1B2C3D4,
        "phase": "acknowledged",
        "accepted": True,
        "reason_code": 0,
    }
    status_payload = bytes.fromhex(
        "0807060504030201d4c3b2a102022f007c155813000000000000"
    )
    status = decode_lidar_status(status_payload)
    assert status["owner"] == "usb"
    assert status["motor_state"] == "running"
    assert status["flags"] == 0x2F
    with pytest.raises(ValueError):
        decode_lidar_result(bytes(15))
    malformed = bytearray(status_payload)
    malformed[13] = 9
    with pytest.raises(ValueError):
        decode_lidar_status(bytes(malformed))
