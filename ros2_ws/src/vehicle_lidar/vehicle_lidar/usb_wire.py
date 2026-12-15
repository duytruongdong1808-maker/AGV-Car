"""Bounded authenticated records for the ORC Full USB byte stream."""

from dataclasses import dataclass
from enum import IntEnum
import hmac
from struct import Struct


MAGIC = b"ORCU"
VERSION = 1
HEADER = Struct("<4sBBBBIIH")
HEADER_SIZE = HEADER.size
TAG_SIZE = 32
MAX_PAYLOAD = 512
MAX_RAW_RECORD = HEADER_SIZE + MAX_PAYLOAD + TAG_SIZE
MAX_ENCODED_FRAME = MAX_RAW_RECORD + MAX_RAW_RECORD // 254 + 2
MAX_SCAN_SIZE = 4096
SCAN_FRAGMENT_HEADER = Struct("<IIIIHH")
BOOT_CAPS = Struct("<HBBI16sII")
UNPROVISIONED_BUILD_ID = b"unprovisioned\x00\x00\x00"
MAX_SCAN_FRAGMENT_DATA = MAX_PAYLOAD - SCAN_FRAGMENT_HEADER.size
MAX_SCAN_FRAGMENTS = (MAX_SCAN_SIZE + MAX_SCAN_FRAGMENT_DATA - 1) // MAX_SCAN_FRAGMENT_DATA
_U32_MASK = 0xFFFFFFFF
_SEQUENCE_HALF_RANGE = 0x80000000


class Channel(IntEnum):
    """Version 1 record channel IDs."""

    BOOT_CAPS = 1
    DRIVE = 2
    SCAN = 3
    HARDWARE = 4
    LIDAR_REQUEST = 5
    LIDAR_RESULT = 6
    LIDAR_STATUS = 7


@dataclass(frozen=True)
class Record:
    """A decoded record before its consumer applies channel semantics."""

    channel: Channel
    epoch: int
    seq: int
    payload: bytes
    authenticated: bool = True

    def __post_init__(self) -> None:
        object.__setattr__(self, "channel", Channel(self.channel))
        if not isinstance(self.payload, bytes):
            raise TypeError("payload must be bytes")
        if self.authenticated:
            if not 0 < self.epoch <= _U32_MASK:
                raise ValueError("authenticated epoch must be a nonzero uint32")
        elif (
            self.channel != Channel.BOOT_CAPS
            or self.epoch != 0
            or self.seq != 0
            or len(self.payload) != 32
        ):
            raise ValueError("only the fixed BOOT_CAPS discovery record may be unsigned")
        elif not _valid_discovery_payload(self.payload):
            raise ValueError("unsigned BOOT_CAPS may contain only fixed discovery fields")
        if not 0 <= self.seq <= _U32_MASK:
            raise ValueError("sequence must be a uint32")
        if len(self.payload) > MAX_PAYLOAD:
            raise ValueError("payload exceeds 512-byte maximum")


def _valid_discovery_payload(payload: bytes) -> bool:
    return len(payload) == 32 and BOOT_CAPS.unpack(payload) == (
        0x4B32, 1, 0, 0, UNPROVISIONED_BUILD_ID, 0, 0,
    )


def _validate_key(key: bytes) -> None:
    if not isinstance(key, bytes) or len(key) < 32 or not key.isascii():
        raise ValueError("USB key must contain at least 32 ASCII bytes")


def derive_usb_key(drive_secret: bytes) -> bytes:
    """Derive an ASCII transport key, domain-separated from the ORCD v4 key."""
    _validate_key(drive_secret)
    return hmac.digest(drive_secret, b"ORC-USB-TRANSPORT-v1", "sha256").hex().encode("ascii")


def encode_record(record: Record, key: bytes) -> bytes:
    """Encode one record as a bounded COBS frame with HMAC-SHA256."""
    _validate_key(key)
    if not isinstance(record, Record):
        raise TypeError("record must be a Record")
    if not record.authenticated:
        raise ValueError("unsigned discovery must use encode_discovery_record")
    header = HEADER.pack(
        MAGIC,
        VERSION,
        int(record.channel),
        0,
        0,
        record.epoch,
        record.seq,
        len(record.payload),
    )
    body = header + record.payload
    raw = body + hmac.digest(key, body, "sha256")
    frame = _cobs_encode(raw) + b"\x00"
    if len(frame) > MAX_ENCODED_FRAME:
        raise ValueError("encoded frame exceeds bound")
    return frame


def encode_discovery_record(record: Record) -> bytes:
    """Encode the sole unsigned record type: minimal, fixed-size BOOT_CAPS."""
    if (
        record.authenticated
        or record.channel != Channel.BOOT_CAPS
        or record.epoch != 0
        or record.seq != 0
        or not _valid_discovery_payload(record.payload)
    ):
        raise ValueError("only unsigned BOOT_CAPS discovery is allowed")
    header = HEADER.pack(MAGIC, VERSION, int(record.channel), 0, 0, 0, 0, len(record.payload))
    raw = header + record.payload + bytes(TAG_SIZE)
    return _cobs_encode(raw) + b"\x00"


def _cobs_encode(data: bytes) -> bytes:
    """Return COBS bytes without the zero delimiter."""
    output = bytearray((0,))
    code_index = 0
    code = 1
    for byte in data:
        if byte == 0:
            output[code_index] = code
            code_index = len(output)
            output.append(0)
            code = 1
        else:
            output.append(byte)
            code += 1
            if code == 0xFF:
                output[code_index] = code
                code_index = len(output)
                output.append(0)
                code = 1
    output[code_index] = code
    return bytes(output)


def _cobs_decode(encoded: bytes) -> bytes:
    """Decode one delimiter-free COBS frame, rejecting malformed runs."""
    if not encoded:
        raise ValueError("empty COBS frame")
    output = bytearray()
    offset = 0
    while offset < len(encoded):
        code = encoded[offset]
        if code == 0:
            raise ValueError("zero inside COBS frame")
        offset += 1
        end = offset + code - 1
        if end > len(encoded):
            raise ValueError("truncated COBS run")
        output.extend(encoded[offset:end])
        offset = end
        if code != 0xFF and offset < len(encoded):
            output.append(0)
        if len(output) > MAX_RAW_RECORD:
            raise ValueError("decoded frame exceeds bound")
    return bytes(output)


def _sequence_is_after(sequence: int, previous: int) -> bool:
    delta = (sequence - previous) & _U32_MASK
    return 0 < delta < _SEQUENCE_HALF_RANGE


class StreamDecoder:
    """Incremental parser with fixed frame storage and per-epoch replay checks."""

    def __init__(
        self,
        key: bytes | None,
        *,
        expected_epoch: int | None = None,
        after_seq: int = 0,
    ) -> None:
        if key is not None:
            _validate_key(key)
        if expected_epoch is not None and not 0 < expected_epoch <= _U32_MASK:
            raise ValueError("expected epoch must be a nonzero uint32")
        if not 0 <= after_seq <= _U32_MASK:
            raise ValueError("sequence must be a uint32")
        self._key = key
        self._expected_epoch = expected_epoch
        self._last_seq = after_seq
        self._has_sequence = after_seq != 0
        self._encoded = bytearray()
        self._discard_until_delimiter = False

    def set_session(self, epoch: int, *, after_seq: int = 0) -> None:
        """Bind a new authenticated session and discard partial prior bytes."""
        if not 0 < epoch <= _U32_MASK:
            raise ValueError("epoch must be a nonzero uint32")
        if not 0 <= after_seq <= _U32_MASK:
            raise ValueError("sequence must be a uint32")
        self._expected_epoch = epoch
        self._last_seq = after_seq
        self._has_sequence = after_seq != 0
        self.reset_partial()

    def reset_partial(self) -> None:
        """Discard a timed-out or interrupted frame without changing replay state."""
        self._encoded.clear()
        self._discard_until_delimiter = False

    def feed(self, chunk: bytes) -> list[Record]:
        """Consume bytes and return only complete, authenticated, fresh records."""
        if not isinstance(chunk, bytes):
            raise TypeError("chunk must be bytes")
        records = []
        for byte in chunk:
            if byte == 0:
                if self._discard_until_delimiter:
                    self._discard_until_delimiter = False
                    self._encoded.clear()
                    continue
                if self._encoded:
                    record = self._decode_frame(bytes(self._encoded))
                    if record is not None:
                        records.append(record)
                self._encoded.clear()
                continue
            if self._discard_until_delimiter:
                continue
            if len(self._encoded) >= MAX_ENCODED_FRAME - 1:
                self._encoded.clear()
                self._discard_until_delimiter = True
                continue
            self._encoded.append(byte)
        return records

    def _decode_frame(self, encoded: bytes) -> Record | None:
        try:
            raw = _cobs_decode(encoded)
        except ValueError:
            return None
        if len(raw) < HEADER_SIZE + TAG_SIZE or len(raw) > MAX_RAW_RECORD:
            return None
        magic, version, channel_value, flags, reserved, epoch, seq, length = HEADER.unpack_from(raw)
        if magic != MAGIC or version != VERSION or flags != 0 or reserved != 0:
            return None
        if length > MAX_PAYLOAD or len(raw) != HEADER_SIZE + length + TAG_SIZE:
            return None
        try:
            channel = Channel(channel_value)
        except ValueError:
            return None
        body = raw[:-TAG_SIZE]
        tag = raw[-TAG_SIZE:]
        is_discovery = (
            channel == Channel.BOOT_CAPS
            and epoch == 0
            and seq == 0
            and length == 32
            and tag == bytes(TAG_SIZE)
        )
        if is_discovery:
            try:
                return Record(
                    channel, epoch, seq, raw[HEADER_SIZE:-TAG_SIZE], authenticated=False,
                )
            except (TypeError, ValueError):
                return None
        if self._key is None or not hmac.compare_digest(
            hmac.digest(self._key, body, "sha256"), tag,
        ):
            return None
        if not epoch or (self._expected_epoch is not None and epoch != self._expected_epoch):
            return None
        if self._has_sequence and not _sequence_is_after(seq, self._last_seq):
            return None
        if not self._has_sequence and seq == 0:
            return None
        record = Record(channel, epoch, seq, raw[HEADER_SIZE:-TAG_SIZE], authenticated=True)
        self._expected_epoch = epoch
        self._last_seq = seq
        self._has_sequence = True
        return record


def fragment_scan(
    lidar_boot_id: int,
    scan_seq: int,
    start_us: int,
    end_us: int,
    scan: bytes,
) -> list[bytes]:
    """Split one bounded scan, retaining its source and acquisition times."""
    for name, value in (
        ("LiDAR boot id", lidar_boot_id),
        ("scan sequence", scan_seq),
        ("scan start time", start_us),
        ("scan end time", end_us),
    ):
        if not 0 <= value <= _U32_MASK:
            raise ValueError(f"{name} must be a uint32")
    if not isinstance(scan, bytes) or not scan:
        raise ValueError("scan must be nonempty bytes")
    if len(scan) > MAX_SCAN_SIZE:
        raise ValueError("scan exceeds maximum size")
    count = (len(scan) + MAX_SCAN_FRAGMENT_DATA - 1) // MAX_SCAN_FRAGMENT_DATA
    if count > MAX_SCAN_FRAGMENTS:
        raise ValueError("scan exceeds fragment maximum")
    return [
        SCAN_FRAGMENT_HEADER.pack(
            lidar_boot_id, scan_seq, start_us, end_us, index, count,
        )
        + scan[index * MAX_SCAN_FRAGMENT_DATA : (index + 1) * MAX_SCAN_FRAGMENT_DATA]
        for index in range(count)
    ]


def _parse_scan_fragment(payload: bytes) -> tuple[int, int, int, int, int, int, bytes]:
    if not SCAN_FRAGMENT_HEADER.size < len(payload) <= MAX_PAYLOAD:
        raise ValueError("invalid scan fragment length")
    lidar_boot_id, scan_seq, start_us, end_us, index, count = (
        SCAN_FRAGMENT_HEADER.unpack_from(payload)
    )
    if not 1 <= count <= MAX_SCAN_FRAGMENTS or index >= count:
        raise ValueError("invalid scan fragment index/count")
    data = payload[SCAN_FRAGMENT_HEADER.size :]
    if not data:
        raise ValueError("empty scan fragment")
    if index < count - 1 and len(data) != MAX_SCAN_FRAGMENT_DATA:
        raise ValueError("non-final scan fragment must be full sized")
    return lidar_boot_id, scan_seq, start_us, end_us, index, count, data


class ScanReassembler:
    """One-scan bounded assembler; missing, reordered or mixed fragments fail closed."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        """Drop any incomplete scan, for example after reconnect or reboot."""
        self._epoch: int | None = None
        self._lidar_boot_id: int | None = None
        self._scan_seq: int | None = None
        self._start_us: int | None = None
        self._end_us: int | None = None
        self._count = 0
        self._next_index = 0
        self._data = bytearray()

    def add(self, record: Record) -> tuple[int, int, int, int, bytes] | None:
        """Add one authenticated SCAN record; return a complete scan once."""
        if record.channel != Channel.SCAN or not record.authenticated:
            raise ValueError("record is not an authenticated SCAN")
        try:
            lidar_boot_id, scan_seq, start_us, end_us, index, count, data = (
                _parse_scan_fragment(record.payload)
            )
        except ValueError:
            self.reset()
            raise
        if index == 0:
            self.reset()
            self._epoch = record.epoch
            self._lidar_boot_id = lidar_boot_id
            self._scan_seq = scan_seq
            self._start_us = start_us
            self._end_us = end_us
            self._count = count
        if (
            self._epoch != record.epoch
            or self._lidar_boot_id != lidar_boot_id
            or self._scan_seq != scan_seq
            or self._start_us != start_us
            or self._end_us != end_us
            or self._count != count
            or index != self._next_index
        ):
            self.reset()
            raise ValueError("scan fragment order or generation mismatch")
        if len(self._data) + len(data) > MAX_SCAN_SIZE:
            self.reset()
            raise ValueError("reassembled scan exceeds maximum")
        self._data.extend(data)
        self._next_index += 1
        if self._next_index != self._count:
            return None
        result = (
            lidar_boot_id, scan_seq, start_us, end_us, bytes(self._data),
        )
        self.reset()
        return result
