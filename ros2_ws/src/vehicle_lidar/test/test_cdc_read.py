from types import SimpleNamespace

from vehicle_lidar.usb_bridge import CdcPort, JsonLink, USB_TIMEOUT
from vehicle_lidar.protocol import JsonLineBuffer


def test_cdc_read_preserves_partial_record_returned_with_timeout():
    reads = iter([
        (USB_TIMEOUT, b'{"type":"ack","command":"st'),
        (USB_TIMEOUT, b""),
        (0, b'op"}\n'),
    ])

    def bulk_transfer(handle, endpoint, buffer, length, transferred, timeout_ms):
        result, payload = next(reads)
        buffer[:len(payload)] = payload
        transferred._obj.value = len(payload)
        return result

    port = CdcPort.__new__(CdcPort)
    port.lib = SimpleNamespace(libusb_bulk_transfer=bulk_transfer)
    port.handle = None
    port.bulk_in = 0x81
    port.pending = JsonLineBuffer()

    link = JsonLink(port)
    assert link.wait_ack("stop", timeout_s=1.0)["command"] == "stop"
    assert link.malformed == 0
