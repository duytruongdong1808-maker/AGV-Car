"""Fail-closed completion tracking for one supervised USB LiDAR action."""

from __future__ import annotations

import math


USB_LIDAR_OPERATION_TIMEOUT_S = 8.0
USB_LIDAR_STATUS_MAX_AGE_S = 0.25
USB_LIDAR_SCAN_MAX_AGE_S = 1.5


class UsbLidarOperation:
    """Complete only after a matching firmware ACK and fresh physical feedback."""

    def __init__(
        self,
        request_id: str,
        action: str,
        expected_generation: int,
        *,
        started_at: float,
        timeout_s: float = USB_LIDAR_OPERATION_TIMEOUT_S,
    ) -> None:
        if not isinstance(request_id, str) or not request_id:
            raise ValueError("USB LiDAR request ID must be nonempty")
        if action not in {"start", "stop"}:
            raise ValueError("USB LiDAR action must be start or stop")
        if type(expected_generation) is not int or not 0 <= expected_generation <= 0xFFFFFFFF:
            raise ValueError("USB LiDAR generation must be a uint32")
        if not math.isfinite(started_at) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("USB LiDAR operation clock values must be finite")
        self.request_id = request_id
        self.action = action
        self.expected_generation = expected_generation
        self.started_at = started_at
        self.timeout_s = timeout_s
        self.service_accepted = False
        self.sent_to_device = False
        self.acknowledged = False
        self.ack_generation: int | None = None
        self._status: tuple[dict, float, float] | None = None
        self._result: dict | None = None

    @property
    def done(self) -> bool:
        return self._result is not None

    def service_response(self, accepted: bool, reason: str) -> dict | None:
        if self.done:
            return self._result
        if type(accepted) is not bool or not isinstance(reason, str):
            return self._finish(False, "USB LiDAR service returned an invalid response")
        if not accepted:
            return self._finish(False, reason or "USB LiDAR bridge rejected the request")
        self.service_accepted = True
        return None

    def recheck(self, now: float) -> dict | None:
        """Re-evaluate cached telemetry after asynchronous service acceptance."""
        if self.done or not self._valid_clock(now):
            return self._result
        return self._try_complete(now)

    def on_result(self, event: dict, *, now: float) -> dict | None:
        if self.done or not self._valid_clock(now) or not isinstance(event, dict):
            return self._result
        if event.get("kind") != "result" or event.get("request_id") != self.request_id:
            return None
        phase = event.get("phase")
        generation = event.get("generation")
        if type(generation) is not int or not 0 <= generation <= 0xFFFFFFFF:
            return self._finish(False, "USB LiDAR result has an invalid generation")
        if phase in {"received", "queued"}:
            if type(event.get("accepted")) is not bool:
                return self._finish(False, "USB LiDAR result has an invalid acceptance flag")
            self.sent_to_device = True
            if not event["accepted"]:
                return self._finish(False, self._reason(event))
            if phase == "received" and self.action == "start" and generation != self.expected_generation:
                return self._finish(False, "USB LiDAR start generation changed before firmware admission")
            return None
        if phase in {"timeout", "superseded"}:
            return self._finish(False, self._reason(event))
        if phase != "acknowledged" or type(event.get("accepted")) is not bool:
            return self._finish(False, "USB LiDAR result phase is unsupported")
        self.sent_to_device = True
        if not event["accepted"]:
            return self._finish(False, self._reason(event))
        self.acknowledged = True
        self.ack_generation = generation
        return self._try_complete(now)

    def on_status(
        self,
        event: dict,
        *,
        scan_age_s: float,
        now: float,
    ) -> dict | None:
        if self.done or not self._valid_clock(now) or not isinstance(event, dict):
            return self._result
        if event.get("kind") != "status" or event.get("request_id") != self.request_id:
            return None
        if (isinstance(scan_age_s, bool) or not isinstance(scan_age_s, (int, float))
                or not math.isfinite(scan_age_s) or scan_age_s < 0):
            return None
        generation = event.get("generation")
        flags = event.get("flags")
        if (type(generation) is not int or not 0 <= generation <= 0xFFFFFFFF
                or type(flags) is not int or flags & ~0x3F):
            return None
        if event.get("motor_state") not in {"stopped", "starting", "running", "fault"}:
            return None
        if event.get("owner") not in {"none", "ps4", "usb", "wifi"}:
            return None
        self._status = (event, float(scan_age_s), now)
        return self._try_complete(now)

    def expire(self, now: float) -> dict | None:
        if self.done or not self._valid_clock(now):
            return self._result
        if now - self.started_at >= self.timeout_s:
            return self._finish(False, "USB LiDAR request timed out awaiting matching ACK and feedback")
        return None

    def cancel(self, reason: str) -> dict | None:
        if not isinstance(reason, str) or not reason:
            reason = "USB LiDAR request was canceled"
        return self._finish(False, reason)

    def _try_complete(self, now: float) -> dict | None:
        if not self.acknowledged or not self.service_accepted or self._status is None:
            return None
        event, scan_age_s, received_at = self._status
        if now - received_at > USB_LIDAR_STATUS_MAX_AGE_S:
            return None
        if event["generation"] != self.ack_generation:
            return None
        flags = event["flags"]
        feedback_ready = bool(flags & 0x01 and flags & 0x20)
        if not feedback_ready:
            return None
        if event["motor_state"] == "fault" or event.get("reason_code", 0) != 0:
            return self._finish(False, "USB LiDAR firmware reported a fault")
        if self.action == "start":
            complete = (
                event["owner"] == "usb"
                and event["motor_state"] == "running"
                and flags & 0x2F == 0x2F
                and scan_age_s + max(0.0, now - received_at) <= USB_LIDAR_SCAN_MAX_AGE_S
            )
            if complete:
                return self._finish(True, "USB LiDAR running with a fresh scan")
            if event["owner"] in {"ps4", "wifi"}:
                return self._finish(False, "USB LiDAR ownership changed to another source")
            return None
        if event["owner"] == "none" and event["motor_state"] == "stopped" and not flags & 0x04:
            return self._finish(True, "USB LiDAR stopped with fresh firmware feedback")
        if event["owner"] in {"ps4", "wifi"}:
            return self._finish(False, "USB LiDAR stopped under a different owner")
        return None

    def _finish(self, ok: bool, message: str) -> dict:
        if self._result is None:
            self._result = {
                "ok": ok,
                "phase": "verified" if ok else "failed",
                "request_id": self.request_id,
                "action": self.action,
            }
            self._result["error" if not ok else "message"] = message
        return self._result

    @staticmethod
    def _reason(event: dict) -> str:
        reason = event.get("reason")
        return reason if isinstance(reason, str) and reason else "USB LiDAR firmware rejected the request"

    @staticmethod
    def _valid_clock(now: float) -> bool:
        return isinstance(now, (int, float)) and not isinstance(now, bool) and math.isfinite(now)


def validate_usb_lidar_event(value: object) -> dict:
    """Validate one bounded event published by DriveBridge."""
    if (not isinstance(value, dict) or type(value.get("version")) is not int
            or value.get("version") != 1):
        raise ValueError("USB LiDAR event has an unsupported version")
    if value.get("kind") == "result":
        required = {
            "version", "kind", "request_id", "generation", "phase",
            "accepted", "reason_code", "reason", "bridge_monotonic_ns",
        }
        if set(value) != required:
            raise ValueError("USB LiDAR result fields do not match the schema")
        if (not isinstance(value["request_id"], str) or len(value["request_id"]) > 128
                or type(value["generation"]) is not int
                or not 0 <= value["generation"] <= 0xFFFFFFFF
                    or not isinstance(value["phase"], str) or value["phase"] not in {
                    "received", "queued", "acknowledged", "timeout", "superseded",
                }
                or type(value["accepted"]) is not bool
                or type(value["reason_code"]) is not int
                or not 0 <= value["reason_code"] <= 13
                or not isinstance(value["reason"], str)
                or type(value["bridge_monotonic_ns"]) is not int
                or value["bridge_monotonic_ns"] <= 0):
            raise ValueError("USB LiDAR result contains an invalid field")
        return dict(value)
    if value.get("kind") == "status":
        required = {
            "version", "kind", "request_id", "generation", "owner", "motor_state",
            "flags", "target_millihz", "speed_millihz", "sample_us", "reason_code",
            "bridge_monotonic_ns",
        }
        if set(value) != required:
            raise ValueError("USB LiDAR status fields do not match the schema")
        if (not isinstance(value["request_id"], str) or len(value["request_id"]) > 128
                or type(value["generation"]) is not int
                or not 0 <= value["generation"] <= 0xFFFFFFFF
                or not isinstance(value["owner"], str)
                or value["owner"] not in {"none", "ps4", "usb", "wifi"}
                or not isinstance(value["motor_state"], str)
                or value["motor_state"] not in {"stopped", "starting", "running", "fault"}
                or type(value["flags"]) is not int or value["flags"] & ~0x3F
                or any(type(value[name]) is not int or not 0 <= value[name] <= maximum
                       for name, maximum in (
                           ("target_millihz", 0xFFFF), ("speed_millihz", 0xFFFF),
                           ("sample_us", 0xFFFFFFFF), ("reason_code", 13),
                       ))):
            raise ValueError("USB LiDAR status contains an invalid field")
        if type(value["bridge_monotonic_ns"]) is not int or value["bridge_monotonic_ns"] <= 0:
            raise ValueError("USB LiDAR status timestamp is invalid")
        return dict(value)
    raise ValueError("USB LiDAR event kind is unsupported")


def bridge_event_is_fresh(event: dict, now_ns: int, *, maximum_age_ns: int = 250_000_000) -> bool:
    """Reject DDS-delayed status/ACKs using the common host monotonic clock."""
    stamp = event.get("bridge_monotonic_ns") if isinstance(event, dict) else None
    return (
        type(now_ns) is int and type(stamp) is int and stamp > 0
        and type(maximum_age_ns) is int and maximum_age_ns > 0
        and 0 <= now_ns - stamp <= maximum_age_ns
    )
