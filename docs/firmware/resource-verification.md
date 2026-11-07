# Firmware resource verification

The firmware exposes resource measurements in USB `hello`/`status` and HTTP
`/status.resources`. The local radar also forwards them through `/api/state`.
Existing CPU and memory fields are preserved. `resources.runtime` adds:

- `stack_min_free_bytes`: the minimum observed free stack for `orc_control`,
  `orc_usb_io`, and `orc_wifi_http`, in **bytes**. Stack scanning occurs every
  five seconds in the USB task. A task that is absent, or an unavailable SDK
  API, produces `null`; a measured zero is a zero margin, not an unknown value.
- `service_max_gap_us`: the largest measured interval between USB or HTTP
  service-loop entries since boot. The first entry establishes a baseline;
  `null` means no interval has been measured yet. A long HTTP gap may be a
  slow peer; it must not imply a corresponding USB/control stall.
- `output_queue_full_drops` and `output_oversized_line_drops`: saturating totals
  across the four private complete-line producers. Telemetry reads atomic
  counters; it does not inspect another producer's mutable line buffer.

USB status also contains `control_cycle_us`, `control_max_cycle_us`,
`control_deadline_misses`, and `control_snapshot_stale`. These fields allow
resource capture while scan streaming suppresses the verbose text status.
All three firmware environments print build identity during setup. Compare
the readback identity to the intended build before a hardware test.

## Hardware acceptance still required

Host tests exercise counter behavior, wraparound, concurrency, serialization,
missing measurements, and overflow. They do not measure target CPU load,
stack use, timing, supply voltage, or motor regulation.

With the actual motor rating, power source and wiring verified, collect a
baseline, then observe a sufficiently long run with scan streaming and the
intended wheel, conveyor, network, and logging loads. Record start/stop,
disconnect/reconnect, missing UART, and slow HTTP-client cases. Start motion
only through the existing explicit operator controls; this document does not
start or flash the robot. Preserve source identity and resource samples before
disconnecting or resetting the board, because the maxima reset on boot.

For an already connected local radar, this PowerShell example records a
ten-minute observation without sending a START command:

```powershell
New-Item -ItemType Directory -Force -Path logs | Out-Null
$samples = for ($sample = 0; $sample -lt 600; $sample++) {
    $state = Invoke-RestMethod 'http://127.0.0.1:8768/api/state'
    [pscustomobject]@{
        utc = [DateTime]::UtcNow.ToString('o')
        firmware = $state.firmware
        revision = $state.source_revision
        fingerprint = $state.source_fingerprint
        motor = $state.motor
        data_age_ms = $state.data_age_ms
        scan_quality = $state.last_scan_quality
        resources = $state.resources
    }
    Start-Sleep -Seconds 1
}
$samples | ConvertTo-Json -Depth 12 | Set-Content logs/firmware-resources.json
```

Polling `/api/state` counts as a live viewer for the existing USB-run watchdog;
it can keep an explicitly started run alive while the browser is closed.
The nominal USB loop delay is 5 ms and the control period is 20 ms. Assess
observed margins against the real workload, not against host benchmark times.
Check deadline misses, stack headroom, minimum/largest free heap and drops;
do not declare stability solely because JSON records are arriving.
