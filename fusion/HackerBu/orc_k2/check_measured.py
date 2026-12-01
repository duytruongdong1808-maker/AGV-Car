"""Check the measured LiDAR and conveyor geometry outside Fusion."""

import json
import math
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace


def main():
    root = Path(__file__).resolve().parents[1]
    adsk = ModuleType("adsk")
    adsk.core = ModuleType("adsk.core")
    adsk.fusion = ModuleType("adsk.fusion")
    adsk.fusion.FeatureOperations = SimpleNamespace(
        NewBodyFeatureOperation=0, JoinFeatureOperation=1,
        CutFeatureOperation=2, IntersectFeatureOperation=3,
    )
    adsk.fusion.JointDirections = SimpleNamespace(
        XAxisJointDirection=0, YAxisJointDirection=1, ZAxisJointDirection=2,
    )
    sys.modules.update({"adsk": adsk, "adsk.core": adsk.core, "adsk.fusion": adsk.fusion})
    sys.path.insert(0, str(root))  # Isolated mode omits the script/package directory.
    from orc_k2 import conveyor, lidar_asbuilt, params

    v = params.table(lidar_asbuilt.PARAMS + conveyor.PARAMS)
    lidar = lidar_asbuilt.layout(v)
    assert lidar["turret_top"] == (200, 0, 113), lidar["turret_top"]
    assert lidar["scan_z"] == 100, lidar["scan_z"]
    scan = (*lidar["turret_top"][:2], lidar["scan_z"])
    # The sensor-relative enclosure and rail envelopes match the original layout.
    assert lidar["boxes"] == {
        "AsBuilt_Box": ((125, -51, 50), (260, 51, 88)),
        "Rail_L": ((105, 51, 47), (260, 58, 68)),
        "Rail_R": ((105, -58, 47), (260, -51, 68)),
    }, lidar["boxes"]  # layout() also rejects overlaps among these three boxes.
    assert lidar["yaw"] == 0, lidar["yaw"]
    print("PASS LiDAR: axis (200, 0), turret Z=113, scan Z=100, enclosure and rails shifted +10 mm")

    keepouts = json.loads((root / "docs" / "build_summary.json").read_text(encoding="utf-8"))["keepouts"]
    plan = conveyor.layout(v, keepouts=keepouts, lidar_top=113, scan=scan)
    belt_bottom = plan["boxes"]["Belt_Envelope"][0][2]
    assert plan["raise_mm"] == 0, plan["raise_mm"]
    assert math.isclose(belt_bottom - scan[2], 47, abs_tol=0.5), belt_bottom
    assert belt_bottom >= keepouts["HUB_BODY"][1][2] + 2, belt_bottom
    print(f"PASS Conveyor: belt underside Z={belt_bottom:g}, gap={belt_bottom - scan[2]:g} mm, no auto-raise")

    for side, sign in (("L", 1), ("R", -1)):
        name = "Support_" + side
        pieces = plan["supports"][name]
        frame = plan["boxes"]["Side_Plate_" + side]
        assert plan["boxes"][name][0][2] == 47, name
        frame_outer_y = max(sign * corner[1] for corner in frame)
        assert any(c[1] == frame[1][2] and min(sign * c[0], sign * d[0]) == frame_outer_y
                   for _, _, c, d in (piece["section"] for piece in pieces)), name
        intervals = []
        for piece in pieces:
            for key, box in keepouts.items():
                assert not conveyor._support_hits(piece, box), (name, key)
            a, b, c, d = piece["section"]
            if not a[1] <= scan[2] <= c[1]:
                continue
            fraction = (scan[2] - a[1]) / (c[1] - a[1])
            inner_y = min(sign * (y0 + (y1 - y0) * fraction)
                          for y0, y1 in ((a[0], d[0]), (b[0], c[0])))
            assert math.isclose(inner_y, 85, abs_tol=0.5), (name, inner_y)
            intervals.append(piece["x"])
        end = -112.5
        for x0, x1 in sorted(intervals):
            assert -112.5 <= x0 <= end and x1 <= 112.5, (name, x0, x1)
            end = max(end, x1)
        assert end == 112.5, (name, end)
    print("PASS Supports: chassis to frame, inner faces Y=+/-85 over X=-112.5..112.5, saved keepouts clear")

    for name, box in (keepouts | lidar["boxes"] | plan["boxes"]).items():
        if name not in plan["supports"]:
            assert not box[0][2] <= scan[2] <= box[1][2], (name, box)
    blocked = plan["scan_blocked"]
    assert blocked and all(abs(degree) > 90 for degree in blocked), blocked
    print("PASS Scan: front -90..90 deg clear, only support sections at scan Z, "
          f"blocked sectors {conveyor._scan_sectors(blocked)} deg")


if __name__ == "__main__":
    main()
