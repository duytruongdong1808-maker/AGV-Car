import sys, math
sys.path.insert(0, sys.argv[1])
from stlstat import load
def slice_segments(tris, z):
    segs = []
    for t in tris:
        pts = []
        for i in range(3):
            a, b = t[i], t[(i+1) % 3]
            if (a[2]-z)*(b[2]-z) < 0:
                s = (z-a[2])/(b[2]-a[2]); pts.append((a[0]+s*(b[0]-a[0]), a[1]+s*(b[1]-a[1])))
        if len(pts) == 2: segs.append(pts)
    return segs
def ray_hits(segs, ang, r0, r1):
    dx, dy = math.cos(ang), math.sin(ang); hits = []
    for (p, q) in segs:
        ex, ey = q[0]-p[0], q[1]-p[1]; den = dx*ey - dy*ex
        if abs(den) < 1e-12: continue
        t = (p[0]*ey - p[1]*ex)/den; u = (p[0]*dy - p[1]*dx)/den
        if r0 <= t <= r1 and 0 <= u <= 1: hits.append(t)
    return sorted(hits)
d = sys.argv[2]
base, _ = load(d + '/LiDAR Box_Base_V4.stl'); top, _ = load(d + '/LiDAR Box_Top_V4.stl'); fork, _ = load(d + '/LiDAR Fork_V4.stl')
print('Ray test from turret axis (0,0), r 34.9..200 mm, 360 rays: fraction of directions blocked by box/top/fork')
for z in (-5, 0, 3, 6, 9, 12, 15, 17, 18):
    segs = slice_segments(base, z) + slice_segments(top, z) + slice_segments(fork, z)
    blocked = sum(1 for k in range(360) if ray_hits(segs, math.radians(k + 0.5), 34.9, 200))
    first = [ray_hits(segs, math.radians(a), 34.9, 200) for a in (0, 90, 180, 270)]
    print(f'  z={z:5.1f}: blocked {blocked}/360  first hit radius at 0/90/180/270 deg: ' + ', '.join(f'{h[0]:.1f}' if h else '-' for h in first))
# top ring hole around turret: min distance from axis of Box_Top material at a few z
for name, tri in (('Box_Top', top), ('Box_Base', base)):
    for z in (16.0, 18.0, 19.0, 20.0, 22.0):
        segs = slice_segments(tri, z)
        if not segs: continue
        rmin = min(min(math.hypot(*p), math.hypot(*q)) for p, q in segs)
        print(f'  {name} z={z}: nearest material to turret axis r={rmin:.2f} (turret r=34.85)')
