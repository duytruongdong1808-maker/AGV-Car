import struct, sys, math
from collections import Counter
def load(p):
      d = open(p, 'rb').read()
      if d[:5].lower() == b'solid' and b'facet' in d[:400]:
          tris = []; cur = []
          for line in d.decode('ascii', 'replace').splitlines():
              t = line.split()
              if t and t[0] == 'vertex':
                  cur.append(tuple(float(x) for x in t[1:4]))
                  if len(cur) == 3: tris.append(cur); cur = []
          return tris, 'ascii'
      n = struct.unpack('<I', d[80:84])[0]
      tris = []
      for i in range(n):
          o = 84 + i * 50
          v = struct.unpack('<12f', d[o:o + 48])
          tris.append([v[3:6], v[6:9], v[9:12]])
      return tris, 'binary'
def sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def main(paths):
  for p in paths:
      tris, fmt = load(p)
      xs = [v[0] for t in tris for v in t]; ys = [v[1] for t in tris for v in t]; zs = [v[2] for t in tris for v in t]
      vol = 0.0; area = 0.0; down = 0.0; bottom = 0.0
      edges = Counter()
      zmin = min(zs)
      for t in tris:
          a, b, c = t
          vol += (a[0]*(b[1]*c[2]-b[2]*c[1]) - a[1]*(b[0]*c[2]-b[2]*c[0]) + a[2]*(b[0]*c[1]-b[1]*c[0])) / 6.0
          n = cross(sub(b, a), sub(c, a)); ar = 0.5 * math.sqrt(sum(x*x for x in n)); area += ar
          if ar > 0:
              nz = n[2] / (2*ar)
              if nz < -0.707:  # facing down steeper than 45 deg overhang
                  if max(a[2], b[2], c[2]) - zmin < 0.05: bottom += ar
                  else: down += ar
          key = lambda u: tuple(round(x, 4) for x in u)
          for u, w in ((a, b), (b, c), (c, a)):
              edges[tuple(sorted((key(u), key(w))))] += 1
      bad = sum(1 for e, k in edges.items() if k != 2)
      print(f"== {p.split('/')[-1]} ({fmt}) tris={len(tris)}")
      print(f"   bbox X {min(xs):.2f}..{max(xs):.2f} ({max(xs)-min(xs):.2f})  Y {min(ys):.2f}..{max(ys):.2f} ({max(ys)-min(ys):.2f})  Z {min(zs):.2f}..{max(zs):.2f} ({max(zs)-min(zs):.2f})")
      print(f"   volume {vol/1000:.2f} cm3  area {area/100:.1f} cm2  non-manifold edges {bad}")
      print(f"   flat bottom on Z-min {bottom:.0f} mm2; downward >45deg overhang above bed {down:.0f} mm2")

if __name__ == '__main__':
    main(sys.argv[1:])
