import { BufferAttribute, Color, type InterleavedBufferAttribute } from "three";

const YELLOW = new Color("#f2c000");
const BLACK = new Color("#151515");
const PIN = new Color("#303030");

/** Non-indexed, centered wheel in scene units; X is the axle, 0.01 units/mm. */
export function createWheelColors(
  position: BufferAttribute | InterleavedBufferAttribute,
): BufferAttribute {
  const triangleCount = position.count / 3;
  const parents = new Uint32Array(triangleCount);
  for (let t = 0; t < triangleCount; t++) parents[t] = t;
  const root = (triangle: number): number => {
    while (parents[triangle] !== triangle) {
      parents[triangle] = parents[parents[triangle]!]!;
      triangle = parents[triangle]!;
    }
    return triangle;
  };

  // Weld positions at 0.001 mm. Pack three quantized coordinates into one
  // exact integer key, avoiding a string allocation for every STL vertex.
  let minY = Infinity;
  let minZ = Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;
  for (let v = 0; v < position.count; v++) {
    const y = Math.round(position.getY(v) * 100_000);
    const z = Math.round(position.getZ(v) * 100_000);
    minY = Math.min(minY, y);
    maxY = Math.max(maxY, y);
    minZ = Math.min(minZ, z);
    maxZ = Math.max(maxZ, z);
  }
  const strideY = maxY - minY + 1;
  const strideZ = maxZ - minZ + 1;
  const vertices = new Map<number, number>();
  for (let v = 0; v < position.count; v++) {
    const x = Math.round(position.getX(v) * 100_000);
    const y = Math.round(position.getY(v) * 100_000) - minY;
    const z = Math.round(position.getZ(v) * 100_000) - minZ;
    const key = (x * strideY + y) * strideZ + z;
    const triangle = Math.floor(v / 3);
    const previous = vertices.get(key);
    if (previous === undefined) vertices.set(key, triangle);
    else parents[root(triangle)] = root(previous);
  }

  const counts = new Uint32Array(triangleCount);
  const minAxial = new Float32Array(triangleCount).fill(Infinity);
  const maxAxial = new Float32Array(triangleCount).fill(-Infinity);
  let hub = 0;
  for (let t = 0; t < triangleCount; t++) {
    const component = root(t);
    parents[t] = component;
    counts[component] = counts[component]! + 1;
    if (counts[component]! > counts[hub]!) hub = component;
    for (let v = t * 3; v < t * 3 + 3; v++) {
      minAxial[component] = Math.min(minAxial[component]!, position.getX(v));
      maxAxial[component] = Math.max(maxAxial[component]!, position.getX(v));
    }
  }
  const hubWidth = maxAxial[hub]! - minAxial[hub]!;
  const colors = new Float32Array(position.count * 3);
  for (let t = 0; t < triangleCount; t++) {
    const component = parents[t]!;
    const width = maxAxial[component]! - minAxial[component]!;
    let color = YELLOW;
    if (component === hub) {
      // The spoke/rim geometry ends below 18 mm; the yellow plate starts
      // beyond 20 mm. Use this gap to color the centre on both wheel faces.
      let radiusSquared = 0;
      for (let v = t * 3; v < t * 3 + 3; v++) {
        radiusSquared = Math.max(
          radiusSquared,
          position.getY(v) ** 2 + position.getZ(v) ** 2,
        );
      }
      if (radiusSquared < 0.18 ** 2) color = BLACK;
    } else if (width > hubWidth * 0.75) {
      color = PIN;
    } else if (width > hubWidth * 0.25) {
      color = BLACK;
    }
    for (let v = t * 3; v < t * 3 + 3; v++) {
      colors[v * 3] = color.r;
      colors[v * 3 + 1] = color.g;
      colors[v * 3 + 2] = color.b;
    }
  }
  return new BufferAttribute(colors, 3);
}
