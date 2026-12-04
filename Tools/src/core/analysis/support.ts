/**
 * Support polygon math. The polygon is the convex hull of the ground contact points projected
 * onto the XY plane. Degenerate inputs (fewer than three non-collinear points) return an empty
 * polygon so charts do not draw a fake shape and stability checks stay unavailable.
 */

/** Convex hull of points in the XY ground plane. */
export interface SupportPolygon {
  /** Hull vertices as flat [x, z] pairs. Empty when the polygon is degenerate. */
  hull: Float32Array;
  /** Number of hull vertices. */
  pointCount: number;
  /** Hull area in m². Zero when the polygon is degenerate. */
  areaM2: number;
  /** True when the input cannot form a polygon. */
  degenerate: boolean;
  /** Mean of the hull vertices, used for drawing labels. */
  centroid: [number, number];
}

const POINT_EPSILON = 1e-9;
const CROSS_EPSILON = 1e-12;
const AREA_EPSILON = 1e-9;

/** Twice the signed area of a triangle in the XY plane. */
function cross(ax: number, az: number, bx: number, bz: number, cx: number, cz: number): number {
  return (bx - ax) * (cz - az) - (bz - az) * (cx - ax);
}

function emptyPolygon(centroid: [number, number]): SupportPolygon {
  return { hull: new Float32Array(0), pointCount: 0, areaM2: 0, degenerate: true, centroid };
}

/**
 * Build the convex hull of `points`, a flat array of [x, z] pairs.
 * The hull is returned in monotone-chain order; fewer than three vertices is degenerate.
 */
export function buildSupportPolygon(points: Float32Array): SupportPolygon {
  const count = Math.floor(points.length / 2);
  const unique: Array<[number, number]> = [];
  let sumX = 0;
  let sumZ = 0;
  for (let index = 0; index < count; index += 1) {
    const x = points[index * 2] ?? 0;
    const z = points[index * 2 + 1] ?? 0;
    if (!Number.isFinite(x) || !Number.isFinite(z)) continue;
    let duplicate = false;
    for (const entry of unique) {
      if (Math.abs(entry[0] - x) <= POINT_EPSILON && Math.abs(entry[1] - z) <= POINT_EPSILON) {
        duplicate = true;
        break;
      }
    }
    if (duplicate) continue;
    unique.push([x, z]);
    sumX += x;
    sumZ += z;
  }
  if (unique.length === 0) return emptyPolygon([0, 0]);
  const meanX = sumX / unique.length;
  const meanZ = sumZ / unique.length;
  if (unique.length < 3) {
    const hull = new Float32Array(unique.length * 2);
    unique.forEach((entry, index) => {
      hull[index * 2] = entry[0];
      hull[index * 2 + 1] = entry[1];
    });
    return { hull, pointCount: unique.length, areaM2: 0, degenerate: true, centroid: [meanX, meanZ] };
  }
  unique.sort((a, b) => (a[0] === b[0] ? a[1] - b[1] : a[0] - b[0]));
  const lower: Array<[number, number]> = [];
  for (const entry of unique) {
    while (
      lower.length >= 2 &&
      cross(
        (lower[lower.length - 2] as [number, number])[0],
        (lower[lower.length - 2] as [number, number])[1],
        (lower[lower.length - 1] as [number, number])[0],
        (lower[lower.length - 1] as [number, number])[1],
        entry[0],
        entry[1],
      ) <= CROSS_EPSILON
    ) {
      lower.pop();
    }
    lower.push(entry);
  }
  const upper: Array<[number, number]> = [];
  for (let index = unique.length - 1; index >= 0; index -= 1) {
    const entry = unique[index] as [number, number];
    while (
      upper.length >= 2 &&
      cross(
        (upper[upper.length - 2] as [number, number])[0],
        (upper[upper.length - 2] as [number, number])[1],
        (upper[upper.length - 1] as [number, number])[0],
        (upper[upper.length - 1] as [number, number])[1],
        entry[0],
        entry[1],
      ) <= CROSS_EPSILON
    ) {
      upper.pop();
    }
    upper.push(entry);
  }
  lower.pop();
  upper.pop();
  const hullPoints = lower.concat(upper);
  if (hullPoints.length < 3) return emptyPolygon([meanX, meanZ]);
  let area = 0;
  for (let index = 0; index < hullPoints.length; index += 1) {
    const current = hullPoints[index] as [number, number];
    const next = hullPoints[(index + 1) % hullPoints.length] as [number, number];
    area += current[0] * next[1] - next[0] * current[1];
  }
  area = Math.abs(area) / 2;
  if (!(area > AREA_EPSILON)) return emptyPolygon([meanX, meanZ]);
  const hull = new Float32Array(hullPoints.length * 2);
  let hullSumX = 0;
  let hullSumZ = 0;
  hullPoints.forEach((entry, index) => {
    hull[index * 2] = entry[0];
    hull[index * 2 + 1] = entry[1];
    hullSumX += entry[0];
    hullSumZ += entry[1];
  });
  return {
    hull,
    pointCount: hullPoints.length,
    areaM2: area,
    degenerate: false,
    centroid: [hullSumX / hullPoints.length, hullSumZ / hullPoints.length],
  };
}

/** True when the XY point lies inside or on the boundary of a non-degenerate polygon. */
export function isInsideSupportPolygon(polygon: SupportPolygon, x: number, z: number): boolean {
  if (polygon.degenerate || polygon.pointCount < 3) return false;
  if (!Number.isFinite(x) || !Number.isFinite(z)) return false;
  const hull = polygon.hull;
  let sign = 0;
  for (let index = 0; index < polygon.pointCount; index += 1) {
    const current = index * 2;
    const next = ((index + 1) % polygon.pointCount) * 2;
    const edgeX = (hull[next] ?? 0) - (hull[current] ?? 0);
    const edgeZ = (hull[next + 1] ?? 0) - (hull[current + 1] ?? 0);
    const pointX = x - (hull[current] ?? 0);
    const pointZ = z - (hull[current + 1] ?? 0);
    const value = edgeX * pointZ - edgeZ * pointX;
    if (Math.abs(value) <= CROSS_EPSILON) continue;
    const edgeSign = value > 0 ? 1 : -1;
    if (sign === 0) sign = edgeSign;
    else if (sign !== edgeSign) return false;
  }
  return true;
}

/** Pack the polygon hull into the fixed support-hull slot stride used by the series. */
export function writeSupportHull(
  target: Float32Array,
  counts: Uint8Array,
  sampleIndex: number,
  polygon: SupportPolygon,
  capacity: number,
): void {
  const slot = sampleIndex * capacity * 3;
  const valid = polygon.degenerate ? 0 : Math.min(capacity, polygon.pointCount);
  counts[sampleIndex] = valid;
  // A hull can exceed the fixed slot capacity. Keep evenly spaced vertices so the drawn
  // polygon still covers every side; the area metric uses the full hull.
  const stride = valid > 0 ? polygon.pointCount / valid : 1;
  for (let index = 0; index < capacity; index += 1) {
    const base = slot + index * 3;
    if (index < valid) {
      const source = Math.min(polygon.pointCount - 1, Math.floor(index * stride));
      target[base] = polygon.hull[source * 2] ?? 0;
      target[base + 1] = 0;
      target[base + 2] = polygon.hull[source * 2 + 1] ?? 0;
    } else {
      target[base] = 0;
      target[base + 1] = 0;
      target[base + 2] = 0;
    }
  }
}
