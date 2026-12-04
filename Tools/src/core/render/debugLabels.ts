import * as THREE from "three";

/** One world-anchored text label produced by a debug preview. */
export interface DebugLabel {
  /** Stable identity; the DOM layer reuses one node per id. */
  id: string;
  text: string;
  /** World-space anchor in studio coordinates. */
  world: [number, number, number];
  /** CSS color of the text. */
  color: string;
  /** Screen-space offset applied after projection, CSS pixels. */
  offsetPx?: [number, number];
}

/** A label projected into CSS pixels, ready for the DOM layer. */
export interface ScreenDebugLabel {
  id: string;
  text: string;
  x: number;
  y: number;
  color: string;
  visible: boolean;
}

/**
 * Project world labels onto the viewport.
 *
 * A label behind the camera or outside the drawing area is returned with `visible: false`; the
 * caller keeps its DOM node so an on-screen label does not flash when the camera clips it.
 */
export function projectDebugLabels(
  labels: readonly DebugLabel[],
  camera: THREE.Camera,
  width: number,
  height: number,
): ScreenDebugLabel[] {
  if (!(width > 0) || !(height > 0)) return [];
  const projected: ScreenDebugLabel[] = [];
  const point = new THREE.Vector3();
  for (const label of labels) {
    const offset = label.offsetPx ?? [0, 0];
    point.set(label.world[0], label.world[1], label.world[2]).project(camera);
    const x = (point.x * 0.5 + 0.5) * width + offset[0];
    const y = (-point.y * 0.5 + 0.5) * height + offset[1];
    const visible =
      point.z >= -1 &&
      point.z <= 1 &&
      x >= 0 &&
      x <= width &&
      y >= 0 &&
      y <= height;
    projected.push({ id: label.id, text: label.text, x, y, color: label.color, visible });
  }
  return projected;
}