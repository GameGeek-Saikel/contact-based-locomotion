import type { Vec3 } from "../../types/common";

/** Axis-aligned bounds of the normalized model, in meters, Z-up. */
export interface ModelBounds {
  min: Vec3;
  max: Vec3;
  size: Vec3;
  center: Vec3;
}

/** Camera placement computed from bounds. */
export interface CameraFraming {
  position: Vec3;
  target: Vec3;
  near: number;
  far: number;
}

/** Axis-aligned views available from the navigation gizmo. */
export type CameraViewAxis = "front" | "left" | "top";

/** Orthographic framing of one axis-aligned view. */
export interface AxisViewFraming {
  position: Vec3;
  target: Vec3;
  up: Vec3;
  /** Half the visible height in meters; the caller derives the width from the aspect. */
  halfHeight: number;
  near: number;
  far: number;
}

/** Default three-quarter front view from the forward-right-above octant. */
const VIEW_DIRECTION: Vec3 = [1.05, 0.85, 0.55];

/** Bounds used when no asset is loaded, so the empty scene still has a camera. */
const EMPTY_BOUNDS: ModelBounds = {
  min: [-1, -1, 0],
  max: [1, 1, 1.8],
  size: [2, 2, 1.8],
  center: [0, 0, 0.9],
};

/** Half the diagonal of the bounds; never below 0.05 m. */
export function framingRadius(bounds: ModelBounds | null): number {
  const resolved = bounds ?? EMPTY_BOUNDS;
  const [x, y, z] = resolved.size;
  return Math.max(0.05, Math.hypot(x, y, z) * 0.5);
}

/**
 * Fit a perspective camera around the bounds.
 *
 * The horizontal field of view shrinks with the aspect ratio, so the limiting axis decides the
 * distance and a portrait viewport still contains the model.
 */
export function computeFraming(
  bounds: ModelBounds | null,
  fovYDeg: number,
  aspect: number,
  padding: number,
): CameraFraming {
  const resolved = bounds ?? EMPTY_BOUNDS;
  const radius = framingRadius(resolved);
  const fovY = (fovYDeg * Math.PI) / 180;
  const safeAspect = Math.max(0.2, aspect);
  const fovX = 2 * Math.atan(Math.tan(fovY / 2) * safeAspect);
  const limiting = Math.min(fovY, fovX);
  const distance = (radius / Math.sin(limiting / 2)) * Math.max(1, padding);
  const directionLength = Math.hypot(VIEW_DIRECTION[0], VIEW_DIRECTION[1], VIEW_DIRECTION[2]);
  const [cx, cy, cz] = resolved.center;
  const position: Vec3 = [
    cx + (VIEW_DIRECTION[0] / directionLength) * distance,
    cy + (VIEW_DIRECTION[1] / directionLength) * distance,
    cz + (VIEW_DIRECTION[2] / directionLength) * distance,
  ];
  return {
    position,
    target: [cx, cy, cz],
    near: Math.max(0.01, radius * 0.02),
    far: Math.max(120, distance + radius * 120),
  };
}

/** Framing for the fit command: tight but with a small margin. */
export function fitCamera(bounds: ModelBounds | null, fovYDeg: number, aspect: number): CameraFraming {
  return computeFraming(bounds, fovYDeg, aspect, 1.24);
}

/** Axis directions and the screen-plane spans of each orthographic view. */
function axisViewSpec(axis: CameraViewAxis, size: Vec3): { direction: Vec3; up: Vec3; spanX: number; spanY: number } {
  switch (axis) {
    case "front":
      return { direction: [1, 0, 0], up: [0, 0, 1], spanX: size[1], spanY: size[2] };
    case "left":
      return { direction: [0, -1, 0], up: [0, 0, 1], spanX: size[0], spanY: size[2] };
    case "top":
      // A tiny tilt keeps the camera up vector valid and puts +Y at the top of the screen.
      return { direction: [0, -0.001, 1], up: [0, 0, 1], spanX: size[0], spanY: size[1] };
  }
}

/**
 * Compute the orthographic framing of one axis-aligned view.
 *
 * The half-height contains the spans of both screen axes, so a narrow viewport still shows the
 * whole model.
 */
export function axisViewFraming(
  bounds: ModelBounds | null,
  axis: CameraViewAxis,
  aspect: number,
  padding = 1.12,
): AxisViewFraming {
  const resolved = bounds ?? EMPTY_BOUNDS;
  const radius = framingRadius(resolved);
  const spec = axisViewSpec(axis, resolved.size);
  const safeAspect = Math.max(0.2, aspect);
  // Front and left share one horizontal span so switching between X and Y never rescales the
  // character. Top keeps its own XY footprint.
  const spanX = axis === "top" ? spec.spanX : Math.max(resolved.size[0], resolved.size[1]);
  const halfHeight = Math.max(spec.spanY / 2, spanX / (2 * safeAspect)) * padding;
  const distance = radius * 4 + 2;
  const [cx, cy, cz] = resolved.center;
  const dirLength = Math.hypot(spec.direction[0], spec.direction[1], spec.direction[2]);
  const position: Vec3 = [
    cx + (spec.direction[0] / dirLength) * distance,
    cy + (spec.direction[1] / dirLength) * distance,
    cz + (spec.direction[2] / dirLength) * distance,
  ];
  return {
    position,
    target: [cx, cy, cz],
    up: spec.up,
    halfHeight,
    near: 0.01,
    far: distance + radius * 8 + 10,
  };
}

/**
 * Perspective distance that shows the same vertical half-height as an orthographic view.
 *
 * Switching from an axis view to free perspective keeps the apparent model size instead of
 * jumping to the orthographic camera distance.
 */
export function perspectiveDistanceForHalfHeight(halfHeight: number, fovYDeg: number): number {
  const fov = (fovYDeg * Math.PI) / 180;
  return Math.max(0.05, halfHeight / Math.max(0.05, Math.tan(fov / 2)));
}

/** Horizontal extent the ground grid and the shadow frustum cover, meters. */
export function groundExtent(bounds: ModelBounds | null): number {
  const resolved = bounds ?? EMPTY_BOUNDS;
  const widest = Math.max(resolved.size[0], resolved.size[1], 2);
  return Math.min(240, Math.max(12, widest * 6));
}