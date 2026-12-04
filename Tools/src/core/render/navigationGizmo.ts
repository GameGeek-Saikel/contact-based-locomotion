import * as THREE from "three";
import { getLocale, t } from "../../i18n";

/** Axis of one navigation-gizmo ball. */
export type GizmoAxis = "x" | "y" | "z";

/** Size of the gizmo box in CSS pixels. */
const GIZMO_SIZE = 104;
const GIZMO_CENTER = GIZMO_SIZE / 2;
const GIZMO_RADIUS = 34;
const BALL_RADIUS = 11;
const NEGATIVE_RADIUS = 8;

interface AxisSpec {
  axis: GizmoAxis;
  label: string;
  direction: THREE.Vector3;
  color: string;
  titleId: string;
}

/** Studio axis colors and click targets. */
const AXES: readonly AxisSpec[] = [
  { axis: "x", label: "X", direction: new THREE.Vector3(1, 0, 0), color: "#ff6b6b", titleId: "gizmo-axis-x" },
  { axis: "y", label: "Y", direction: new THREE.Vector3(0, 1, 0), color: "#74e6a8", titleId: "gizmo-axis-y" },
  { axis: "z", label: "Z", direction: new THREE.Vector3(0, 0, 1), color: "#6fa8ff", titleId: "gizmo-axis-z" },
];

/** Screen placement of one projected axis. */
export interface GizmoAxisProjection {
  axis: GizmoAxis;
  label: string;
  color: string;
  title: string;
  /** Ball centre in gizmo pixels. */
  screenX: number;
  screenY: number;
  /** Line end in gizmo pixels, pulled back to the ball edge. */
  lineX: number;
  lineY: number;
  /** Camera-space depth; positive values point toward the viewer. */
  depth: number;
  scale: number;
}

/** Screen placement of one negative-axis ring. */
export interface GizmoNegativeProjection {
  axis: GizmoAxis;
  color: string;
  screenX: number;
  screenY: number;
  depth: number;
  radius: number;
}

/**
 * Project the three world axes into the flat navigation-gizmo box.
 *
 * `worldToCamera` is the inverse of the active camera orientation. The result is pure and does
 * not touch the DOM, so the projection contract is testable without WebGL.
 */
export function projectGizmoAxes(worldToCamera: THREE.Quaternion): GizmoAxisProjection[] {
  return AXES.map((spec) => {
    const cameraSpace = spec.direction.clone().applyQuaternion(worldToCamera);
    const depth = cameraSpace.z;
    const scale = Math.min(1.2, Math.max(0.8, 1 + depth * 0.14));
    const screenX = GIZMO_CENTER + cameraSpace.x * GIZMO_RADIUS;
    const screenY = GIZMO_CENTER - cameraSpace.y * GIZMO_RADIUS;
    // The screen-space ball distance is foreshortened when the axis points toward the camera.
    // End the shaft at the ball edge, not at a fixed radius, or it pokes out the far side.
    const ballDistance = Math.hypot(screenX - GIZMO_CENTER, screenY - GIZMO_CENTER);
    const lineDistance = Math.max(0, ballDistance - BALL_RADIUS * scale);
    const unitX = ballDistance > 1e-6 ? (screenX - GIZMO_CENTER) / ballDistance : 0;
    const unitY = ballDistance > 1e-6 ? (screenY - GIZMO_CENTER) / ballDistance : 0;
    return {
      axis: spec.axis,
      label: spec.label,
      color: spec.color,
      title: t(spec.titleId),
      screenX,
      screenY,
      lineX: GIZMO_CENTER + unitX * lineDistance,
      lineY: GIZMO_CENTER + unitY * lineDistance,
      depth,
      scale,
    };
  });
}

/**
 * Project the negative end of each axis as a hollow ring.
 *
 * The rings mirror Blender: they show the opposite side of each axis without adding a second
 * click target or a second label.
 */
export function projectGizmoNegativeAxes(worldToCamera: THREE.Quaternion): GizmoNegativeProjection[] {
  return AXES.map((spec) => {
    const cameraSpace = spec.direction.clone().negate().applyQuaternion(worldToCamera);
    const depth = cameraSpace.z;
    const scale = Math.min(1.2, Math.max(0.8, 1 + depth * 0.14));
    return {
      axis: spec.axis,
      color: spec.color,
      screenX: GIZMO_CENTER + cameraSpace.x * GIZMO_RADIUS,
      screenY: GIZMO_CENTER - cameraSpace.y * GIZMO_RADIUS,
      depth,
      radius: NEGATIVE_RADIUS * scale,
    };
  });
}

/** Callbacks the stage installs on the gizmo. */
export interface NavigationGizmoCallbacks {
  onAxis: (axis: GizmoAxis) => void;
}

/**
 * Blender-style navigation gizmo in the viewport corner.
 *
 * The gizmo is DOM, not a second WebGL scene: real buttons keep the axis labels crisp and
 * accessible, and per-frame projection keeps the balls aligned with the camera.
 */
export class NavigationGizmo {
  private readonly root: HTMLDivElement;
  private readonly lines = new Map<GizmoAxis, SVGLineElement>();
  private readonly buttons = new Map<GizmoAxis, HTMLButtonElement>();
  private readonly negativeRings = new Map<GizmoAxis, SVGCircleElement>();
  private readonly worldToCamera = new THREE.Quaternion();
  private labelsLocale = "";

  constructor(container: HTMLElement, callbacks: NavigationGizmoCallbacks) {
    const root = document.createElement("div");
    root.className = "viewport-gizmo";
    root.setAttribute("role", "group");

    const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
    svg.setAttribute("viewBox", "0 0 " + String(GIZMO_SIZE) + " " + String(GIZMO_SIZE));
    svg.setAttribute("aria-hidden", "true");
    svg.classList.add("viewport-gizmo-lines");

    for (const spec of AXES) {
      const line = document.createElementNS("http://www.w3.org/2000/svg", "line");
      line.setAttribute("x1", String(GIZMO_CENTER));
      line.setAttribute("y1", String(GIZMO_CENTER));
      line.setAttribute("stroke", spec.color);
      line.classList.add("viewport-gizmo-line");
      svg.appendChild(line);
      this.lines.set(spec.axis, line);

      const ring = document.createElementNS("http://www.w3.org/2000/svg", "circle");
      ring.setAttribute("stroke", spec.color);
      ring.setAttribute("fill", "none");
      ring.classList.add("viewport-gizmo-negative");
      svg.appendChild(ring);
      this.negativeRings.set(spec.axis, ring);

      const button = document.createElement("button");
      button.type = "button";
      button.className = "viewport-gizmo-axis viewport-gizmo-axis--" + spec.axis;
      button.textContent = spec.label;
      button.style.setProperty("--gizmo-color", spec.color);
      button.addEventListener("click", () => callbacks.onAxis(spec.axis));
      root.appendChild(button);
      this.buttons.set(spec.axis, button);
    }

    root.appendChild(svg);
    this.root = root;
    container.appendChild(root);
    this.applyLabels();
  }

  /** Refresh the accessible axis titles when the locale changes. */
  private applyLabels(): void {
    const locale = getLocale();
    if (locale === this.labelsLocale) return;
    this.labelsLocale = locale;
    this.root.setAttribute("aria-label", t("gizmo-label"));
    for (const spec of AXES) {
      const button = this.buttons.get(spec.axis);
      if (button === undefined) continue;
      const title = t(spec.titleId);
      button.title = title;
      button.setAttribute("aria-label", title);
    }
  }

  /** Place the balls, shafts, and negative rings from the active camera orientation. */
  update(camera: THREE.Camera): void {
    this.applyLabels();
    this.worldToCamera.copy(camera.quaternion).invert();
    for (const projection of projectGizmoAxes(this.worldToCamera)) {
      const line = this.lines.get(projection.axis);
      const button = this.buttons.get(projection.axis);
      if (line === undefined || button === undefined) continue;
      line.setAttribute("x2", projection.lineX.toFixed(2));
      line.setAttribute("y2", projection.lineY.toFixed(2));
      line.style.opacity = (0.55 + 0.45 * ((projection.depth + 1) / 2)).toFixed(3);
      button.style.left = projection.screenX.toFixed(2) + "px";
      button.style.top = projection.screenY.toFixed(2) + "px";
      button.style.transform = "translate(-50%, -50%) scale(" + projection.scale.toFixed(3) + ")";
      button.style.zIndex = projection.depth >= 0 ? "4" : "2";
      button.style.opacity = (0.72 + 0.28 * ((projection.depth + 1) / 2)).toFixed(3);
    }
    for (const projection of projectGizmoNegativeAxes(this.worldToCamera)) {
      const ring = this.negativeRings.get(projection.axis);
      if (ring === undefined) continue;
      ring.setAttribute("cx", projection.screenX.toFixed(2));
      ring.setAttribute("cy", projection.screenY.toFixed(2));
      ring.setAttribute("r", projection.radius.toFixed(2));
      ring.style.opacity = (0.4 + 0.3 * ((projection.depth + 1) / 2)).toFixed(3);
    }
  }

  /** Mark one axis as the current view, or clear the marks. */
  setActiveAxis(axis: GizmoAxis | null): void {
    for (const [key, button] of this.buttons) {
      if (key === axis) button.dataset.active = "true";
      else delete button.dataset.active;
    }
  }

  /** Remove the overlay from the DOM. */
  dispose(): void {
    this.root.remove();
    this.lines.clear();
    this.buttons.clear();
    this.negativeRings.clear();
  }
}
