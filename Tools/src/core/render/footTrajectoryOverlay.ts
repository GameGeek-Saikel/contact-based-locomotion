import * as THREE from "three";
import type { AnalysisResult } from "../../types/analysis";
import { clamp } from "../../lib/misc";
import { computeFootTrajectories } from "../debug/footTrajectory";

const FOOT_COLORS = { left: 0x35c4d7, right: 0xf08a3c } as const;

/**
 * Tube arcs along each foot's sole trajectory.
 *
 * The path comes straight from the analysis series in world space, so it shows the motion
 * the analyzer measured rather than the currently displayed character position.
 */
export class FootTrajectoryPreview {
  readonly group = new THREE.Group();
  private lastAnalysis: Pick<AnalysisResult, "series"> | null = null;
  private lastRadiusM = 0;
  private lastMotionKey = "";

  constructor() {
    this.group.name = "debug-foot-trajectories";
    this.group.visible = false;
  }

  /** Rebuild only when the analysis, the model scale, or the body motion changes. */
  update(
    active: boolean,
    analysis: Pick<AnalysisResult, "series"> | null,
    modelHeightM: number | null,
    motionKey = "",
    offsetAtTime?: (time: number) => [number, number] | null,
  ): void {
    if (!active) {
      this.group.visible = false;
      return;
    }
    // Keep the path readable without letting the tube cover the foot it describes. This stays
    // well below the old 1 cm tube while keeping more than one screen pixel at a normal framing.
    const radius = clamp((modelHeightM ?? 1.8) * 0.0024, 0.0022, 0.005);
    if (
      analysis !== this.lastAnalysis ||
      Math.abs(radius - this.lastRadiusM) > 1e-5 ||
      motionKey !== this.lastMotionKey
    ) {
      this.lastAnalysis = analysis;
      this.lastRadiusM = radius;
      this.lastMotionKey = motionKey;
      this.rebuild(analysis, radius, offsetAtTime);
    }
    this.group.visible = this.group.children.length > 0;
  }

  private rebuild(
    analysis: Pick<AnalysisResult, "series"> | null,
    radiusM: number,
    offsetAtTime?: (time: number) => [number, number] | null,
  ): void {
    this.disposeChildren();
    const trajectories = computeFootTrajectories(analysis, undefined, offsetAtTime, "toe");
    for (const trajectory of trajectories) {
      const curve = new THREE.CatmullRomCurve3(
        trajectory.points.map((point) => new THREE.Vector3(point[0], point[1], point[2])),
        false,
        "centripetal",
        0.5,
      );
      const segments = Math.min(480, Math.max(16, trajectory.points.length * 2));
      const geometry = new THREE.TubeGeometry(curve, segments, radiusM, 6, false);
      const material = new THREE.MeshBasicMaterial({
        color: FOOT_COLORS[trajectory.foot],
        transparent: true,
        opacity: 0.88,
        depthWrite: false,
        toneMapped: false,
      });
      const mesh = new THREE.Mesh(geometry, material);
      mesh.name = "foot-trajectory-" + trajectory.foot;
      mesh.renderOrder = 6;
      this.group.add(mesh);
    }
  }

  private disposeChildren(): void {
    for (const child of this.group.children) {
      const mesh = child as THREE.Mesh;
      mesh.geometry.dispose();
      (mesh.material as THREE.Material).dispose();
    }
    this.group.clear();
  }

  /** Release every tube geometry and material. */
  dispose(): void {
    this.disposeChildren();
    this.group.removeFromParent();
    this.lastAnalysis = null;
  }
}
