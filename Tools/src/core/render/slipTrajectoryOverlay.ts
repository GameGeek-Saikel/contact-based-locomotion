import * as THREE from "three";
import { Line2 } from "three/addons/lines/Line2.js";
import { LineGeometry } from "three/addons/lines/LineGeometry.js";
import { LineMaterial } from "three/addons/lines/LineMaterial.js";
import type { AnalysisResult } from "../../types/analysis";
import { computeCurrentSlipPaths, slipLabelAtTime } from "../debug/slipTrajectory";
import type { SlipPath } from "../debug/slipTrajectory";
import type { DebugLabel } from "./debugLabels";

/** Slip is a warning quantity; it uses the penetration red data token. */
const SLIP_COLOR = 0xef5350;
/** The line floats above the floor so it does not z-fight the ground plane. */
const SLIP_LIFT_M = 0.014;
/** Screen-space line width, CSS pixels. Kept constant so a short slip stays visible. */
const SLIP_WIDTH_PX = 3.5;
/** How far the distance label sits above the foot, m. */
const LABEL_LIFT_M = 0.12;

/**
 * Red residual-slip path of the feet currently in contact.
 *
 * The path is the visible sole's displacement relative to the fixed ground after the preview body
 * offset is removed. A well-pinned row leaves a dot at touchdown; a sliding row draws its drift.
 * The line is a screen-space-width Line2 with depth testing disabled, so it keeps a readable width
 * at any camera distance and stays visible when the foot only touches with the toe or heel.
 */
export class SlipTrajectoryPreview {
  readonly group = new THREE.Group();
  private lastAnalysis: Pick<AnalysisResult, "series" | "contacts"> | null = null;
  private lastMotionKey = "";
  private lastContactKey = "";
  private paths: SlipPath[] = [];
  private viewWidth = 1;
  private viewHeight = 1;

  constructor() {
    this.group.name = "debug-slip-trajectories";
    this.group.visible = false;
  }

  /** Rebuild the current stance paths when the contact set changes, then return its labels. */
  update(
    active: boolean,
    analysis: Pick<AnalysisResult, "series" | "contacts"> | null,
    time: number,
    motionKey = "",
    offsetAtTime?: (time: number) => [number, number] | null,
    viewSize?: readonly [number, number] | null,
  ): DebugLabel[] {
    if (!active) {
      this.group.visible = false;
      return [];
    }
    if (viewSize !== undefined && viewSize !== null && viewSize[0] > 0 && viewSize[1] > 0) {
      this.viewWidth = viewSize[0];
      this.viewHeight = viewSize[1];
    }
    const contactKey = currentContactKey(analysis, time);
    if (
      analysis !== this.lastAnalysis ||
      motionKey !== this.lastMotionKey ||
      contactKey !== this.lastContactKey
    ) {
      this.lastAnalysis = analysis;
      this.lastMotionKey = motionKey;
      this.lastContactKey = contactKey;
      this.rebuild(analysis, time, offsetAtTime);
    }
    this.updateResolution();
    this.group.visible = this.group.children.length > 0;
    return this.paths.map((path) => {
      const label = slipLabelAtTime(path, time);
      return {
        id: "slip-" + path.foot,
        text: label.text,
        world: [label.position[0], label.position[1], label.position[2] + LABEL_LIFT_M],
        color: "#ef5350",
        offsetPx: [path.foot === "left" ? -64 : 64, -30],
      };
    });
  }

  private rebuild(
    analysis: Pick<AnalysisResult, "series" | "contacts"> | null,
    time: number,
    offsetAtTime?: (time: number) => [number, number] | null,
  ): void {
    this.disposeChildren();
    this.paths = computeCurrentSlipPaths({ analysis, time, offsetAtTime });
    for (const path of this.paths) {
      const flat: number[] = [];
      for (const point of path.points) {
        flat.push(point[0], point[1], point[2] + SLIP_LIFT_M);
      }
      const geometry = new LineGeometry();
      geometry.setPositions(flat);
      const material = new LineMaterial({
        color: SLIP_COLOR,
        linewidth: SLIP_WIDTH_PX,
        transparent: true,
        opacity: 1,
        // Draw the trail through the foot and floor: a short slip is otherwise hidden by the shoe.
        depthTest: false,
        depthWrite: false,
        toneMapped: false,
      });
      material.resolution.set(this.viewWidth, this.viewHeight);
      const line = new Line2(geometry, material);
      line.name = "slip-trajectory-" + path.foot;
      line.renderOrder = 20;
      line.frustumCulled = false;
      line.computeLineDistances();
      this.group.add(line);
    }
  }

  /** Keep the screen-space width correct after a viewport resize. */
  private updateResolution(): void {
    for (const child of this.group.children) {
      const material = (child as Line2).material as LineMaterial;
      material.resolution.set(this.viewWidth, this.viewHeight);
    }
  }

  private disposeChildren(): void {
    for (const child of this.group.children) {
      const line = child as Line2;
      line.geometry.dispose();
      (line.material as THREE.Material).dispose();
    }
    this.group.clear();
  }

  /** Release every line geometry and material. */
  dispose(): void {
    this.disposeChildren();
    this.paths = [];
    this.group.removeFromParent();
    this.lastAnalysis = null;
    this.lastContactKey = "";
  }
}

/** Identity of the contacts active at one time, so a stance change forces a rebuild. */
function currentContactKey(
  analysis: Pick<AnalysisResult, "series" | "contacts"> | null,
  time: number,
): string {
  if (analysis === null) return "";
  return analysis.contacts
    .filter((contact) => time >= contact.startTime - 1e-9 && time <= contact.endTime + 1e-9)
    .map((contact) => contact.foot + ":" + contact.startIndex + ":" + contact.endIndex)
    .join("|");
}