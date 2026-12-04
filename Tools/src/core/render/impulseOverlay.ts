import * as THREE from "three";
import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { Foot } from "../../types/common";
import type { LocomotionProfile } from "../../types/profile";
import { computeDriveImpulses } from "../debug/driveImpulse";
import type { DriveImpulseVector } from "../debug/driveImpulse";
import { interpolateScalar } from "../analysis/series";
import { formatUnit } from "../../lib/format";
import type { DebugLabel } from "./debugLabels";

/** Studio data colors; they match --c-data-left and --c-data-right. */
const FOOT_COLORS = { left: 0x35c4d7, right: 0xf08a3c } as const;
const FOOT_LABEL_COLORS = { left: "#35c4d7", right: "#f08a3c" } as const;

/** Fixed geometry that mirrors the model-direction triad. Only the shaft body changes length. */
const SHAFT_RADIUS_M = 0.015;
const HEAD_RADIUS_M = 0.032;
const HEAD_LENGTH_M = 0.075;
const CENTER_MARK_RADIUS_M = 0.01;
/** Half the lateral gap between two nearly parallel foot arrows, m. */
const FOOT_ARROW_SEPARATION_M = 0.02;
/** Directions at least this parallel would draw one arrow over the other. */
const OVERLAP_DIRECTION_DOT = 0.985;

/** One cylinder-and-cone arrow in one foot color. */
class ImpulseArrow {
  readonly group = new THREE.Group();
  private readonly material: THREE.MeshBasicMaterial;
  private readonly shaft: THREE.Mesh;
  private readonly head: THREE.Mesh;
  private readonly up = new THREE.Vector3(0, 1, 0);

  constructor(color: number) {
    this.material = new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.96,
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
    });
    const shaftGeometry = new THREE.CylinderGeometry(1, 1, 1, 16, 1, true);
    shaftGeometry.translate(0, 0.5, 0);
    this.shaft = new THREE.Mesh(shaftGeometry, this.material);
    const headGeometry = new THREE.ConeGeometry(1, 1, 20);
    headGeometry.translate(0, 0.5, 0);
    this.head = new THREE.Mesh(headGeometry, this.material);
    this.group.add(this.shaft, this.head);
    this.group.visible = false;
    this.group.renderOrder = 8;
  }

  /** Place the arrow; hides itself for a zero vector. Only the shaft body changes length. */
  set(vector: DriveImpulseVector): void {
    const direction = new THREE.Vector3(vector.direction[0], vector.direction[1], vector.direction[2]);
    if (vector.bodyLengthM <= 1e-4 || direction.lengthSq() < 1e-12) {
      this.hide();
      return;
    }
    direction.normalize();
    this.group.position.set(vector.origin[0], vector.origin[1], vector.origin[2]);
    this.group.quaternion.setFromUnitVectors(this.up, direction);
    const shaftLength = Math.max(1e-4, vector.bodyLengthM);
    this.shaft.scale.set(SHAFT_RADIUS_M, shaftLength, SHAFT_RADIUS_M);
    this.head.position.set(0, shaftLength, 0);
    this.head.scale.set(HEAD_RADIUS_M, HEAD_LENGTH_M, HEAD_RADIUS_M);
    this.group.visible = true;
  }

  hide(): void {
    this.group.visible = false;
  }

  dispose(): void {
    this.shaft.geometry.dispose();
    this.head.geometry.dispose();
    this.material.dispose();
    this.group.removeFromParent();
  }
}

/** Dot product of two arrow directions, used to detect arrows that would overlap. */
function directionDot(first: DriveImpulseVector | undefined, second: DriveImpulseVector | undefined): number {
  if (first === undefined || second === undefined) return -1;
  return (
    first.direction[0] * second.direction[0] +
    first.direction[1] * second.direction[1] +
    first.direction[2] * second.direction[2]
  );
}

/**
 * Authored drive-impulse arrows for the contact rows active at the current time.
 *
 * Both arrows are anchored at the model center and stay visible through the body. The left and
 * right arrows use the foot data colors, and the shaft body alone encodes the magnitude. Two nearly
 * parallel arrows fan apart at the anchor so both colors remain readable; the center mark keeps
 * the true anchor visible.
 */
export class DriveImpulsePreview {
  readonly group = new THREE.Group();
  private readonly arrows = new Map<Foot, ImpulseArrow>();
  private readonly centerMark: THREE.Mesh;
  private readonly centerMaterial: THREE.MeshBasicMaterial;

  constructor() {
    this.group.name = "debug-drive-impulse";
    this.group.visible = false;
    for (const foot of FEET) {
      const arrow = new ImpulseArrow(FOOT_COLORS[foot]);
      this.arrows.set(foot, arrow);
      this.group.add(arrow.group);
    }
    this.centerMaterial = new THREE.MeshBasicMaterial({
      color: 0xe8eef7,
      transparent: true,
      opacity: 0.9,
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
    });
    this.centerMark = new THREE.Mesh(new THREE.SphereGeometry(1, 10, 8), this.centerMaterial);
    this.centerMark.renderOrder = 9;
    this.centerMark.visible = false;
    this.group.add(this.centerMark);
  }

  update(
    active: boolean,
    analysis: AnalysisResult | null,
    time: number,
    profile: LocomotionProfile,
    activeAnimationId: string | null,
    worldOffset: readonly [number, number] = [0, 0],
  ): DebugLabel[] {
    for (const arrow of this.arrows.values()) arrow.hide();
    this.centerMark.visible = false;
    if (!active || analysis === null) {
      this.group.visible = false;
      return [];
    }
    const projected = computeDriveImpulses({ analysis, profile, activeAnimationId, time }).map((vector) => ({
      ...vector,
      origin: [
        vector.origin[0] + worldOffset[0],
        vector.origin[1] + worldOffset[1],
        vector.origin[2],
      ] as [number, number, number],
    }));
    if (projected.length === 0) {
      this.group.visible = false;
      return [];
    }
    const yaw = interpolateScalar(analysis.series.rootYaw, analysis.series, time);
    const lateralX = -Math.sin(yaw);
    const lateralY = Math.cos(yaw);
    const overlapping = projected.length === 2 && directionDot(projected[0], projected[1]) > OVERLAP_DIRECTION_DOT;
    const labels: DebugLabel[] = [];
    for (const vector of projected) {
      const arrow = this.arrows.get(vector.foot);
      if (arrow === undefined) continue;
      let renderVector = vector;
      if (overlapping) {
        // Fan only the render origin so both foot colors stay readable; the data anchor stays COM.
        const side = vector.foot === "left" ? -1 : 1;
        renderVector = {
          ...vector,
          origin: [
            vector.origin[0] + lateralX * side * FOOT_ARROW_SEPARATION_M,
            vector.origin[1] + lateralY * side * FOOT_ARROW_SEPARATION_M,
            vector.origin[2],
          ],
        };
      }
      arrow.set(renderVector);
      // Keep the magnitude on the shaft, not beyond the head, so it reads as the vector's length.
      const labelDistance = renderVector.bodyLengthM * 0.55;
      labels.push({
        id: "impulse-" + vector.foot,
        text: formatUnit(vector.magnitudeNs, "N·s", 1),
        world: [
          renderVector.origin[0] + renderVector.direction[0] * labelDistance,
          renderVector.origin[1] + renderVector.direction[1] * labelDistance,
          renderVector.origin[2] + renderVector.direction[2] * labelDistance,
        ],
        color: FOOT_LABEL_COLORS[vector.foot],
        offsetPx: [vector.foot === "left" ? -50 : 50, vector.foot === "left" ? -18 : 18],
      });
    }
    const center = projected[0]?.origin ?? [0, 0, 0];
    this.centerMark.position.set(center[0], center[1], center[2]);
    this.centerMark.scale.setScalar(CENTER_MARK_RADIUS_M);
    this.centerMark.visible = true;
    this.group.visible = true;
    return labels;
  }

  dispose(): void {
    for (const arrow of this.arrows.values()) arrow.dispose();
    this.arrows.clear();
    this.centerMark.geometry.dispose();
    this.centerMaterial.dispose();
    this.centerMark.removeFromParent();
    this.group.removeFromParent();
  }
}
