import * as THREE from "three";
import { clone as cloneWithSkeleton } from "three/addons/utils/SkeletonUtils.js";
import type { AnalysisResult } from "../../types/analysis";
import type { Foot } from "../../types/common";
import type { RigMapping } from "../../types/rig";
import { clamp } from "../../lib/misc";
import { computeInitialContactDecals, type InitialContactDecal } from "../debug/initialContact";
import { buildFootMeshParts, projectFootParts, type ProjectedFootprint } from "./contactFootprintProjection";

/** Lift above the floor that keeps the decals clear of the grid and shadow catcher, m. */
const DECAL_LIFT_M = 0.0012;
/** Footprint length as a fraction of model height, used only when no mesh projection is available. */
const FOOTPRINT_HEIGHT_FRACTION = 0.17;
const MIN_FOOTPRINT_LENGTH_M = 0.08;
const MAX_FOOTPRINT_LENGTH_M = 0.45;
/** Decal raster resolution bounds. The footprint is usually 0.2-0.4 m across. */
const MIN_DECAL_PIXELS = 24;
const MAX_DECAL_PIXELS = 384;
const DECAL_PIXELS_PER_METER = 768;
/** Fill and outline alphas inside the generated projection texture. */
const DECAL_FILL_ALPHA = 0.27;
const DECAL_OUTLINE_ALPHA = 0.92;

/** Studio data colors; they match --c-data-left and --c-data-right. */
const FOOT_COLORS = { left: 0x35c4d7, right: 0xf08a3c } as const;

/** Optional renderer context used to project the actual posed foot mesh. */
export interface ContactDecalUpdateOptions {
  modelHeightM?: number | null;
  assetRoot?: THREE.Object3D | null;
  assetClips?: readonly THREE.AnimationClip[];
  assetRevision?: number;
  clipName?: string | null;
  rigMapping?: RigMapping | null;
  /** Playback time used to reveal each decal when its real touchdown happens. */
  time?: number;
  /**
   * World XY offset of the CBL character at this frame.
   *
   * A fixed-ground preview translates the character instead of scrolling the floor. Adding this
   * offset to the ground travel keeps each stamp at the world point where its foot touched down.
   */
  worldOffset?: [number, number] | null;
  /**
   * Accumulated ground travel from one playback time to another.
   *
   * Supplying this makes a stamp follow the same ground track as the preview grid, including the
   * loop seam where the tail touchdown is carried into the clip start of the next cycle.
   */
  groundTravelBetween?: (fromTime: number, toTime: number) => [number, number] | null;
}

/** Older callers passed only the model height. Keep that path for fallback-only previews. */
export type ContactDecalUpdateInput = ContactDecalUpdateOptions | number | null;

interface DecalRecord {
  mesh: THREE.Mesh;
  foot: Foot;
  contactIndex: number;
  startTime: number;
  endTime: number;
  /** Lift-off time of the clip-start continuation for a loop-wrapped plant, or null. */
  seamEndTime: number | null;
  /** Clip duration used to carry a wrapped plant across the seam, s. */
  cycleDurationS: number;
  /** Resting position of the stamp at its touchdown, before ground travel. */
  baseX: number;
  baseY: number;
  baseZ: number;
}

/** One posed-foot projection plus the flat plane that carries it. */
interface ProjectedDecalAsset {
  mesh: THREE.Mesh;
  texture: THREE.Texture;
  geometry: THREE.BufferGeometry;
  material: THREE.Material;
}

/** Footprint length derived from the loaded model height, used only for the no-mesh fallback. */
export function footprintLengthForModel(modelHeightM: number | null): number {
  const height = modelHeightM !== null && Number.isFinite(modelHeightM) ? modelHeightM : 1.8;
  return clamp(height * FOOTPRINT_HEIGHT_FRACTION, MIN_FOOTPRINT_LENGTH_M, MAX_FOOTPRINT_LENGTH_M);
}

function colorChannels(hex: number): [number, number, number] {
  return [(hex >> 16) & 0xff, (hex >> 8) & 0xff, hex & 0xff];
}

function decalCanvasSize(widthM: number, heightM: number): [number, number] {
  const longest = Math.max(widthM, heightM, 1e-3);
  const scaled = Math.round(longest * DECAL_PIXELS_PER_METER);
  const longestPixels = clamp(scaled, MIN_DECAL_PIXELS, MAX_DECAL_PIXELS);
  const aspect = widthM / Math.max(heightM, 1e-6);
  if (aspect >= 1) {
    return [longestPixels, Math.max(MIN_DECAL_PIXELS / 2, Math.round(longestPixels / aspect))];
  }
  return [Math.max(MIN_DECAL_PIXELS / 2, Math.round(longestPixels * aspect)), longestPixels];
}

/**
 * Rasterize the projected foot triangles into a transparent decal texture.
 *
 * Every triangle is filled separately into an opaque mask first. The mask makes overlapping top
 * and bottom surfaces collapse into one silhouette instead of compounding alpha. A one-pixel
 * boundary pass adds a readable outline around the union.
 */
function createProjectedTexture(
  projection: ProjectedFootprint,
  colorHex: number,
): { texture: THREE.CanvasTexture; widthM: number; heightM: number; centerX: number; centerY: number } | null {
  if (projection.triangleCount === 0) return null;
  const pad = Math.max(0.006, Math.max(projection.maxX - projection.minX, projection.maxY - projection.minY) * 0.08);
  const minX = projection.minX - pad;
  const minY = projection.minY - pad;
  const maxX = projection.maxX + pad;
  const maxY = projection.maxY + pad;
  const widthM = maxX - minX;
  const heightM = maxY - minY;
  if (!(widthM > 1e-6) || !(heightM > 1e-6)) return null;
  const [pixelWidth, pixelHeight] = decalCanvasSize(widthM, heightM);
  const canvas = document.createElement("canvas");
  canvas.width = pixelWidth;
  canvas.height = pixelHeight;
  const context = canvas.getContext("2d", { willReadFrequently: true });
  if (context === null) return null;

  context.clearRect(0, 0, pixelWidth, pixelHeight);
  context.fillStyle = "rgba(255, 255, 255, 1)";
  const toPixelX = (x: number): number => ((x - minX) / widthM) * pixelWidth;
  const toPixelY = (y: number): number => ((maxY - y) / heightM) * pixelHeight;
  const triangles = projection.triangles;
  for (let index = 0; index + 5 < triangles.length; index += 6) {
    context.beginPath();
    context.moveTo(toPixelX(triangles[index] ?? 0), toPixelY(triangles[index + 1] ?? 0));
    context.lineTo(toPixelX(triangles[index + 2] ?? 0), toPixelY(triangles[index + 3] ?? 0));
    context.lineTo(toPixelX(triangles[index + 4] ?? 0), toPixelY(triangles[index + 5] ?? 0));
    context.closePath();
    context.fill();
  }

  const image = context.getImageData(0, 0, pixelWidth, pixelHeight);
  const data = image.data;
  const [red, green, blue] = colorChannels(colorHex);
  const alphaAt = (x: number, y: number): number => {
    if (x < 0 || y < 0 || x >= pixelWidth || y >= pixelHeight) return 0;
    return data[(y * pixelWidth + x) * 4 + 3] ?? 0;
  };
  const fillAlpha = Math.round(DECAL_FILL_ALPHA * 255);
  const outlineAlpha = Math.round(DECAL_OUTLINE_ALPHA * 255);
  for (let y = 0; y < pixelHeight; y += 1) {
    for (let x = 0; x < pixelWidth; x += 1) {
      const offset = (y * pixelWidth + x) * 4;
      if ((data[offset + 3] ?? 0) < 8) {
        data[offset + 3] = 0;
        continue;
      }
      const boundary =
        alphaAt(x - 1, y) < 8 ||
        alphaAt(x + 1, y) < 8 ||
        alphaAt(x, y - 1) < 8 ||
        alphaAt(x, y + 1) < 8;
      data[offset] = red;
      data[offset + 1] = green;
      data[offset + 2] = blue;
      data[offset + 3] = boundary ? outlineAlpha : fillAlpha;
    }
  }
  context.putImageData(image, 0, 0);

  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.generateMipmaps = false;
  texture.needsUpdate = true;
  return { texture, widthM, heightM, centerX: (minX + maxX) / 2, centerY: (minY + maxY) / 2 };
}

function createProjectedDecal(
  projection: ProjectedFootprint,
  colorHex: number,
): ProjectedDecalAsset | null {
  const textureInfo = createProjectedTexture(projection, colorHex);
  if (textureInfo === null) return null;
  const geometry = new THREE.PlaneGeometry(textureInfo.widthM, textureInfo.heightM);
  const material = new THREE.MeshBasicMaterial({
    map: textureInfo.texture,
    transparent: true,
    depthTest: true,
    depthWrite: false,
    side: THREE.DoubleSide,
    toneMapped: false,
  });
  const mesh = new THREE.Mesh(geometry, material);
  mesh.renderOrder = 4;
  mesh.position.set(textureInfo.centerX, textureInfo.centerY, DECAL_LIFT_M);
  return { mesh, texture: textureInfo.texture, geometry, material };
}

/** A flat fallback footprint used only when the posed foot geometry cannot be resolved. */
function createFallbackDecal(
  mark: InitialContactDecal,
  lengthM: number,
): { mesh: THREE.Mesh; geometry: THREE.BufferGeometry; material: THREE.Material } {
  const shape = createFootprintShape(lengthM);
  const geometry = new THREE.ShapeGeometry(shape, 18);
  const material = new THREE.MeshBasicMaterial({
    color: FOOT_COLORS[mark.foot],
    transparent: true,
    opacity: 0.27,
    side: THREE.DoubleSide,
    depthTest: true,
    depthWrite: false,
    toneMapped: false,
  });
  const mesh = new THREE.Mesh(geometry, material);
  mesh.renderOrder = 4;
  mesh.position.set(mark.position[0], mark.position[1], DECAL_LIFT_M);
  mesh.rotation.z = mark.yawRad;
  return { mesh, geometry, material };
}

/**
 * Floor decals stamped at every real foot touchdown.
 *
 * When the preview context supplies the asset and rig, each decal is generated by cloning the
 * character, evaluating the authored clip at the exact touchdown time, and projecting the posed
 * foot mesh straight down onto the world ground plane. A stamp holds its world point; only the
 * caller's ground-travel track moves it, which is the CBL replay's own displacement and the seam
 * carry of a wrapped plant. With no asset context, a generic footprint fallback remains for unit
 * tests and diagnostics.
 */
export class InitialContactDecalPreview {
  readonly group = new THREE.Group();
  private readonly decalGroup = new THREE.Group();
  private lastAnalysis: Pick<AnalysisResult, "contacts" | "series"> | null = null;
  private lastContextKey = "";
  private decals: DecalRecord[] = [];

  constructor() {
    this.group.name = "initial-contact-decals";
    this.decalGroup.name = "initial-contact-decal-items";
    this.group.add(this.decalGroup);
    this.group.visible = false;
  }

  /** Show or refresh the decals, then reveal only stamps whose touchdown has been reached. */
  update(
    active: boolean,
    analysis: Pick<AnalysisResult, "contacts" | "series"> | null,
    input: ContactDecalUpdateInput = null,
  ): void {
    if (!active) {
      this.group.visible = false;
      return;
    }
    const options: ContactDecalUpdateOptions = typeof input === "number" || input === null
      ? { modelHeightM: input }
      : input;
    const contextKey = this.contextKey(analysis, options);
    if (analysis !== this.lastAnalysis || contextKey !== this.lastContextKey) {
      this.lastAnalysis = analysis;
      this.lastContextKey = contextKey;
      this.rebuild(analysis, options);
    }
    this.updateStamps(
      options.time,
      options.groundTravelBetween,
      options.worldOffset ?? [0, 0],
    );
  }

  private contextKey(
    analysis: Pick<AnalysisResult, "contacts" | "series"> | null,
    options: ContactDecalUpdateOptions,
  ): string {
    const mapping = options.rigMapping;
    return [
      options.assetRevision ?? -1,
      options.assetRoot?.uuid ?? "no-asset",
      options.clipName ?? "no-clip",
      mapping?.leftFoot.bone ?? "",
      mapping?.rightFoot.bone ?? "",
      mapping?.leftToe.bone ?? "",
      mapping?.rightToe.bone ?? "",
      options.modelHeightM ?? "",
      analysis?.contacts.length ?? 0,
    ].join("|");
  }

  private rebuild(
    analysis: Pick<AnalysisResult, "contacts" | "series"> | null,
    options: ContactDecalUpdateOptions,
  ): void {
    this.disposeDecals();
    const marks = computeInitialContactDecals(analysis);
    if (marks.length === 0) return;
    const fallbackLength = footprintLengthForModel(options.modelHeightM ?? null);
    const projected = this.buildProjectedAssets(marks, options);

    for (const mark of marks) {
      const projectedAsset = projected?.get(mark) ?? null;
      let mesh: THREE.Mesh;
      if (projectedAsset !== null) {
        mesh = projectedAsset.mesh;
      } else {
        const fallback = createFallbackDecal(mark, fallbackLength);
        mesh = fallback.mesh;
        this.registerOwnedResource(fallback.geometry, fallback.material);
      }
      mesh.name = "contact-decal-" + mark.foot + "-" + String(mark.contactIndex);
      mesh.userData = {
        foot: mark.foot,
        contactIndex: mark.contactIndex,
        startTime: mark.startTime,
        endTime: mark.endTime,
        seamEndTime: mark.seamEndTime ?? null,
        cycleDurationS: mark.cycleDurationS ?? 0,
      };
      this.decalGroup.add(mesh);
      this.decals.push({
        mesh,
        foot: mark.foot,
        contactIndex: mark.contactIndex,
        startTime: mark.startTime,
        endTime: mark.endTime,
        seamEndTime: mark.seamEndTime ?? null,
        cycleDurationS: mark.cycleDurationS ?? 0,
        baseX: mesh.position.x,
        baseY: mesh.position.y,
        baseZ: mesh.position.z,
      });
    }
    this.updateStamps(
      options.time,
      options.groundTravelBetween,
      options.worldOffset ?? [0, 0],
    );
  }

  /**
   * Evaluate the authored clip at every touchdown and build one projected decal per mark.
   *
   * This clone is temporary: it exists only while the analysis result is new. Decal textures
   * retain no reference to the skeleton or animation mixer.
   */
  private buildProjectedAssets(
    marks: readonly InitialContactDecal[],
    options: ContactDecalUpdateOptions,
  ): Map<InitialContactDecal, ProjectedDecalAsset> | null {
    const root = options.assetRoot;
    const clips = options.assetClips;
    const mapping = options.rigMapping;
    const clipName = options.clipName;
    if (root === null || root === undefined || clips === undefined || mapping === null || mapping === undefined || clipName === null || clipName === undefined) {
      return null;
    }
    const clip = clips.find((entry) => entry.name === clipName);
    if (clip === undefined) return null;

    let clone: THREE.Object3D | null = null;
    let mixer: THREE.AnimationMixer | null = null;
    try {
      clone = cloneWithSkeleton(root);
      clone.name = "contact-decal-projection-clone";
      const parts = buildFootMeshParts(clone, mapping);
      if (parts.left.length === 0 && parts.right.length === 0) return null;
      mixer = new THREE.AnimationMixer(clone);
      const action = mixer.clipAction(clip);
      action.setLoop(THREE.LoopOnce, 1);
      action.clampWhenFinished = true;
      action.enabled = true;
      action.setEffectiveWeight(1);
      action.play();
      const assets = new Map<InitialContactDecal, ProjectedDecalAsset>();
      for (const mark of marks) {
        mixer.setTime(mark.startTime);
        clone.updateMatrixWorld(true);
        const projection = projectFootParts(parts[mark.foot]);
        if (projection === null) continue;
        const asset = createProjectedDecal(projection, FOOT_COLORS[mark.foot]);
        if (asset === null) continue;
        this.registerOwnedResource(asset.geometry, asset.material, asset.texture);
        assets.set(mark, asset);
      }
      return assets;
    } catch {
      // Geometry projection is diagnostic-only. A malformed rig must not take down the viewport.
      this.disposeOwnedResources();
      return null;
    } finally {
      if (mixer !== null) {
        mixer.stopAllAction();
        if (clone !== null) mixer.uncacheRoot(clone);
      }
      if (clone !== null) disposeCloneSkeletons(clone);
    }
  }

  private readonly ownedGeometries = new Set<THREE.BufferGeometry>();
  private readonly ownedMaterials = new Set<THREE.Material>();
  private readonly ownedTextures = new Set<THREE.Texture>();

  private registerOwnedResource(
    geometry: THREE.BufferGeometry,
    material: THREE.Material,
    texture?: THREE.Texture,
  ): void {
    this.ownedGeometries.add(geometry);
    this.ownedMaterials.add(material);
    if (texture !== undefined) this.ownedTextures.add(texture);
  }

  /**
   * Reveal stamps whose touchdown time has been reached and place each at its world point.
   *
   * The ground-travel callback is the CBL replay's own displacement, so the stamp stays glued to
   * the floor while the character advances. Without it there is no replay track (no authored
   * rows, or a root-motion clip) and the floor is fixed: the stamp must not move. Position is a
   * pure function of playback time, so seeking forward, seeking backward, pausing, and scrubbing
   * all agree. The previous version stamped a decal at the ground offset where it happened to
   * become visible, which made a seek bunch every stamp at the cursor and made a backward scrub
   * reset them to their base position.
   */
  private updateStamps(
    time: number | undefined,
    groundTravelBetween?: (fromTime: number, toTime: number) => [number, number] | null,
    worldOffset: readonly [number, number] = [0, 0],
  ): void {
    const currentTime = time === undefined ? Number.POSITIVE_INFINITY : time;
    let visible = 0;
    for (const decal of this.decals) {
      // A wrapped plant is one footprint. It is visible at its real tail touchdown and again at
      // the clip start while the continuation is still grounded; between those windows the foot
      // is swinging and the stamp stays hidden.
      const wrapped = decal.seamEndTime !== null && decal.cycleDurationS > 0;
      const atTail = currentTime + 1e-6 >= decal.startTime;
      const atHead = wrapped && currentTime <= (decal.seamEndTime ?? 0) + 1e-6;
      const revealed = wrapped ? atTail || atHead : atTail;
      if (!revealed) {
        decal.mesh.visible = false;
        continue;
      }
      // No track means a fixed floor: the analysis pin is a treadmill measurement, not a
      // displacement of this fixed-floor preview, so it must not drag the stamp across the floor.
      let travelX = 0;
      let travelY = 0;
      if (groundTravelBetween !== undefined && Number.isFinite(currentTime)) {
        const travel = groundTravelBetween(decal.startTime, currentTime);
        if (travel !== null) {
          travelX = travel[0];
          travelY = travel[1];
        }
      }
      decal.mesh.position.set(
        decal.baseX + worldOffset[0] + travelX,
        decal.baseY + worldOffset[1] + travelY,
        decal.baseZ,
      );
      decal.mesh.visible = true;
      visible += 1;
    }
    this.group.visible = visible > 0;
  }

  private disposeOwnedResources(): void {
    for (const geometry of this.ownedGeometries) geometry.dispose();
    for (const material of this.ownedMaterials) material.dispose();
    for (const texture of this.ownedTextures) texture.dispose();
    this.ownedGeometries.clear();
    this.ownedMaterials.clear();
    this.ownedTextures.clear();
  }

  private disposeDecals(): void {
    this.decalGroup.clear();
    this.disposeOwnedResources();
    this.decals = [];
    this.group.visible = false;
  }

  /** Release every geometry and material owned by the preview. */
  dispose(): void {
    this.disposeDecals();
    this.group.removeFromParent();
    this.lastAnalysis = null;
    this.lastContextKey = "";
  }
}

/** Dispose clone-only skeleton resources; source geometries and textures stay owned by the asset. */
function disposeCloneSkeletons(root: THREE.Object3D): void {
  const skeletons = new Set<THREE.Skeleton>();
  root.traverse((object) => {
    const mesh = object as THREE.SkinnedMesh;
    if (mesh.isSkinnedMesh === true) skeletons.add(mesh.skeleton);
  });
  for (const skeleton of skeletons) skeleton.dispose();
  root.removeFromParent();
}

/** A flat foot silhouette in the XY plane with the toe along +X, fallback only. */
function createFootprintShape(lengthM: number): THREE.Shape {
  const length = Math.max(0.04, lengthM);
  const width = length * 0.42;
  const shape = new THREE.Shape();
  shape.moveTo(length * 0.5, 0);
  shape.bezierCurveTo(length * 0.5, width * 0.36, length * 0.3, width * 0.5, length * 0.12, width * 0.5);
  shape.bezierCurveTo(-length * 0.1, width * 0.5, -length * 0.28, width * 0.32, -length * 0.4, width * 0.22);
  shape.bezierCurveTo(-length * 0.5, width * 0.14, -length * 0.5, -width * 0.14, -length * 0.4, -width * 0.22);
  shape.bezierCurveTo(-length * 0.28, -width * 0.32, -length * 0.1, -width * 0.5, length * 0.12, -width * 0.5);
  shape.bezierCurveTo(length * 0.3, -width * 0.5, length * 0.5, -width * 0.36, length * 0.5, 0);
  return shape;
}