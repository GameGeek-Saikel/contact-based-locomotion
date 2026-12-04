import * as THREE from "three";
import type { Foot } from "../../types/common";
import type { RigMapping } from "../../types/rig";

/** A projected foot silhouette in world XY, packed as six floats per triangle. */
export interface ProjectedFootprint {
  /** Flattened triangle vertices: [ax, ay, bx, by, cx, cy, ...], world meters. */
  triangles: Float32Array;
  minX: number;
  minY: number;
  maxX: number;
  maxY: number;
  triangleCount: number;
}

/** Selected geometry of one skinned mesh that belongs to one foot. */
export interface FootMeshPart {
  mesh: THREE.SkinnedMesh;
  /** Unique vertex indices referenced by the selected triangles. */
  vertices: Uint32Array;
  /** Flattened triangle vertex indices, three per triangle. */
  triangles: Uint32Array;
}

/** Foot geometry split into mesh parts so each skeleton can be queried independently. */
export interface FootMeshParts {
  left: FootMeshPart[];
  right: FootMeshPart[];
}

interface FootBoneTargets {
  foot: THREE.Object3D | null;
  toe: THREE.Object3D | null;
}

function resolveByName(root: THREE.Object3D, name: string | null): THREE.Object3D | null {
  if (name === null || name.length === 0) return null;
  return root.getObjectByName(name) ?? null;
}

function boneIndices(skeleton: THREE.Skeleton, targets: readonly THREE.Object3D[]): Set<number> {
  const result = new Set<number>();
  for (let index = 0; index < skeleton.bones.length; index += 1) {
    const bone = skeleton.bones[index];
    if (bone !== undefined && targets.includes(bone)) result.add(index);
  }
  return result;
}

function vertexHasBoneInfluence(
  skinIndex: THREE.BufferAttribute | THREE.InterleavedBufferAttribute,
  skinWeight: THREE.BufferAttribute | THREE.InterleavedBufferAttribute,
  vertex: number,
  indices: ReadonlySet<number>,
): boolean {
  const components = [skinIndex.getX(vertex), skinIndex.getY(vertex), skinIndex.getZ(vertex), skinIndex.getW(vertex)];
  const weights = [skinWeight.getX(vertex), skinWeight.getY(vertex), skinWeight.getZ(vertex), skinWeight.getW(vertex)];
  for (let slot = 0; slot < 4; slot += 1) {
    if ((weights[slot] ?? 0) <= 1e-4) continue;
    if (indices.has(components[slot] ?? -1)) return true;
  }
  return false;
}

/** Triangle indices whose vertices include at least one foot/toe-influenced vertex. */
function selectFootTriangles(mesh: THREE.SkinnedMesh, targets: readonly THREE.Object3D[]): FootMeshPart | null {
  const skeleton = mesh.skeleton;
  if (skeleton === undefined) return null;
  const indices = boneIndices(skeleton, targets);
  if (indices.size === 0) return null;
  const geometry = mesh.geometry;
  const position = geometry.getAttribute("position");
  const skinIndex = geometry.getAttribute("skinIndex");
  const skinWeight = geometry.getAttribute("skinWeight");
  if (position === undefined || skinIndex === undefined || skinWeight === undefined) return null;

  const selected = new Uint8Array(position.count);
  let selectedCount = 0;
  for (let vertex = 0; vertex < position.count; vertex += 1) {
    if (!vertexHasBoneInfluence(skinIndex, skinWeight, vertex, indices)) continue;
    selected[vertex] = 1;
    selectedCount += 1;
  }
  if (selectedCount === 0) return null;

  const index = geometry.getIndex();
  const triangleCount = Math.floor((index === null ? position.count : index.count) / 3);
  const triangles: number[] = [];
  for (let triangle = 0; triangle < triangleCount; triangle += 1) {
    const base = triangle * 3;
    const a = index === null ? base : index.getX(base);
    const b = index === null ? base + 1 : index.getX(base + 1);
    const c = index === null ? base + 2 : index.getX(base + 2);
    if (selected[a] !== 1 && selected[b] !== 1 && selected[c] !== 1) continue;
    triangles.push(a, b, c);
  }
  if (triangles.length === 0) return null;

  const unique = Array.from(new Set(triangles)).sort((a, b) => a - b);
  return {
    mesh,
    vertices: Uint32Array.from(unique),
    triangles: Uint32Array.from(triangles),
  };
}

/**
 * Select the visible foot mesh portions once, before posing the animation.
 *
 * A vertex belongs to the foot when any of its skin weights targets the mapped foot or toe bone.
 * A triangle is kept when at least one of its corners is selected, which preserves the boundary
 * between the foot and the lower leg. The selection is independent of pose; projection happens
 * at each contact instant.
 */
export function buildFootMeshParts(root: THREE.Object3D, mapping: RigMapping): FootMeshParts {
  const bones: Record<Foot, FootBoneTargets> = {
    left: {
      foot: resolveByName(root, mapping.leftFoot.bone),
      toe: resolveByName(root, mapping.leftToe.bone),
    },
    right: {
      foot: resolveByName(root, mapping.rightFoot.bone),
      toe: resolveByName(root, mapping.rightToe.bone),
    },
  };
  const parts: FootMeshParts = { left: [], right: [] };
  root.traverse((object) => {
    const mesh = object as THREE.SkinnedMesh;
    if (mesh.isSkinnedMesh !== true) return;
    for (const foot of ["left", "right"] as const) {
      const targets = [bones[foot].foot, bones[foot].toe]
        .filter((target): target is THREE.Object3D => target !== null);
      if (targets.length === 0) continue;
      const part = selectFootTriangles(mesh, targets);
      if (part !== null) parts[foot].push(part);
    }
  });
  return parts;
}

function emptyProjection(): ProjectedFootprint {
  return {
    triangles: new Float32Array(0),
    minX: Number.POSITIVE_INFINITY,
    minY: Number.POSITIVE_INFINITY,
    maxX: Number.NEGATIVE_INFINITY,
    maxY: Number.NEGATIVE_INFINITY,
    triangleCount: 0,
  };
}

/** Project one index subset of a meshes's triangles straight down onto the world XY plane. */
export function projectMeshTriangles(
  mesh: THREE.Mesh,
  vertices: ArrayLike<number>,
  triangles: ArrayLike<number>,
  into: ProjectedFootprint = emptyProjection(),
): ProjectedFootprint {
  const geometry = mesh.geometry;
  const position = geometry.getAttribute("position");
  if (position === undefined || vertices.length === 0 || triangles.length < 3) return into;
  const skinned = (mesh as THREE.SkinnedMesh).isSkinnedMesh === true ? (mesh as THREE.SkinnedMesh) : null;
  const temp = new THREE.Vector3();
  const projected = new Map<number, [number, number]>();
  for (let index = 0; index < vertices.length; index += 1) {
    const vertex = vertices[index] ?? 0;
    temp.set(position.getX(vertex), position.getY(vertex), position.getZ(vertex));
    if (skinned !== null) skinned.applyBoneTransform(vertex, temp);
    temp.applyMatrix4(mesh.matrixWorld);
    if (!Number.isFinite(temp.x) || !Number.isFinite(temp.y)) continue;
    projected.set(vertex, [temp.x, temp.y]);
    into.minX = Math.min(into.minX, temp.x);
    into.minY = Math.min(into.minY, temp.y);
    into.maxX = Math.max(into.maxX, temp.x);
    into.maxY = Math.max(into.maxY, temp.y);
  }

  const output: number[] = [];
  for (let triangle = 0; triangle + 2 < triangles.length; triangle += 3) {
    const a = projected.get(triangles[triangle] ?? 0);
    const b = projected.get(triangles[triangle + 1] ?? 0);
    const c = projected.get(triangles[triangle + 2] ?? 0);
    if (a === undefined || b === undefined || c === undefined) continue;
    const area = Math.abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));
    if (area <= 1e-12) continue;
    output.push(a[0], a[1], b[0], b[1], c[0], c[1]);
    into.triangleCount += 1;
  }
  if (output.length > 0) {
    const merged = new Float32Array(into.triangles.length + output.length);
    merged.set(into.triangles, 0);
    merged.set(output, into.triangles.length);
    into.triangles = merged;
  }
  return into;
}

/** Project every selected foot mesh part into one world-space triangle soup. */
export function projectFootParts(parts: readonly FootMeshPart[]): ProjectedFootprint | null {
  if (parts.length === 0) return null;
  const result = emptyProjection();
  for (const part of parts) projectMeshTriangles(part.mesh, part.vertices, part.triangles, result);
  if (result.triangleCount === 0) return null;
  return result;
}
