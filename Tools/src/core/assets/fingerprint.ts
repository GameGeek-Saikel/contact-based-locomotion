import type { ClipInfo } from "../../types/asset";

/** Files that belong to one import; only their names and sizes reach the fingerprint. */
export interface FingerprintDependency {
  name: string;
  size: number;
}

/** Everything the asset fingerprint is derived from. */
export interface FingerprintInput {
  /** Raw bytes of the primary file. */
  primaryBytes: ArrayBuffer;
  /** Resolved dependency files, in any order. */
  dependencies: readonly FingerprintDependency[];
  /** Bone names in traversal order. */
  boneNames: readonly string[];
  /** Clip summary; durations are rounded to milliseconds. */
  clips: readonly ClipInfo[];
}

/** Minimal SHA-256 surface so Node and browser code share one path. */
interface DigestSurface {
  digest: (algorithm: string, data: BufferSource) => Promise<ArrayBuffer>;
}

function getDigestSurface(): DigestSurface | null {
  const globalCrypto = globalThis.crypto as Crypto | undefined;
  if (globalCrypto === undefined) return null;
  const subtle = globalCrypto.subtle;
  if (subtle === undefined) return null;
  return subtle as unknown as DigestSurface;
}

function toHex(bytes: ArrayBuffer): string {
  const view = new Uint8Array(bytes);
  let text = "";
  for (const byte of view) text += byte.toString(16).padStart(2, "0");
  return text;
}

function hex8(value: number): string {
  return (value >>> 0).toString(16).padStart(8, "0");
}

/**
 * Deterministic 128-bit content hash used when crypto.subtle is unavailable, for example
 * on a local-file page without a secure-context digest. Four FNV-1a lanes make collisions unlikely and
 * keep the output identical across sessions and machines.
 */
export function fallbackBytesHash(bytes: Uint8Array): string {
  let lane0 = (0x811c9dc5 ^ bytes.length) >>> 0;
  let lane1 = (0x01000193 ^ bytes.length) >>> 0;
  let lane2 = (0x9e3779b9 ^ bytes.length) >>> 0;
  let lane3 = (0x85ebca6b ^ bytes.length) >>> 0;
  for (let index = 0; index < bytes.length; index += 1) {
    const byte = bytes[index];
    lane0 = Math.imul(lane0 ^ byte, 0x01000193) >>> 0;
    lane1 = Math.imul(lane1 ^ byte, 0x85ebca6b) >>> 0;
    lane2 = Math.imul(lane2 ^ byte, 0xc2b2ae35) >>> 0;
    lane3 = Math.imul(lane3 ^ byte, 0x27d4eb2f) >>> 0;
  }
  const mixed = (value: number): number => {
    let result = value >>> 0;
    result ^= result >>> 16;
    result = Math.imul(result, 0x85ebca6b) >>> 0;
    result ^= result >>> 13;
    result = Math.imul(result, 0xc2b2ae35) >>> 0;
    result ^= result >>> 16;
    return result >>> 0;
  };
  return hex8(mixed(lane0)) + hex8(mixed(lane1)) + hex8(mixed(lane2)) + hex8(mixed(lane3));
}

/** Stable synchronous hash of a text, always with the `hash:` prefix. */
export function stableHash(value: string): string {
  return "hash:" + fallbackBytesHash(new TextEncoder().encode(value));
}

/** Hash raw file bytes with SHA-256 when available, otherwise with the stable fallback. */
export async function hashBytes(bytes: ArrayBuffer): Promise<string> {
  const digest = getDigestSurface();
  if (digest !== null) {
    try {
      return "sha256:" + toHex(await digest.digest("SHA-256", bytes));
    } catch {
      // Local-file pages can expose crypto without a usable subtle implementation.
    }
  }
  return "hash:" + fallbackBytesHash(new Uint8Array(bytes));
}

/**
 * Compute the asset fingerprint: primary content hash plus dependency names and sizes plus
 * the skeleton and clip summary. The result is stable for identical imports and changes
 * when the geometry, the skeleton, the clips, or a dependency changes.
 */
export async function computeAssetFingerprint(input: FingerprintInput): Promise<string> {
  const contentHash = await hashBytes(input.primaryBytes);
  const dependencies = [...input.dependencies]
    .map((dependency) => ({ name: dependency.name.toLowerCase(), size: dependency.size }))
    .sort((left, right) => left.name.localeCompare(right.name));
  const clips = input.clips.map((clip) => ({
    name: clip.name,
    durationMs: Math.round(clip.duration * 1000),
    trackCount: clip.trackCount,
  }));
  const descriptor = JSON.stringify({
    contentHash,
    dependencies,
    bones: input.boneNames,
    clips,
  });
  const digest = getDigestSurface();
  if (digest !== null) {
    try {
      const hash = await digest.digest("SHA-256", new TextEncoder().encode(descriptor));
      return "sha256:" + toHex(hash);
    } catch {
      // Fall through to the stable hash.
    }
  }
  return stableHash(descriptor);
}