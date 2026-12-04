import { describe, expect, it } from "vitest";
import { buildSessionDocument, parseSessionDocument, profileFileName } from "../core/session/service";
import { SESSION_SCHEMA, type SessionSnapshot } from "../types/session";
import { createDefaultProfile } from "../core/profile/defaults";
import {
  createDefaultAnalysisSettings,
  createDefaultDesignReferences,
  createDefaultPlaybackSettings,
  createDefaultPreviewSettings,
  createDefaultTuningSettings,
} from "../types/settings";

function snapshot(): SessionSnapshot {
  return {
    appVersion: "1.0.0",
    savedAt: "2026-01-01T00:00:00.000Z",
    asset: {
      name: "walk.glb",
      format: "glb",
      fingerprint: "sha256:0123456789abcdef",
      fileSize: 1024,
      upAxis: "Y",
      unitScale: 1,
      boneCount: 24,
      clipCount: 3,
    },
    clip: { name: "Walk_Loop", duration: 1.2, role: "walk" },
    rig: {
      mapping: {
        root: "root",
        hips: "pelvis",
        leftFoot: "foot_l",
        rightFoot: "foot_r",
        leftToe: "ball_l",
        rightToe: "ball_r",
      },
      sole: {
        left: { method: "skinned-vertices", offsetM: 0, pointCount: 6, note: "ok" },
        right: { method: "skinned-vertices", offsetM: 0, pointCount: 6, note: "ok" },
      },
    },
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    preview: createDefaultPreviewSettings(),
    playback: createDefaultPlaybackSettings(),
    design: createDefaultDesignReferences(),
    profile: createDefaultProfile(),
    clipLoopOverrides: { Walk_Loop: "loop" },
    analysisSummary: {
      algorithmVersion: "cbl-analyzer/1.0.0",
      settingsHash: "abc",
      confidence: "high",
      warnings: [],
      metrics: { "root.medianSpeed": 1.5, "foot.maxLift": null },
    },
    units: { length: "m", time: "s", mass: "kg", force: "N", impulse: "N*s" },
  };
}

describe("profile file names", () => {
  it("uses the project name and strips characters a file name cannot contain", () => {
    expect(profileFileName("Demo")).toBe("Demo.toml");
    expect(profileFileName("  ")).toBe("locomotion-profile.toml");
    expect(profileFileName("a/b:c")).toBe("a-b-c.toml");
  });
});

describe("session document", () => {
  it("wraps a snapshot with the versioned schema tag", () => {
    const document = buildSessionDocument(snapshot());
    expect(document.schema).toBe(SESSION_SCHEMA);
    expect(document.schema).toBe("locomotion-studio/2.0");
  });

  it("round-trips a valid document", () => {
    const document = buildSessionDocument(snapshot());
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(true);
    expect(parsed.snapshot?.profile.animations.length).toBe(3);
    expect(parsed.snapshot?.profile.animations[1]?.defaults?.contacts.length).toBe(2);
    expect(parsed.snapshot?.rig.mapping.root).toBe("root");
    expect(parsed.snapshot?.units.impulse).toBe("N*s");
    expect(parsed.snapshot?.clipLoopOverrides).toEqual({ Walk_Loop: "loop" });
  });

  it("rejects malformed JSON", () => {
    const parsed = parseSessionDocument("{ not json");
    expect(parsed.ok).toBe(false);
    expect(parsed.errors.length).toBeGreaterThan(0);
  });

  it("rejects an unknown version with a user-facing message", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    document["schema"] = "locomotion-studio/9.9";
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
    expect(parsed.errors[0]).toContain("version is not supported");
  });

  it("rejects the legacy per-state schema tag", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    document["schema"] = "locomotion-studio/1.2";
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
    expect(parsed.errors[0]).toContain("version is not supported");
  });

  it("rejects a document with an invalid profile shape", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    document["profile"] = { format: "not-a-profile", character: {}, states: [] };
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
  });

  it("rejects a document without units", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    delete document["units"];
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
  });
});
