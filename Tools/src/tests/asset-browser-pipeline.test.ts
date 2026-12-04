import { describe, expect, it } from "vitest";
import { DEMO_CLIPS, DEMO_ROLE_CLIPS } from "../core/assets/demoClips";
import { findClipForRole, inferClipRole, pickDefaultClip } from "../core/animation/clipSelection";
import { roleForClipName } from "../core/profile/animationForClip";
import type { ClipInfo } from "../types/asset";

const CLIPS: ClipInfo[] = DEMO_CLIPS.map((clip) => ({ name: clip.name, duration: 1, trackCount: 1 }));

/** The browser pipeline itself is covered by Playwright; this keeps the selection rules fast. */
describe("demo clip selection", () => {
  it("opens on the demo walk clip", () => {
    const chosen = pickDefaultClip(CLIPS);
    expect(chosen?.name).toBe("Walk_Fwd_Loop");
    expect(inferClipRole(chosen?.name ?? "")).toBe("walk");
  });

  it("can bind every profile state without leaving the demo set", () => {
    for (const [role, name] of Object.entries(DEMO_ROLE_CLIPS)) {
      const clip = CLIPS.find((entry) => entry.name === name);
      expect(clip, role).toBeDefined();
      expect(roleForClipName(name as string)).toBe(role);
    }
    expect(findClipForRole(CLIPS, "walk")?.name).toBe("Walk_Fwd_Loop");
  });
});
