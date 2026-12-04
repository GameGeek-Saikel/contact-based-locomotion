import { describe, expect, it } from "vitest";
import { resolvePreviewMotion } from "../core/simulation/previewMotion";

describe("CBL preview motion source", () => {
  it("drives the character from the replay", () => {
    const motion = resolvePreviewMotion({ driveOffset: [1.2, -0.3] });
    expect(motion.worldOffset).toEqual([1.2, -0.3]);
    expect(motion.source).toBe("drive");
  });

  it("keeps the holder at the origin when no replay exists", () => {
    const motion = resolvePreviewMotion({ driveOffset: null });
    expect(motion.worldOffset).toEqual([0, 0]);
    expect(motion.source).toBe("none");
  });
});
