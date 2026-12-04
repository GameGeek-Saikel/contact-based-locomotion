import { expect, it } from "vitest";
import { disposeObject3D } from "../core/assets/dispose";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import { buildPreviewDriveTrack, buildReferenceBodyTrack } from "../core/simulation/drivePreview";
import { analyzeDemo, describeDemo, loadDemoBundle } from "./demo-fixture";

describeDemo("loop preview offset smoke", () => {
  it("builds a reference and a track for the backward and lateral loops", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clip of ["Walk_Bwd_Loop", "Jog_Left_Loop", "Jog_Right_Loop"] as const) {
        const role = inferClipRole(clip);
        const analysis = await analyzeDemo(asset, clip);
        const generated = buildAutoParameters({
          analysis,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        const reference = buildReferenceBodyTrack(analysis);
        const track = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "animation",
            animId: clip,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: true,
        });
        expect(reference, clip).not.toBeNull();
        expect(track, clip).not.toBeNull();
        if (track === null) continue;
        expect(track.durationS, clip).toBeGreaterThan(0);
        expect(Number.isFinite(track.cycleDisplacement[0]), clip).toBe(true);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
