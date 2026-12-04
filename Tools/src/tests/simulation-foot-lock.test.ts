import { expect, it } from "vitest";
import { disposeObject3D } from "../core/assets/dispose";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import { buildPreviewDriveTrack } from "../core/simulation/drivePreview";
import { analyzeDemo, describeDemo, loadDemoBundle } from "./demo-fixture";

describeDemo("generated rows keep the preview finite", () => {
  it("builds signed rows and a track for the backward and lateral loops", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clip of ["Walk_Bwd_Loop", "Jog_Left_Loop"] as const) {
        const role = inferClipRole(clip);
        const analysis = await analyzeDemo(asset, clip);
        const generated = buildAutoParameters({
          analysis,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        expect(generated.contacts.length, clip).toBeGreaterThan(0);
        for (const contact of generated.contacts) {
          expect(contact.shape.length, clip).toBeGreaterThanOrEqual(1);
          expect(contact.shape.at(-1) ?? 0, clip).toBeGreaterThan(0);
        }
        const track = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "a",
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
        expect(track, clip).not.toBeNull();
        if (track === null) continue;
        expect(Number.isFinite(track.finalVelocity[0]), clip).toBe(true);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
