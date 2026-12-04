import { expect, it } from "vitest";
import { disposeObject3D } from "../core/assets/dispose";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import { analyzeDemo, describeDemo, loadDemoBundle } from "./demo-fixture";

describeDemo("Jog_Right support rows", () => {
  it("generates both limb rows with a finite signed curve", async () => {
    const asset = await loadDemoBundle();
    try {
      const clip = "Jog_Right_Loop";
      const role = inferClipRole(clip);
      const analysis = await analyzeDemo(asset, clip);
      const generated = buildAutoParameters({
        analysis,
        role,
        mass: 80,
        fallback: createBinding(role),
      });
      expect(generated.contacts).toHaveLength(2);
      for (const contact of generated.contacts) {
        expect(contact.shape.length).toBeGreaterThanOrEqual(1);
        expect(contact.shape.at(-1) ?? 0).toBeGreaterThan(0);
        expect(contact.friction).toBeGreaterThan(0);
        expect(Math.hypot(contact.impulse[0], contact.impulse[1])).toBeGreaterThan(0);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
