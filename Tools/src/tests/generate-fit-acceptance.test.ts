import { expect, test } from "vitest";
import { disposeObject3D } from "../core/assets/dispose";
import { DEMO_CLIPS } from "../core/assets/demoClips";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { shapeHasReverseLobe, validateShape } from "../core/profile/shape";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import { buildPreviewDriveTrack, measurePreviewSoleSlip } from "../core/simulation/drivePreview";
import { analyzeDemo, describeDemo, loadDemoBundle } from "./demo-fixture";

const LOOPS = DEMO_CLIPS.filter(
  (clip) => clip.loop && clip.gait !== "idle" && clip.gait !== "turn",
);

describeDemo("fit acceptance", () => {
  test("reaches 0.005 m unless the source animation itself exceeds it", async () => {
    const bundle = await loadDemoBundle();
    const lines: string[] = [];
    try {
      for (const clip of LOOPS) {
        const analysis = await analyzeDemo(bundle, clip.name);
        const role = inferClipRole(clip.name);
        const generated = buildAutoParameters({
          analysis,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        if (generated.contacts.length === 0) continue;
        for (const contact of generated.contacts) {
          expect(validateShape(contact.shape), clip.name + " " + contact.part).toBeNull();
          if (shapeHasReverseLobe(contact.shape)) {
            expect(contact.onset, clip.name + " brake onset").toBe(0);
          }
        }
        expect(generated.fit, clip.name).not.toBeNull();
        if (generated.fit === null) continue;
        const fit = generated.fit;
        const preview = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "acceptance",
            animId: clip.name,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: true,
        });
        expect(preview, clip.name).not.toBeNull();
        const previewSlip = preview === null ? Number.NaN : measurePreviewSoleSlip(analysis, preview);
        // The fit report is the acceptance number, so it must describe the viewport replay.
        expect(Math.abs(previewSlip - fit.visibleSlipM), clip.name).toBeLessThan(1e-4);
        const pass = fit.maxSlipM <= 0.005 || fit.sourceMaxSlipM > 0.005;
        lines.push(
          clip.name + " mode=" + fit.mode +
          " fit=" + (fit.maxSlipM * 1000).toFixed(2) + "mm" +
          " preview=" + (previewSlip * 1000).toFixed(1) + "mm" +
          " source=" + (fit.sourceMaxSlipM * 1000).toFixed(2) + "mm" +
          " onsets=" + generated.contacts.map((contact) => contact.part + ":" + contact.onset.toFixed(3)).join(",") +
          (pass ? " pass" : " FAIL"),
        );
        expect(pass, lines[lines.length - 1]).toBe(true);
      }
    } finally {
      disposeObject3D(bundle.root);
    }
    console.log(lines.join("\n"));
  }, 600_000);
});
