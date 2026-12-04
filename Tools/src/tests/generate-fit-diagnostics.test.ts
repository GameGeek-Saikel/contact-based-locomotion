import { expect, test } from "vitest";
import { DEMO_CLIPS } from "../core/assets/demoClips";
import { disposeObject3D } from "../core/assets/dispose";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { inferClipRole } from "../core/animation/clipSelection";
import { createBinding } from "../core/profile/defaults";
import { validateShape } from "../core/profile/shape";
import {
  buildPreviewDriveTrack,
  buildReferenceBodyTrack,
  measurePreviewSoleSlip,
  type PreviewDriveTrack,
} from "../core/simulation/drivePreview";
import { analyzeDemo, describeDemo, loadDemoBundle } from "./demo-fixture";

/** Per-clip maximum keyframe slip; the regression gate. */
const MAX_BASELINE_MM: Readonly<Record<string, number>> = {
  Walk_Fwd_Loop: 35.22,
  Walk_Fwd_L_Loop: 35.22,
  Walk_Fwd_R_Loop: 35.21,
  Walk_L_Loop: 13.30,
  Walk_R_Loop: 12.88,
  Walk_Bwd_Loop: 20.87,
  Walk_Bwd_L_Loop: 20.87,
  Walk_Bwd_R_Loop: 20.86,
  Jog_Fwd_Loop: 2.98,
  Jog_Fwd_L_Loop: 10.91,
  Jog_Fwd_R_Loop: 14.34,
  Jog_Left_Loop: 27.09,
  Jog_Right_Loop: 49.98,
  Jog_Bwd_Loop: 2.72,
  Jog_Bwd_L_Loop: 34.18,
  Jog_Bwd_R_Loop: 55.18,
  Jog_Fwd_LeanL_Loop: 3.94,
  Jog_Fwd_LeanR_Loop: 3.88,
};

/** Accumulated sole slip the viewport labels, mm; the regression gate. */
const PREVIEW_BASELINE_MM: Readonly<Record<string, number>> = {
  Walk_Fwd_Loop: 76.6,
  Walk_Fwd_L_Loop: 76.6,
  Walk_Fwd_R_Loop: 76.6,
  Walk_L_Loop: 38.2,
  Walk_R_Loop: 38.0,
  Walk_Bwd_Loop: 40.5,
  Walk_Bwd_L_Loop: 40.6,
  Walk_Bwd_R_Loop: 40.6,
  Jog_Fwd_Loop: 7.6,
  Jog_Fwd_L_Loop: 16.1,
  Jog_Fwd_R_Loop: 12.1,
  Jog_Left_Loop: 28.8,
  Jog_Right_Loop: 81.3,
  Jog_Bwd_Loop: 7.3,
  Jog_Bwd_L_Loop: 42.6,
  Jog_Bwd_R_Loop: 123.9,
  Jog_Fwd_LeanL_Loop: 10.9,
  Jog_Fwd_LeanR_Loop: 11.0,
};

describeDemo("fit diagnostics", () => {
  test("matches the viewport replay and keeps every shape valid", async () => {
    const bundle = await loadDemoBundle();
    const lines: string[] = [];
    try {
      for (const clip of DEMO_CLIPS) {
        if (!clip.loop || clip.gait === "idle" || clip.gait === "turn") continue;
        const analysis = await analyzeDemo(bundle, clip.name);
        const role = inferClipRole(clip.name);
        const generated = buildAutoParameters({ analysis, role, mass: 80, fallback: createBinding(role) });
        const fit = generated.fit;
        expect(fit, clip.name).not.toBeNull();
        if (fit === null) continue;
        const maxBaseline = MAX_BASELINE_MM[clip.name];
        const previewBaseline = PREVIEW_BASELINE_MM[clip.name];
        expect(maxBaseline, clip.name).toBeDefined();
        expect(previewBaseline, clip.name).toBeDefined();

        const shapeError = generated.contacts
          .map((contact, index) => validateShape(contact.shape) === null ? null : index + ":" + validateShape(contact.shape))
          .filter((entry) => entry !== null)
          .join(",");
        expect(shapeError, clip.name).toBe("");

        const preview = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "diagnostic",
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

        const reference = buildReferenceBodyTrack(analysis);
        const referenceTrack: PreviewDriveTrack | null = reference === null ? null : {
          times: reference.times,
          velocity: reference.velocity,
          displacement: reference.displacement,
          sampleCount: reference.sampleCount,
          durationS: reference.durationS,
          tickRateHz: analysis.series.sampleRate,
          loop: reference.loop,
          cycleDisplacement: reference.cycleDisplacement,
          initialVelocity: [reference.velocity[0] ?? 0, reference.velocity[1] ?? 0],
          finalVelocity: [
            reference.velocity[(reference.sampleCount - 1) * 2] ?? 0,
            reference.velocity[(reference.sampleCount - 1) * 2 + 1] ?? 0,
          ],
          maxSoleDriftM: 0,
          maxSpeedDeviationMps: 0,
        };
        const sourceSlip = referenceTrack === null ? Number.NaN : measurePreviewSoleSlip(analysis, referenceTrack);

        let netX = 0;
        let netY = 0;
        for (const contact of generated.contacts) {
          const share = contact.shape.at(-1) ?? 0;
          netX += contact.impulse[0] * share;
          netY += contact.impulse[1] * share;
        }

        const line = clip.name + " mode=" + fit.mode +
          " fit=" + (fit.maxSlipM * 1000).toFixed(2) + "mm" +
          " preview=" + (previewSlip * 1000).toFixed(1) + "mm" +
          " source=" + (fit.sourceMaxSlipM * 1000).toFixed(2) + "mm" +
          " srcVisible=" + (sourceSlip * 1000).toFixed(1) + "mm" +
          " limbs=" + fit.contacts.map((contact) => (contact.meanSlipM * 1000).toFixed(2)).join("/") +
          " net=" + netX.toFixed(2) + "/" + netY.toFixed(2) +
          " shape=" + (shapeError.length === 0 ? "ok" : shapeError);
        lines.push(line);
        console.log(line);

        // The report must describe the same replay the viewport shows.
        expect(Math.abs(previewSlip - fit.visibleSlipM), clip.name).toBeLessThan(1e-4);
        expect(fit.maxSlipM * 1000, clip.name).toBeLessThanOrEqual((maxBaseline ?? 0) + 0.5);
        expect(previewSlip * 1000, clip.name).toBeLessThanOrEqual((previewBaseline ?? 0) + 1);
      }
    } finally {
      disposeObject3D(bundle.root);
    }
    console.log(lines.join("\n"));
  }, 600_000);
});
