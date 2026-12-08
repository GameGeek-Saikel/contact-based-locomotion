// Merged Studio tests: plant-fit-set, plant-fit-single.

import { describe, expect, it } from "vitest";
import { createDefaultProfile } from "../core/profile/defaults";
import { deriveProfile } from "../core/profile/derive";
import { createDefaultTuningSettings } from "../types/settings";
import { shapeCumulative, shapeNetShare, shapePeakFactor, shapeTickShare, validateShape } from "../core/profile/shape";

// ---- plant-fit-set ----
{
const tuning = createDefaultTuningSettings();

describe("cycle balance", () => {
  it("reports the net impulse of the default walk loop", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk");
    const derived = deriveProfile({ profile, tuning, gravityMps2: 9.81 })[walk.id];
    expect(derived?.cycleNetImpulseNs).toBeCloseTo(314, 6);
    expect(derived?.totalImpulseNs).toBeCloseTo(314, 6);
  });

  it("balances a shape that gives most of its lobe back", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk");
    for (const contact of walk.contacts) {
      contact.shape = [-1, -0.4, 0.3, 0.05];
    }
    const derived = deriveProfile({ profile, tuning, gravityMps2: 9.81 })[walk.id];
    expect(derived?.cycleNetImpulseNs ?? 1).toBeLessThan(13);
    expect(derived?.contacts[0]?.netImpulseNs ?? 1).toBeLessThan(7);
    expect(derived?.contacts[0]?.reverseImpulseNs ?? 0).toBeGreaterThan(140);
    expect(derived?.contacts[0]?.peakForceN ?? 0).toBeGreaterThan(0);
  });

  it("reports the operating speed only when one is supplied", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk");
    const without = deriveProfile({ profile, tuning, gravityMps2: 9.81 })[walk.id];
    const withSpeed = deriveProfile({
      profile,
      tuning,
      gravityMps2: 9.81,
      operatingSpeeds: { [walk.id]: 1.5 },
    })[walk.id];
    expect(without?.operatingSpeedMps).toBeNull();
    expect(withSpeed?.operatingSpeedMps).toBeCloseTo(1.5, 6);
    expect(withSpeed?.phaseRateHz).toBeCloseTo(1.5 / 1.4, 6);
  });
});
}

// ---- plant-fit-single ----
{
describe("signed delivery shape", () => {
  it("runs from zero through a reverse lobe to its net share", () => {
    const shape = [-0.5, -0.25, 0.05, 0.5];
    expect(shapeCumulative(shape, 0)).toBeCloseTo(0, 10);
    expect(shapeCumulative(shape, 0.25)).toBeCloseTo(-0.5, 10);
    expect(shapeCumulative(shape, 0.5)).toBeCloseTo(-0.25, 10);
    expect(shapeCumulative(shape, 0.75)).toBeCloseTo(0.05, 10);
    expect(shapeCumulative(shape, 1)).toBeCloseTo(0.5, 10);
    expect(shapeTickShare(shape, 0, 1)).toBeCloseTo(0.5, 10);
    expect(shapePeakFactor(shape)).toBeCloseTo(1.8, 10);
  });

  it("keeps the constant delivery at a net of one", () => {
    const shape = [1];
    expect(shapeCumulative(shape, 0)).toBeCloseTo(0, 10);
    expect(shapeCumulative(shape, 0.5)).toBeCloseTo(0.5, 10);
    expect(shapeCumulative(shape, 1)).toBeCloseTo(1, 10);
    expect(shapeNetShare(shape)).toBeCloseTo(1, 10);
    expect(shapePeakFactor(shape)).toBeCloseTo(1, 10);
  });

  it("normalizes relative samples so the positive increments sum to one", () => {
    const shape = [-0.5, 0.5, 1];
    expect(shapeCumulative(shape, 1 / 3)).toBeCloseTo(-1 / 3, 10);
    expect(shapeNetShare(shape)).toBeCloseTo(2 / 3, 10);
  });

  it("validates the sample count, range, and end point", () => {
    expect(validateShape([1])).toBeNull();
    expect(validateShape([-0.2, 0.4, 1])).toBeNull();
    // A flat tail and a negative tail are both legal signed curves now.
    expect(validateShape([0.5, 0.5])).toBeNull();
    expect(validateShape([1, 0.5])).toBeNull();
    expect(validateShape([0.5, 0])).not.toBeNull();
    expect(validateShape([1.2])).not.toBeNull();
    expect(validateShape([0.2])).toBeNull();
    expect(validateShape([0.2], true)).toBeNull();
    expect(validateShape([-0.2, 0.4, 1], true)).not.toBeNull();
  });
});
}
