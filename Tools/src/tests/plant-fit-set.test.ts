import { describe, expect, it } from "vitest";
import { createDefaultProfile } from "../core/profile/defaults";
import { deriveProfile } from "../core/profile/derive";
import { createDefaultTuningSettings } from "../types/settings";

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
