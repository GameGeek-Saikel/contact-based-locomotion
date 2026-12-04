import { describe, expect, it } from "vitest";
import { createDefaultProfile } from "../core/profile/defaults";
import { createDefaultTuningSettings } from "../types/settings";
import { deriveProfile, requiredFriction, turnRadiusM } from "../core/profile/derive";

const tuning = createDefaultTuningSettings();

describe("profile derivation", () => {
  it("derives per-animation values from the supplied operating speed", () => {
    const profile = createDefaultProfile();
    const derived = deriveProfile({
      profile,
      tuning,
      gravityMps2: 9.81,
      operatingSpeeds: { [profile.animations[1]?.id ?? ""]: 1.4956 },
    });
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    expect(walk).toBeDefined();
    const walkDerived = derived[walk?.id ?? ""];
    expect(walkDerived).toBeDefined();
    expect(walkDerived?.operatingSpeedMps).toBeCloseTo(1.4956, 6);
    expect(walkDerived?.speedCapMps).toBeCloseTo(1.4 * 1.35, 6);
    expect(walkDerived?.phaseRateHz).toBeCloseTo(1.4956 / 1.4, 6);
    expect(walkDerived?.peakForceN).not.toBeNull();
    expect(walkDerived?.peakForceN ?? 0).toBeGreaterThan(0);
    expect(walkDerived?.coneUsePeak ?? 0).toBeLessThan(1);
    expect(walkDerived?.cycleNetImpulseNs).toBeCloseTo(314, 6);
    expect(walkDerived?.contacts).toHaveLength(2);
    expect(walkDerived?.contacts[0]?.part).toBe("left");
    expect(walkDerived?.contacts[0]?.deltaVPerPlantMps).toBeCloseTo(157 / 80, 6);
    const walkContact = walk?.contacts[0];
    expect(walkContact?.friction).toBeCloseTo(0.38, 2);
    expect(walkDerived?.contacts[0]?.requiredFriction ?? Number.POSITIVE_INFINITY)
      .toBeLessThanOrEqual(walkContact?.friction ?? 0);
  });

  it("raises the required friction when the plant load is shared", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    const contact = walk?.contacts[0];
    if (walk === undefined || contact === undefined) throw new Error("missing walk row");
    const single = requiredFriction(walk, contact, 9.81, 60, 80 * 9.81);
    const shared = requiredFriction(walk, contact, 9.81, 60, 80 * 9.81 * 0.5);
    expect(single).not.toBeNull();
    expect(shared).toBeCloseTo((single ?? 0) * 2, 6);
  });

  it("reports a small net impulse for a row that gives most of its lobe back", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk");
    for (const contact of walk.contacts) {
      contact.shape = [-1, -0.4, 0.3, 0.05];
    }
    const derived = deriveProfile({ profile, tuning, gravityMps2: 9.81 })[walk.id];
    const forward = 157;
    expect(derived?.cycleNetImpulseNs ?? 1).toBeLessThan(forward * 0.1);
    expect(Math.abs(derived?.contacts[0]?.deltaVPerPlantMps ?? 1)).toBeLessThan(0.2);
  });

  it("bounds the turn radius by both turn limits", () => {
    const slow = turnRadiusM(1.5, 4, 180);
    expect(slow).toBeCloseTo(Math.max((1.5 * 1.5) / 4, 1.5 / ((180 * Math.PI) / 180)), 6);
    const fast = turnRadiusM(4.4, 4, 180);
    expect(fast).toBeCloseTo(Math.max((4.4 * 4.4) / 4, 4.4 / Math.PI), 6);
    expect(turnRadiusM(null, 4, 180)).toBeNull();
  });
});
