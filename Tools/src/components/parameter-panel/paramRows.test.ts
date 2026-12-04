import { beforeEach, describe, expect, it } from "vitest";
import type { DesignReferences, PreviewSettings } from "../../types/settings";
import type { LocomotionProfile, Suggestion } from "../../types/profile";
import type { SoleReport } from "../../types/rig";
import { createDefaultProfile } from "../../core/profile/defaults";
import { createDefaultDesignReferences, createDefaultPreviewSettings } from "../../types/settings";
import { createDefaultSoleReport } from "../../state/defaults";
import { findParamSpec, PARAM_SPECS } from "../../core/profile/params";
import { cloneJson } from "../../lib/misc";
import { checkScopeLabel, defaultContactShape, defaultParamValue, isParamGroupModified, suggestionBlockedReason, suggestionDelta } from "./paramRows";
import type { ParamView } from "./paramRows";
import { setLocale } from "../../i18n";

beforeEach(() => setLocale("en-US"));

function defaultView(): ParamView {
  return {
    profile: createDefaultProfile(),
    preview: createDefaultPreviewSettings(),
    design: createDefaultDesignReferences(),
    sole: createDefaultSoleReport(),
  };
}

function withProfile(view: ParamView, profile: LocomotionProfile): ParamView {
  return { ...view, profile };
}

const BASE_SUGGESTION: Suggestion = {
  paramId: "character.turnAccel",
  value: 4.5,
  unit: "m/s²",
  label: "Turn lateral acceleration limit",
  basis: "test",
  confidence: "low",
};

describe("defaultParamValue", () => {
  it("reads the CBL default for the current ladder ids", () => {
    const view = defaultView();
    const walk = view.profile.animations[1]!;
    const context = { animationId: walk.id, contactId: walk.contacts[0]!.id };
    expect(defaultParamValue(view, "character.mass", {})).toBe(80);
    expect(defaultParamValue(view, "contact.impulseForward", context)).toBe(157);
    view.profile.character.mass = 95;
    walk.contacts[0]!.impulse[0] = 42;
    expect(defaultParamValue(view, "character.mass", {})).toBe(80);
    expect(defaultParamValue(view, "contact.impulseForward", context)).toBe(157);
  });

  it("uses generated animation values as the new defaults", () => {
    const view = defaultView();
    const walk = view.profile.animations[1]!;
    walk.contacts[0]!.impulse[0] = 44;
    walk.contacts[0]!.onset = 0.12;
    walk.binding.strideM = 1.7;
    walk.defaults = cloneJson({ contacts: walk.contacts, binding: walk.binding });
    const context = { animationId: walk.id, contactId: walk.contacts[0]!.id };
    expect(defaultParamValue(view, "contact.impulseForward", context)).toBe(44);
    expect(defaultParamValue(view, "contact.onset", context)).toBeCloseTo(0.12, 6);
    expect(defaultParamValue(view, "binding.strideM", { animationId: walk.id })).toBeCloseTo(1.7, 6);
    expect(isParamGroupModified("animation", view)).toBe(false);
    walk.contacts[0]!.impulse[0] = 50;
    expect(isParamGroupModified("animation", view)).toBe(true);
  });

  it("uses the generated delivery shape as the reset default", () => {
    const view = defaultView();
    const walk = view.profile.animations[1]!;
    const context = { animationId: walk.id, contactId: walk.contacts[0]!.id };
    expect(defaultContactShape(view, context)).toEqual([1]);
    walk.contacts[0]!.shape = [0.2, 0.55, 0.85, 1];
    walk.defaults = cloneJson({ contacts: walk.contacts, binding: walk.binding });
    expect(defaultContactShape(view, context)).toEqual([0.2, 0.55, 0.85, 1]);
    expect(isParamGroupModified("animation", view)).toBe(false);
    walk.contacts[0]!.shape = [1];
    expect(defaultContactShape(view, context)).toEqual([0.2, 0.55, 0.85, 1]);
    expect(isParamGroupModified("animation", view)).toBe(true);
  });

  it("uses the run template and the external creation defaults", () => {
    const view = defaultView();
    const run = view.profile.animations[2]!;
    const context = { animationId: run.id, contactId: run.contacts[0]!.id };
    expect(defaultParamValue(view, "contact.onset", context)).toBeCloseTo(0.06, 6);
    view.profile.externals.push({
      id: "external-1",
      name: "blast",
      impulse: [5, 0, 0],
      offset: [0, 0, 0],
      onset: 0.2,
      duration: 0.1,
      shape: [1],
    });
    expect(defaultParamValue(view, "external.onset", { externalId: "external-1" })).toBe(0);
    expect(defaultParamValue(view, "external.impulse", { externalId: "external-1", component: 0 })).toBe(0);
  });
});

describe("isParamGroupModified", () => {
  it("reports the CBL defaults as unmodified", () => {
    const view = defaultView();
    expect(isParamGroupModified("character", view)).toBe(false);
    expect(isParamGroupModified("animation", view)).toBe(false);
    expect(isParamGroupModified("external", view)).toBe(false);
    expect(isParamGroupModified("gait", view)).toBe(false);
    expect(isParamGroupModified("foot", view)).toBe(false);
    expect(isParamGroupModified("preview", view)).toBe(false);
  });

  it("detects a changed character row", () => {
    const view = defaultView();
    view.profile.character.mass = 95;
    expect(isParamGroupModified("character", view)).toBe(true);
    expect(isParamGroupModified("animation", view)).toBe(false);
  });

  it("detects a changed contact or binding", () => {
    const view = defaultView();
    view.profile.animations[1]!.contacts[0]!.impulse[0] = 42;
    expect(isParamGroupModified("animation", view)).toBe(true);
    const other = defaultView();
    other.profile.animations[1]!.binding.strideM = 1.1;
    expect(isParamGroupModified("animation", other)).toBe(true);
  });

  it("detects added animations and presets", () => {
    const withAnimation = defaultView();
    const extra = {
      ...withAnimation.profile.animations[1]!,
      id: "animation-extra",
      animId: "Sprint_Loop",
      role: "run" as const,
    };
    extra.contacts[0]!.impulse[0] = 77;
    withAnimation.profile.animations.push(extra);
    expect(isParamGroupModified("animation", withAnimation)).toBe(true);

    const withExternal = defaultView();
    withExternal.profile.externals.push({
      id: "external-1",
      name: "blast",
      impulse: [0, 0, 0],
      offset: [0, 0, 0],
      onset: 0,
      duration: 0,
      shape: [1],
    });
    expect(isParamGroupModified("external", withExternal)).toBe(true);
  });

  it("detects preview and foot reference edits", () => {
    const previewView = defaultView();
    previewView.preview.rootMotionScale = 2;
    expect(isParamGroupModified("preview", previewView)).toBe(true);
    const footView = defaultView();
    footView.preview.pelvisOffsetM = 0.02;
    expect(isParamGroupModified("foot", footView)).toBe(true);
  });

  it("is insensitive to the tuning values that live outside the view", () => {
    const view = defaultView();
    const design: DesignReferences = view.design;
    const preview: PreviewSettings = view.preview;
    const sole: SoleReport = view.sole;
    expect(design.jump.heightM).toBeCloseTo(0.6);
    expect(preview.rootMotionScale).toBe(1);
    expect(sole.left.offsetM).toBe(0);
    expect(isParamGroupModified("jump", withProfile(view, view.profile))).toBe(false);
  });
});

describe("suggestionDelta", () => {
  it("returns null without a suggestion or current value", () => {
    expect(suggestionDelta(undefined, 1)).toBeNull();
    expect(suggestionDelta(BASE_SUGGESTION, null)).toBeNull();
  });

  it("returns the signed difference and zero for equality", () => {
    expect(suggestionDelta(BASE_SUGGESTION, 4)).toBeCloseTo(0.5);
    expect(suggestionDelta(BASE_SUGGESTION, 4.5)).toBe(0);
  });
});

describe("suggestionBlockedReason", () => {
  const spec = findParamSpec("character.turnAccel");
  it("requires a ready analysis and a current value", () => {
    if (spec === undefined) throw new Error("catalog is missing the turn acceleration spec");
    expect(suggestionBlockedReason(spec, BASE_SUGGESTION, 4, false)).toContain("analysis");
    expect(suggestionBlockedReason(spec, BASE_SUGGESTION, null, true)).toContain("no value");
    expect(suggestionBlockedReason(spec, BASE_SUGGESTION, 4, true)).toBeNull();
  });

  it("rejects suggestions outside the catalog range", () => {
    const rangeSpec = findParamSpec("character.mass");
    if (rangeSpec === undefined) throw new Error("catalog is missing mass");
    const huge: Suggestion = { ...BASE_SUGGESTION, paramId: "character.mass", value: 1000 };
    expect(suggestionBlockedReason(rangeSpec, huge, 80, true)).toContain("out of range");
  });
});

describe("checkScopeLabel", () => {
  it("resolves names for every scope kind", () => {
    const profile = createDefaultProfile();
    const animation = profile.animations[1]!;
    expect(checkScopeLabel({ kind: "profile" }, profile)).toBe("Profile");
    expect(checkScopeLabel({ kind: "animation", animationId: animation.id }, profile)).toBe("Animation " + animation.animId);
    expect(checkScopeLabel({ kind: "contact", animationId: animation.id, contactId: animation.contacts[0]!.id }, profile)).toBe("Animation " + animation.animId + " · contact 0 · left foot");
    profile.externals.push({
      id: "external-1",
      name: "blast",
      impulse: [0, 0, 0],
      offset: [0, 0, 0],
      onset: 0,
      duration: 0,
      shape: [1],
    });
    expect(checkScopeLabel({ kind: "external", externalId: "external-1" }, profile)).toBe("Preset blast");
  });
});

describe("parameter catalog", () => {
  it("has a unique id for every spec and every derived row", () => {
    const ids = PARAM_SPECS.map((spec) => spec.id);
    expect(new Set(ids).size).toBe(ids.length);
  });
});
