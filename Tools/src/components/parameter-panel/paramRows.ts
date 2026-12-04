/** Pure helpers for the parameter panel: modified animation, suggestion math, and scope labels. */

import type { ParamGroupId, ParamSpec } from "../../core/profile/params";
import type { DeliveryShape, LoadCheckScope, LocomotionProfile, Suggestion } from "../../types/profile";
import type { DesignReferences, PreviewSettings } from "../../types/settings";
import type { SoleReport } from "../../types/rig";
import { createDefaultAnimation, createDefaultProfile } from "../../core/profile/defaults";
import { createShape } from "../../core/profile/shape";
import { createDefaultDesignReferences, createDefaultPreviewSettings } from "../../types/settings";
import type { ParamContext, ParamAnimationView } from "../../core/profile/paramAccess";
import { readParam, validateParamValue } from "../../core/profile/paramAccess";
import { cloneJson } from "../../lib/misc";
import { t } from "../../i18n";

/** The mutable view a parameter read or write needs. */
export interface ParamView {
  profile: LocomotionProfile;
  preview: PreviewSettings;
  design: DesignReferences;
  sole: SoleReport;
}

/** Contact values without the UI ids, so two generated defaults compare equal. */
function contactSignature(contacts: LocomotionProfile["animations"][number]["contacts"]): string {
  return JSON.stringify(contacts.map((contact) => ({
    part: contact.part,
    contactIndex: contact.contactIndex,
    onset: contact.onset,
    impulse: contact.impulse,
    friction: contact.friction,
    shape: contact.shape,
  })));
}

/** True when the group differs from the CBL defaults. Drives the per-group reset button. */
export function isParamGroupModified(group: ParamGroupId, view: ParamView): boolean {
  switch (group) {
    case "character":
      return JSON.stringify(view.profile.character) !== JSON.stringify(createDefaultProfile().character);
    case "animation":
      return view.profile.animations.some((animation) => {
        const template = animation.defaults ?? createDefaultAnimation(animation.animId, animation.role);
        return contactSignature(animation.contacts) !== contactSignature(template.contacts) ||
          JSON.stringify(animation.binding) !== JSON.stringify(template.binding);
      });
    case "external":
      return view.profile.externals.length > 0;
    case "gait":
      return JSON.stringify(view.design.gait) !== JSON.stringify(createDefaultDesignReferences().gait);
    case "jump":
      return JSON.stringify(view.design.jump) !== JSON.stringify(createDefaultDesignReferences().jump);
    case "foot":
      return (
        JSON.stringify(view.design.foot) !== JSON.stringify(createDefaultDesignReferences().foot) ||
        view.preview.pelvisOffsetM !== createDefaultPreviewSettings().pelvisOffsetM
      );
    case "preview":
      return (
        view.preview.rootMotionScale !== createDefaultPreviewSettings().rootMotionScale ||
        view.preview.clipPlaybackScale !== createDefaultPreviewSettings().clipPlaybackScale
      );
    default:
      return false;
  }
}

/** A view in which every authored parameter carries the per-animation default. */
function createDefaultParamView(view: ParamAnimationView): ParamAnimationView {
  return {
    profile: {
      ...view.profile,
      character: cloneJson(createDefaultProfile().character),
      animations: view.profile.animations.map((animation) => {
        const template = animation.defaults ?? createDefaultAnimation(animation.animId, animation.role);
        return {
          ...animation,
          contacts: animation.contacts.map((contact) => {
            const source = template.contacts.find((entry) => entry.part === contact.part && entry.contactIndex === contact.contactIndex);
            if (source === undefined) return contact;
            return {
              ...contact,
              onset: source.onset,
              impulse: [...source.impulse] as [number, number, number],
              friction: source.friction,
              ...(source.requiredFriction === undefined ? {} : { requiredFriction: source.requiredFriction }),
              shape: cloneJson(source.shape),
            };
          }),
          binding: cloneJson(template.binding),
        };
      }),
      externals: view.profile.externals.map((preset) => ({
        ...preset,
        impulse: [0, 0, 0] as [number, number, number],
        offsetM: [0, 0, 0] as [number, number, number],
        onset: 0,
        durationS: 0,
        shape: createShape(),
      })),
    },
    preview: createDefaultPreviewSettings(),
    design: createDefaultDesignReferences(),
    sole: view.sole,
  };
}

/** Default value of one row, or null when that row has no default. */
export function defaultParamValue(view: ParamAnimationView, specId: string, context: ParamContext): number | null {
  return readParam(createDefaultParamView(view), specId, context);
}

/**
 * Baseline delivery shape of one contact row, or null when the row has no baseline.
 *
 * Auto-calculation replaces the animation baseline, so a generated shape is the reset target just
 * like a generated impulse.
 */
export function defaultContactShape(
  view: ParamAnimationView,
  context: ParamContext,
): DeliveryShape | null {
  if (context.animationId === undefined || context.contactId === undefined) return null;
  const animation = view.profile.animations.find((entry) => entry.id === context.animationId);
  const contact = animation?.contacts.find((entry) => entry.id === context.contactId);
  const template = animation?.defaults;
  if (animation === undefined || contact === undefined || template === undefined) return null;
  const source = template.contacts.find(
    (entry) => entry.part === contact.part && entry.contactIndex === contact.contactIndex,
  );
  return source?.shape ?? null;
}

/** Difference between a suggestion and the current value; null when either is missing. */
export function suggestionDelta(suggestion: Suggestion | undefined, current: number | null): number | null {
  if (suggestion === undefined || current === null) return null;
  const delta = suggestion.value - current;
  return Math.abs(delta) < 1e-9 ? 0 : delta;
}

/** Reason an adopt button is disabled, or null when the suggestion is ready to apply. */
export function suggestionBlockedReason(
  spec: ParamSpec,
  suggestion: Suggestion,
  current: number | null,
  analysisReady: boolean,
): string | null {
  if (!analysisReady) return t("param-blocked-no-analysis");
  if (current === null) return t("param-blocked-no-value");
  const rangeError = validateParamValue(spec, suggestion.value);
  return rangeError === null ? null : t("param-blocked-out-of-range", { reason: rangeError });
}

/** Human label for the scope of a load-check item. */
export function checkScopeLabel(scope: LoadCheckScope, profile: LocomotionProfile): string {
  if (scope.kind === "profile") return t("param-scope-profile");
  if (scope.kind === "animation") {
    const animation = profile.animations.find((entry) => entry.id === scope.animationId);
    return t("param-scope-animation", { animation: animation === undefined ? scope.animationId : animation.animId });
  }
  if (scope.kind === "contact") {
    const animation = profile.animations.find((entry) => entry.id === scope.animationId);
    const contact = animation?.contacts.find((entry) => entry.id === scope.contactId);
    const foot = contact?.part === "right" ? t("param-foot-right") : t("param-foot-left");
    const index = contact?.contactIndex ?? "?";
    return t("param-scope-contact", {
      animation: animation === undefined ? scope.animationId : animation.animId,
      index,
      foot,
    });
  }
  const preset = profile.externals.find((entry) => entry.id === scope.externalId);
  return t("param-scope-external", { name: preset === undefined ? scope.externalId : preset.name });
}
