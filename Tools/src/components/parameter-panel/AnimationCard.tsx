import type { AnimationProfile, ContactPart, ContactSegment } from "../../types/profile";
import type { ActionResult } from "../../state/studioStore";
import { useStudioStore } from "../../state/studioStore";
import type { ParamAnimationView, ParamContext } from "../../core/profile/paramAccess";
import { readParam } from "../../core/profile/paramAccess";
import type { ParamSpec } from "../../core/profile/params";
import { findParamSpec } from "../../core/profile/params";
import { Collapsible } from "../common/Collapsible";
import { ShapeControl } from "./ShapeControl";
import { ParamRow } from "./ParamRow";
import { defaultContactShape } from "./paramRows";
import { InlineVectorRow } from "./VectorFields";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

const ONSET_SPEC = findParamSpec("contact.onset");
const FRICTION_SPEC = findParamSpec("contact.friction");
const VECTOR_CANDIDATES: ReadonlyArray<{ spec?: ParamSpec; label: string }> = [
  { spec: findParamSpec("contact.impulseForward"), label: "X" },
  { spec: findParamSpec("contact.impulseRight"), label: "Y" },
  { spec: findParamSpec("contact.impulseUp"), label: "Z" },
];
const VECTOR_SPECS: ReadonlyArray<{ spec: ParamSpec; label: string }> = VECTOR_CANDIDATES.filter(
  (entry): entry is { spec: ParamSpec; label: string } => entry.spec !== undefined,
);

const FOOT_PARTS: readonly ContactPart[] = ["left", "right"];
const FOOT_LABEL_ID: Record<ContactPart, string> = { left: "anim-foot-left", right: "anim-foot-right" };

/** Contact segments of one foot, ordered by contact index. */
function contactsByPart(animation: AnimationProfile): Record<ContactPart, ContactSegment[]> {
  const grouped: Record<ContactPart, ContactSegment[]> = { left: [], right: [] };
  for (const contact of animation.contacts) grouped[contact.part].push(contact);
  for (const part of FOOT_PARTS) grouped[part].sort((left, right) => left.contactIndex - right.contactIndex);
  return grouped;
}

export interface AnimationCardProps {
  animation: AnimationProfile;
  view: ParamAnimationView;
  commit: (specId: string, context: ParamContext, value: number) => ActionResult;
}

/** One animation row with its contacts grouped under the left and right foot. */
export function AnimationCard({ animation, view, commit }: AnimationCardProps): React.JSX.Element {
  const t = useT();
  const grouped = contactsByPart(animation);

  return (
    <div className="pp-state-card" aria-label={t("anim-card-label", { animation: animation.animId })}>
      {FOOT_PARTS.map((part) => (
        <Collapsible
          key={part}
          className={"pp-foot-group pp-foot-group--" + part}
          title={t(FOOT_LABEL_ID[part])}
          ariaLabel={t("anim-foot-aria", { animation: animation.animId, foot: t(FOOT_LABEL_ID[part]) })}
          storageKey={"pp-foot-" + animation.id + "-" + part}
          defaultOpen
        >
          {grouped[part].map((contact) => {
            const context: ParamContext = { animationId: animation.id, contactId: contact.id };
            const baselineShape = defaultContactShape(view, context);
            return (
              <Collapsible
                key={contact.id}
                className="pp-contact-group"
                title={t("anim-contact-title", { index: contact.contactIndex })}
                ariaLabel={t("anim-contact-aria", {
                  animation: animation.animId,
                  foot: t(FOOT_LABEL_ID[part]),
                  index: contact.contactIndex,
                })}
                storageKey={"pp-contact-" + contact.id}
                defaultOpen
              >
                <div className="pp-state-config">
                  {FRICTION_SPEC !== undefined && (
                    <ParamRow view={view} spec={FRICTION_SPEC} context={context} value={readParam(view, FRICTION_SPEC.id, context)} analysisReady={false} onCommit={commit} />
                  )}
                  {ONSET_SPEC !== undefined && (
                    <ParamRow view={view} spec={ONSET_SPEC} context={context} value={readParam(view, ONSET_SPEC.id, context)} analysisReady={false} onCommit={commit} />
                  )}
                  <InlineVectorRow
                    label={t("anim-impulse-label")}
                    entries={VECTOR_SPECS.map((entry) => ({ spec: entry.spec, label: entry.label, context }))}
                    view={view}
                    commit={commit}
                  />
                  <ShapeControl
                    shape={contact.shape}
                    baseline={baselineShape ?? undefined}
                    onChange={(next) => useStudioStore.getState().setContactShape(animation.id, contact.id, next)}
                  />
                </div>
              </Collapsible>
            );
          })}
        </Collapsible>
      ))}
    </div>
  );
}
