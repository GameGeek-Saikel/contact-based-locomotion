import type { ExternalPreset } from "../../types/profile";
import type { ActionResult } from "../../state/studioStore";
import { useStudioStore } from "../../state/studioStore";
import type { ParamContext, ParamAnimationView } from "../../core/profile/paramAccess";
import { readParam } from "../../core/profile/paramAccess";
import { findParamSpec } from "../../core/profile/params";
import type { ParamSpec } from "../../core/profile/params";
import { ConfirmButton } from "../common/ConfirmButton";
import { ShapeControl } from "./ShapeControl";
import { NameField } from "./NameField";
import { ParamRow } from "./ParamRow";
import { InlineVectorRow } from "./VectorFields";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

const IMPULSE_SPEC = findParamSpec("external.impulse");
const OFFSET_SPEC = findParamSpec("external.offsetM");
const ONSET_SPEC = findParamSpec("external.onset");
const DURATION_SPEC = findParamSpec("external.durationS");
const VECTOR_LABELS: readonly [string, string, string] = ["X", "Y", "Z"];
const COMPONENTS: readonly (0 | 1 | 2)[] = [0, 1, 2];

export interface ExternalCardProps {
  preset: ExternalPreset;
  view: ParamAnimationView;
  commit: (specId: string, context: ParamContext, value: number) => ActionResult;
  analysisReady: boolean;
}

/** One procedural [external.<name>] force program: impulse, timing, curve, and lever arm. */
export function ExternalCard({ preset, view, commit, analysisReady }: ExternalCardProps): React.JSX.Element {
  const t = useT();
  const onRename = (next: string): ActionResult => useStudioStore.getState().renameExternal(preset.id, next);
  const context: ParamContext = { externalId: preset.id };
  const vectorEntries = (spec: ParamSpec): Array<{ spec: ParamSpec; label: string; context: ParamContext }> =>
    COMPONENTS.map((component) => ({
      spec,
      label: VECTOR_LABELS[component],
      context: { externalId: preset.id, component },
    }));

  return (
    <article className="pp-state-card" aria-label={t("external-card-label", { name: preset.name })}>
      <div className="pp-state-head">
        <span className="pp-state-title">{preset.name}</span>
        <span className="pp-spacer" />
        <ConfirmButton
          label={t("external-remove")}
          confirmLabel={t("external-remove-confirm")}
          className="btn btn--ghost"
          onConfirm={() => useStudioStore.getState().removeExternal(preset.id)}
        />
      </div>
      <div className="pp-state-config">
        <NameField label={t("external-name-label")} value={preset.name} onCommit={onRename} hint={t("external-name-hint")} />
      </div>
      {IMPULSE_SPEC !== undefined && (
        <InlineVectorRow
          label={t("external-impulse-label")}
          entries={vectorEntries(IMPULSE_SPEC)}
          view={view}
          commit={commit}
        />
      )}
      {ONSET_SPEC !== undefined && (
        <ParamRow
          view={view}
          spec={ONSET_SPEC}
          context={context}
          value={readParam(view, ONSET_SPEC.id, context)}
          analysisReady={analysisReady}
          onCommit={commit}
        />
      )}
      {DURATION_SPEC !== undefined && (
        <ParamRow
          view={view}
          spec={DURATION_SPEC}
          context={context}
          value={readParam(view, DURATION_SPEC.id, context)}
          analysisReady={analysisReady}
          onCommit={commit}
        />
      )}
      <ShapeControl
        shape={preset.shape}
        external
        onChange={(next) => useStudioStore.getState().setExternalShape(preset.id, next)}
      />
      {OFFSET_SPEC !== undefined && (
        <InlineVectorRow
          label={t("external-lever-label")}
          entries={vectorEntries(OFFSET_SPEC)}
          view={view}
          commit={commit}
        />
      )}
    </article>
  );
}
