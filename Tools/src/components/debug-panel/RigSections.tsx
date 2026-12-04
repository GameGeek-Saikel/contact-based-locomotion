import { useId, useMemo } from "react";
import { useStudioStore } from "../../state/studioStore";
import { BONE_SLOTS, BONE_SLOT_LABEL, OPTIONAL_BONE_SLOTS, REQUIRED_BONE_SLOTS } from "../../types/rig";
import type { BoneSlot, FootSoleEstimate, BoneMatch } from "../../types/rig";
import { findParamSpec } from "../../core/profile/params";
import type { ParamSpec } from "../../core/profile/params";
import { Collapsible } from "../common/Collapsible";
import { useFieldHint } from "../common/FieldHint";
import { NumberField } from "../common/NumberField";
import { ResetButton } from "../common/ResetButton";
import type { SelectOption } from "../common/SelectField";
import { InspectorValueRow } from "./InspectorRow";
import { formatUnit } from "../../lib/format";
import { confidenceLabel } from "./status";
import { getLocale, t } from "../../i18n";
import { useT } from "../../i18n/react";
import "./DebugPanel.css";

const LEFT_SOLE_SPEC = findParamSpec("foot.leftSoleOffsetM");
const RIGHT_SOLE_SPEC = findParamSpec("foot.rightSoleOffsetM");

function sourceLabel(source: "auto" | "manual" | "unmapped"): string {
  if (source === "auto") return t("rig-ui-source-auto");
  if (source === "manual") return t("rig-ui-source-manual");
  return t("rig-ui-source-unmapped");
}

/** One bone slot row: the slot label and the bone select; the match detail is on hover. */
function SlotRow({ slot, match, options, onSelect }: {
  slot: BoneSlot;
  match: BoneMatch;
  options: readonly SelectOption[];
  onSelect: (bone: string | null) => void;
}): React.JSX.Element {
  const t = useT();
  const selectId = useId();
  const required = REQUIRED_BONE_SLOTS.includes(slot);
  const label = BONE_SLOT_LABEL[slot];
  const tip = [
    required ? t("rig-ui-required-bone") : t("rig-ui-optional-bone"),
    t("rig-ui-source", { source: sourceLabel(match.source) }),
    t("rig-ui-confidence", { confidence: confidenceLabel(match.confidence) }),
    match.reason,
    match.candidates.length > 0
      ? t("rig-ui-candidates", { candidates: match.candidates.join(t("debug-list-separator")) })
      : undefined,
  ]
    .filter((part): part is string => part !== undefined)
    .join(" · ");
  const hint = useFieldHint(tip);

  return (
    <div
      className={"ctl-field" + (required && match.bone === null ? " dbg-slot--missing" : "")}
      {...hint.handlers}
    >
      <div className="ctl-field-label-row">
        <label className="ctl-field-label" htmlFor={selectId}>{label}</label>
      </div>
      <select
        id={selectId}
        className="ctl-field-select"
        value={match.bone ?? ""}
        onChange={(event) => onSelect(event.target.value.length === 0 ? null : event.target.value)}
      >
        {options.map((option) => (
          <option key={option.value} value={option.value} disabled={option.disabled === true}>
            {option.label}
          </option>
        ))}
      </select>
      {hint.portal}
    </div>
  );
}

/** One foot: its two probe bones, the measured sole height, and the stored fallback offset. */
function SoleBlock({ foot, sole, effective, spec, heelBone, toeBone }: {
  foot: "left" | "right";
  sole: FootSoleEstimate;
  effective: FootSoleEstimate | null;
  spec: ParamSpec | undefined;
  /** Bone that carries the heel probe. */
  heelBone: string | null;
  /** Bone that carries the forefoot probe. */
  toeBone: string | null;
}): React.JSX.Element {
  const t = useT();
  const footName = foot === "left" ? t("rig-ui-foot-left") : t("rig-ui-foot-right");
  const baseline = useStudioStore((state) => state.rig.soleBaseline[foot].offsetM);
  const resetSoleOffset = useStudioStore((state) => state.resetSoleOffset);
  const onCommit = (value: number): { ok: boolean; message?: string } =>
    useStudioStore.getState().updateProfileParam(spec === undefined ? "foot.leftSoleOffsetM" : spec.id, {}, value);
  const offsetAction = spec !== undefined && Math.abs(sole.offsetM - baseline) > 1e-9
    ? (
      <ResetButton
        label={t("rig-ui-reset-sole-offset", { foot: footName, value: formatUnit(baseline, spec.unit, spec.precision) })}
        onReset={() => resetSoleOffset(foot)}
      />
    )
    : undefined;
  const tip = [sole.note, effective === null ? undefined : t("rig-ui-effective-probe", { note: effective.note })]
    .filter((part): part is string => part !== undefined)
    .join(" ");
  return (
    <Collapsible
      className={"dbg-nested-group dbg-nested-group--" + foot}
      title={footName}
      storageKey={"dbg-sole-" + foot}
      info={tip}
    >
      <InspectorValueRow
        label={t("rig-ui-heel-probe")}
        value={heelBone ?? "—"}
        hint={t("rig-ui-heel-probe-hint")}
      />
      <InspectorValueRow
        label={t("rig-ui-toe-probe")}
        value={toeBone ?? "—"}
        hint={t("rig-ui-toe-probe-hint")}
      />
      {spec !== undefined ? (
        <NumberField
          label={t("rig-ui-fallback-offset")}
          value={sole.offsetM}
          unit={spec.unit}
          min={spec.min}
          max={spec.max}
          step={spec.step}
          precision={spec.precision}
          description={spec.description}
          unitInInput
          dragAdjust
          action={offsetAction}
          onCommit={onCommit}
        />
      ) : (
        <p className="dbg-note faint">{t("rig-ui-no-sole-param")}</p>
      )}
    </Collapsible>
  );
}
/** Bone slot section: automatic matching transparency, manual overrides, and missing-bone warnings. */
export function BoneSlotSection(): React.JSX.Element {
  const t = useT();
  const locale = getLocale();
  const asset = useStudioStore((state) => state.asset);
  const rig = useStudioStore((state) => state.rig);
  const setBoneSlot = useStudioStore((state) => state.setBoneSlot);
  const meta = asset.meta;

  const boneNames = useMemo(() => (meta === null ? [] : meta.bones.map((bone) => bone.name)), [meta]);
  const options = useMemo<SelectOption[]>(() => {
    const list: SelectOption[] = [{ value: "", label: t("rig-ui-unmapped-option") }];
    const seen = new Set<string>();
    for (const name of boneNames) {
      if (seen.has(name)) continue;
      seen.add(name);
      list.push({ value: name, label: name });
    }
    for (const slot of BONE_SLOTS) {
      const name = rig.mapping[slot].bone;
      if (name !== null && !seen.has(name)) {
        seen.add(name);
        list.push({ value: name, label: t("rig-ui-bone-from-session", { name }) });
      }
    }
    return list;
  }, [boneNames, rig.mapping, locale]);

  const missingRequired = rig.missingBones.filter((slot) => REQUIRED_BONE_SLOTS.includes(slot));
  const missingOptional = rig.missingBones.filter((slot) => OPTIONAL_BONE_SLOTS.includes(slot));

  return (
    <>
      {missingRequired.length > 0 && (
        <p className="dbg-alert dbg-alert--error" role="alert">
          <strong>{t("rig-ui-missing-required-lead")}</strong>
          {t("rig-ui-missing-required-detail", {
            bones: missingRequired.map((slot) => BONE_SLOT_LABEL[slot]).join(t("debug-list-separator")),
          })}
        </p>
      )}
      {missingOptional.length > 0 && (
        <p className="dbg-note dbg-note--warn">
          {t("rig-ui-missing-optional", {
            bones: missingOptional.map((slot) => BONE_SLOT_LABEL[slot]).join(t("debug-list-separator")),
          })}
        </p>
      )}

      <Collapsible title={t("rig-ui-mapping-title")} storageKey="dbg-rig-slots" info={t("rig-ui-slot-info")}>
        {meta === null ? (
          <p className="dbg-note">{t("rig-ui-mapping-empty")}</p>
        ) : meta.bones.length === 0 ? (
          <p className="dbg-note">{t("rig-ui-mapping-static")}</p>
        ) : (
          BONE_SLOTS.map((slot) => (
            <SlotRow
              key={slot}
              slot={slot}
              match={rig.mapping[slot]}
              options={options}
              onSelect={(bone) => setBoneSlot(slot, bone)}
            />
          ))
        )}
      </Collapsible>
    </>
  );
}

/** Sole section: the probe method and the fallback offset that the profile stores per foot. */
export function SoleSection(): React.JSX.Element {
  const t = useT();
  const asset = useStudioStore((state) => state.asset);
  const rig = useStudioStore((state) => state.rig);
  const analysis = useStudioStore((state) => state.analysis);
  const effectiveSole = analysis.status === "ready" && analysis.result !== null ? analysis.result.sole : null;

  return (
    <Collapsible title={t("rig-ui-sole-title")} storageKey="dbg-rig-sole" info={t("rig-ui-sole-info")}>
      {asset.meta === null ? (
        <p className="dbg-note">{t("rig-ui-sole-empty")}</p>
      ) : (
        <>
          <SoleBlock
            foot="left"
            sole={rig.sole.left}
            effective={effectiveSole?.left ?? null}
            spec={LEFT_SOLE_SPEC}
            heelBone={rig.mapping.leftFoot.bone}
            toeBone={rig.mapping.leftToe.bone}
          />
          <SoleBlock
            foot="right"
            sole={rig.sole.right}
            effective={effectiveSole?.right ?? null}
            spec={RIGHT_SOLE_SPEC}
            heelBone={rig.mapping.rightFoot.bone}
            toeBone={rig.mapping.rightToe.bone}
          />
        </>
      )}
    </Collapsible>
  );
}
