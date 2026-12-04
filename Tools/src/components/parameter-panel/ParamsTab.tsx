import { useMemo, useState } from "react";
import { useStudioStore } from "../../state/studioStore";
import type { ActionResult } from "../../state/studioStore";
import type { ParamContext, ParamAnimationView } from "../../core/profile/paramAccess";
import { readParam } from "../../core/profile/paramAccess";
import { PARAM_GROUPS, PARAM_SPECS } from "../../core/profile/params";
import type { ParamGroupId, ParamSpec } from "../../core/profile/params";
import { Collapsible } from "../common/Collapsible";
import { ExternalCard } from "./ExternalCard";
import { ParamRow } from "./ParamRow";
import { AnimationCard } from "./AnimationCard";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

export interface ParamsTabProps {
  analysisReady: boolean;
}

interface AddMessage {
  tone: "ok" | "error";
  text: string;
}

/** Parameter tab: the profile character, the active animation, and external presets. */
export function ParamsTab({ analysisReady }: ParamsTabProps): React.JSX.Element {
  const t = useT();
  const profile = useStudioStore((state) => state.profile);
  const preview = useStudioStore((state) => state.preview);
  const design = useStudioStore((state) => state.design);
  const sole = useStudioStore((state) => state.rig.sole);
  const activeAnimationId = useStudioStore((state) => state.activeAnimationId);
  const assetMeta = useStudioStore((state) => state.asset.meta);
  const [addMessage, setAddMessage] = useState<AddMessage | null>(null);

  const view: ParamAnimationView = useMemo(
    () => ({ profile, preview, design, sole }),
    [profile, preview, design, sole],
  );
  const commit = (specId: string, context: ParamContext, value: number): ActionResult =>
    useStudioStore.getState().updateProfileParam(specId, context, value);

  const onAddExternal = (): void => {
    useStudioStore.getState().addExternal();
    setAddMessage({ tone: "ok", text: t("external-added") });
  };

  const openGenerateTab = (): void => {
    const store = useStudioStore.getState();
    if (store.ui.leftCollapsed) store.toggleLeftPanel();
    store.setLeftTab("generate");
  };

  const renderSpecRows = (specs: readonly ParamSpec[]): React.JSX.Element => (
    <>
      {specs.map((spec) => (
        <ParamRow
          key={spec.id}
          view={view}
          spec={spec}
          context={{}}
          value={readParam(view, spec.id, {})}
          analysisReady={analysisReady}
          onCommit={commit}
        />
      ))}
    </>
  );

  const renderGenericRows = (group: ParamGroupId): React.JSX.Element => {
    const specs = PARAM_SPECS.filter(
      (spec) =>
        spec.group === group &&
        spec.perAnimation !== true &&
        spec.perExternal !== true &&
        (group !== "character" || spec.side === undefined),
    );
    return renderSpecRows(specs);
  };

  const renderCharacterGroup = (): React.JSX.Element => {
    const body = PARAM_SPECS.filter((spec) => spec.group === "character" && spec.side === undefined);
    return (
      <>
        {renderSpecRows(body)}
        {(["left", "right"] as const).map((side) => {
          const specs = PARAM_SPECS.filter(
            (spec) => spec.group === "character" && spec.side === side,
          );
          return (
            <Collapsible
              key={side}
              className={"pp-foot-group pp-foot-group--" + side}
              title={t("character-limb-" + side)}
              storageKey={"pp-character-limb-" + side}
              defaultOpen
            >
              {renderSpecRows(specs)}
            </Collapsible>
          );
        })}
      </>
    );
  };

  const renderGroupContent = (group: ParamGroupId): React.JSX.Element => {
    if (group === "animation") {
      if (assetMeta === null) {
        return <p className="pp-note">{t("anim-note-import")}</p>;
      }
      const animation = profile.animations.find((entry) => entry.id === activeAnimationId);
      if (animation === undefined) {
        return (
          <>
            <p className="pp-note">{t("anim-note-no-contacts")}</p>
            <div className="pp-actions">
              <button type="button" className="btn" onClick={openGenerateTab}>{t("anim-go-generate")}</button>
            </div>
          </>
        );
      }
      return <AnimationCard key={animation.id} animation={animation} view={view} commit={commit} />;
    }
    if (group === "character") {
      return renderCharacterGroup();
    }
    if (group === "external") {
      return (
        <>
          {profile.externals.length === 0 && (
            <p className="pp-note">{t("external-empty")}</p>
          )}
          {profile.externals.map((preset) => (
            <ExternalCard
              key={preset.id}
              preset={preset}
              view={view}
              commit={commit}
              analysisReady={analysisReady}
            />
          ))}
          <div className="pp-actions">
            <button
              type="button"
              className="btn"
              disabled={profile.externals.length >= 8}
              title={profile.externals.length >= 8 ? t("external-limit") : t("external-add-hint")}
              onClick={onAddExternal}
            >
              {t("external-add")}
            </button>
          </div>
        </>
      );
    }
    return (
      <>
        {renderGenericRows(group)}
      </>
    );
  };

  const defaultOpenGroups = new Set<ParamGroupId>(["character", "animation", "external"]);

  return (
    <div className="pp-tab pp-details pp-params">
      {PARAM_GROUPS.map((group) => (
        <Collapsible
          key={group.id}
          title={group.label}
          storageKey={"pp-group-" + group.id}
          defaultOpen={defaultOpenGroups.has(group.id)}
          description={group.description}
        >
          {renderGroupContent(group.id)}
        </Collapsible>
      ))}

      {addMessage !== null && (
        <p className={"pp-message pp-message--" + addMessage.tone} role="status">
          {addMessage.text}
          <button type="button" className="pp-link" onClick={() => setAddMessage(null)}>{t("param-dismiss")}</button>
        </p>
      )}
    </div>
  );
}
