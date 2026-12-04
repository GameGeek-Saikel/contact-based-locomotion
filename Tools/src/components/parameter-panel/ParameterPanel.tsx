import { useMemo } from "react";
import { useStudioStore } from "../../state/studioStore";
import type { RightTab } from "../../state/studioStore";
import { evaluateLoadChecks } from "../../core/profile/checks";
import { Tabs } from "../common/Tabs";
import type { TabItem } from "../common/Tabs";
import { ExportsTab } from "./ExportsTab";
import { ParamsTab } from "./ParamsTab";
import { useT } from "../../i18n/react";
import { getLocale } from "../../i18n";
import "./ParameterPanel.css";

/** Right panel: the CBL profile parameters and the export/import actions. */
export default function ParameterPanel(): React.JSX.Element {
  const t = useT();
  const rightTab = useStudioStore((state) => state.ui.rightTab);
  const setRightTab = useStudioStore((state) => state.setRightTab);
  const profile = useStudioStore((state) => state.profile);
  const tuning = useStudioStore((state) => state.tuning);
  const gravityMps2 = useStudioStore((state) => state.settings.gravityMps2);
  const analysisStatus = useStudioStore((state) => state.analysis.status);
  const analysisResult = useStudioStore((state) => state.analysis.result);
  const exportSelection = useStudioStore((state) => state.exportSelection);
  const locale = getLocale();

  const profileForChecks = useMemo(() => {
    if (exportSelection.length === 0) return profile;
    const ids = new Set(exportSelection);
    return { ...profile, animations: profile.animations.filter((animation) => ids.has(animation.id)) };
  }, [profile, exportSelection]);
  const report = useMemo(
    () => evaluateLoadChecks({ profile: profileForChecks, tuning, gravityMps2 }),
    [profileForChecks, tuning, gravityMps2, locale],
  );
  const analysisReady = analysisStatus === "ready" && analysisResult !== null;

  const items: readonly TabItem<RightTab>[] = [
    {
      id: "params",
      label: t("param-tab-label"),
      hint: t("param-tab-hint"),
    },
    {
      id: "exports",
      label: t("export-tab-label"),
      hint: t("export-tab-hint"),
    },
  ];

  return (
    <div className="pp">
      <Tabs items={items} value={rightTab} onChange={setRightTab} ariaLabel={t("param-tabs-aria")} idPrefix="pp" stretch />
      <div
        className={"panel-body pp-body" + (rightTab === "exports" ? " pp-body--locked" : "")}
        role="tabpanel"
        id={"pp-panel-" + rightTab}
        aria-labelledby={"pp-tab-" + rightTab}
      >
        {rightTab === "params" && (
          <ParamsTab analysisReady={analysisReady} />
        )}
        {rightTab === "exports" && <ExportsTab report={report} />}
      </div>
    </div>
  );
}
