import { useStudioStore } from "../../state/studioStore";
import type { LeftTab } from "../../state/studioStore";
import { useT } from "../../i18n/react";
import { Tabs } from "../common/Tabs";
import type { TabItem } from "../common/Tabs";
import { AnalysisTab } from "./AnalysisTab";
import { GenerateTab } from "./GenerateTab";
import { SettingsTab } from "./SettingsTab";
import "./DebugPanel.css";

/** Left panel: parameter generation, analysis results, then the asset and project settings. */
export default function DebugPanel(): React.JSX.Element {
  const t = useT();
  const leftTab = useStudioStore((state) => state.ui.leftTab);
  const setLeftTab = useStudioStore((state) => state.setLeftTab);

  const items: readonly TabItem<LeftTab>[] = [
    {
      id: "generate",
      label: t("debug-tab-generate"),
      hint: t("debug-tab-generate-hint"),
    },
    {
      id: "analysis",
      label: t("debug-tab-analysis"),
      hint: t("debug-tab-analysis-hint"),
    },
    {
      id: "settings",
      label: t("debug-tab-settings"),
      hint: t("debug-tab-settings-hint"),
    },
  ];

  return (
    <div className="dbg">
      <Tabs items={items} value={leftTab} onChange={setLeftTab} ariaLabel={t("debug-tabs-label")} idPrefix="dbg" stretch />
      <div
        className={"panel-body dbg-body" + (leftTab === "generate" ? " dbg-body--locked" : "")}
        role="tabpanel"
        id={"dbg-panel-" + leftTab}
        aria-labelledby={"dbg-tab-" + leftTab}
      >
        {leftTab === "generate" && <GenerateTab />}
        {leftTab === "analysis" && <AnalysisTab />}
        {leftTab === "settings" && <SettingsTab />}
      </div>
    </div>
  );
}
