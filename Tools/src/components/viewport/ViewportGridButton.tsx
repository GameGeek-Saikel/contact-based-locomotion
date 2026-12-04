import { useT } from "../../i18n/react";
import { useStudioStore } from "../../state/studioStore";
import { GridIcon } from "../shell/icons";

/** Ground grid presets: coarse to fine, with the icon line count shown per level. */
const GRID_PRESETS = [
  { cellSizeM: 1, divisions: 1 },
  { cellSizeM: 0.5, divisions: 2 },
  { cellSizeM: 0.25, divisions: 3 },
  { cellSizeM: 0.1, divisions: 4 },
] as const;

/** Icon-only button that cycles the ground grid cell size. */
export function ViewportGridButton(): React.JSX.Element {
  const t = useT();
  const gridCellSizeM = useStudioStore((state) => state.preview.gridCellSizeM);
  const updatePreview = useStudioStore((state) => state.updatePreview);
  const index = GRID_PRESETS.findIndex((preset) => Math.abs(preset.cellSizeM - gridCellSizeM) < 1e-6);
  const current = index < 0 ? GRID_PRESETS[1] : GRID_PRESETS[index] ?? GRID_PRESETS[1];
  const next = index < 0 ? GRID_PRESETS[2] : GRID_PRESETS[(index + 1) % GRID_PRESETS.length] ?? GRID_PRESETS[1];
  return (
    <button
      type="button"
      className="viewport-tool-btn"
      title={t("viewport-grid-title", { size: current.cellSizeM })}
      aria-label={t("viewport-grid-toggle")}
      onClick={() => updatePreview({ gridCellSizeM: next.cellSizeM })}
    >
      <GridIcon divisions={current.divisions} />
    </button>
  );
}
