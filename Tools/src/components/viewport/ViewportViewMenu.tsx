import { useEffect, useRef, useState } from "react";
import { useT } from "../../i18n/react";
import { useStudioStore } from "../../state/studioStore";
import type { PreviewSettings } from "../../types/settings";
import { MenuIcon } from "../shell/icons";

type ToggleKey =
  | "showWorldAxes"
  | "showModelAxes"
  | "showGroundGrid"
  | "orthographicView"
  | "unlitRendering"
  | "showBones";

const MENU_ITEMS: ReadonlyArray<{ key: ToggleKey; labelId: string; titleId: string }> = [
  {
    key: "showWorldAxes",
    labelId: "viewport-view-world-axes",
    titleId: "viewport-view-world-axes-title",
  },
  {
    key: "showModelAxes",
    labelId: "viewport-view-model-axes",
    titleId: "viewport-view-model-axes-title",
  },
  {
    key: "showGroundGrid",
    labelId: "viewport-view-ground-grid",
    titleId: "viewport-view-ground-grid-title",
  },
  {
    key: "orthographicView",
    labelId: "viewport-view-orthographic",
    titleId: "viewport-view-orthographic-title",
  },
  {
    key: "unlitRendering",
    labelId: "viewport-view-unlit",
    titleId: "viewport-view-unlit-title",
  },
  { key: "showBones", labelId: "viewport-view-bones", titleId: "viewport-view-bones-title" },
];

/** Preview options menu: a hamburger button with checkable view toggles. */
export function ViewportViewMenu(): React.JSX.Element {
  const t = useT();
  const preview = useStudioStore((state) => state.preview);
  const updatePreview = useStudioStore((state) => state.updatePreview);
  const [open, setOpen] = useState(false);
  const rootRef = useRef<HTMLDivElement | null>(null);

  useEffect(() => {
    if (!open) return;
    const onPointerDown = (event: PointerEvent): void => {
      const root = rootRef.current;
      if (root !== null && event.target instanceof Node && root.contains(event.target)) return;
      setOpen(false);
    };
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key === "Escape") setOpen(false);
    };
    window.addEventListener("pointerdown", onPointerDown);
    window.addEventListener("keydown", onKeyDown);
    return () => {
      window.removeEventListener("pointerdown", onPointerDown);
      window.removeEventListener("keydown", onKeyDown);
    };
  }, [open]);

  const toggle = (key: ToggleKey): void => {
    const patch: Partial<PreviewSettings> = {};
    patch[key] = !preview[key];
    updatePreview(patch);
  };

  return (
    <div className="viewport-view-menu" ref={rootRef}>
      <button
        type="button"
        className="viewport-tool-btn"
        aria-haspopup="menu"
        aria-expanded={open}
        aria-label={t("viewport-view-options")}
        title={t("viewport-view-options")}
        onClick={() => setOpen((value) => !value)}
      >
        <MenuIcon />
      </button>
      {open && (
        <div className="viewport-menu" role="menu" aria-label={t("viewport-view-options")}>
          {MENU_ITEMS.map((item) => (
            <button
              key={item.key}
              type="button"
              role="menuitemcheckbox"
              aria-checked={preview[item.key]}
              className="viewport-menu__item"
              title={t(item.titleId)}
              onClick={() => toggle(item.key)}
            >
              <span className="viewport-menu__check" aria-hidden="true">{preview[item.key] ? "✓" : ""}</span>
              <span>{t(item.labelId)}</span>
            </button>
          ))}
        </div>
      )}
    </div>
  );
}
