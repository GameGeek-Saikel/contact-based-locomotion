import { useEffect, useRef, useState } from "react";
import { associateAnimationFiles, removeAllAnimationAssociations, removeAnimationAssociation } from "../../core/assets/associate";
import { loadDemoAssets } from "../../core/assets/demoAssets";
import { importAssetFiles } from "../../core/assets/importFlow";
import { clearStoredSessions } from "../../core/session/service";
import { useStudioStore } from "../../state/studioStore";
import { useT } from "../../i18n/react";
import { LanguageMenu } from "./LanguageMenu";
import "./MenuBar.css";

/** File picker filter for every supported container and its dependencies. */
const ACCEPT = ".fbx,.glb,.gltf,.bin,.png,.jpg,.jpeg,.webp,.ktx2,.ktx,.json";

type MenuId = "file" | "asset" | "window" | "help";

/** Width of a dropdown, CSS pixels; the viewport clamp uses the same value. */
const MENU_WIDTH = 236;

/** Translation keys for the four top-level menu buttons. */
const MENU_KEYS: Record<MenuId, string> = {
  file: "menu-file-label",
  asset: "menu-asset-label",
  window: "menu-window-label",
  help: "menu-help-label",
};

interface MenuItemProps {
  label: string;
  shortcut?: string;
  checked?: boolean;
  disabled?: boolean;
  onSelect: () => void;
}

/** One row inside a dropdown. Checkable rows use the checkbox role. */
function MenuItem({ label, shortcut, checked, disabled = false, onSelect }: MenuItemProps): React.JSX.Element {
  return (
    <button
      type="button"
      role={checked === undefined ? "menuitem" : "menuitemcheckbox"}
      aria-checked={checked}
      className="menu-popup__item"
      disabled={disabled}
      onClick={onSelect}
    >
      <span className="menu-popup__check" aria-hidden="true">{checked === true ? "✓" : ""}</span>
      <span className="menu-popup__label">{label}</span>
      {shortcut !== undefined && <span className="menu-popup__shortcut mono">{shortcut}</span>}
    </button>
  );
}

function MenuSeparator(): React.JSX.Element {
  return <div className="menu-popup__separator" role="separator" />;
}

function MenuGroup({ label }: { label: string }): React.JSX.Element {
  return <div className="menu-popup__group">{label}</div>;
}

/** Application menu bar: file, asset, window, and help commands. */
export function MenuBar(): React.JSX.Element {
  const t = useT();
  const asset = useStudioStore((state) => state.asset);
  const leftCollapsed = useStudioStore((state) => state.ui.leftCollapsed);
  const rightCollapsed = useStudioStore((state) => state.ui.rightCollapsed);
  const timelineCollapsed = useStudioStore((state) => state.ui.timelineCollapsed);
  const [openMenu, setOpenMenu] = useState<MenuId | null>(null);
  const [position, setPosition] = useState<{ left: number; top: number } | null>(null);
  const barRef = useRef<HTMLDivElement | null>(null);
  const menuRef = useRef<HTMLDivElement | null>(null);
  const buttonRefs = useRef<Record<MenuId, HTMLButtonElement | null>>({ file: null, asset: null, window: null, help: null });
  const assetInputRef = useRef<HTMLInputElement | null>(null);
  const associateInputRef = useRef<HTMLInputElement | null>(null);
  const archiveInputRef = useRef<HTMLInputElement | null>(null);
  const profileInputRef = useRef<HTMLInputElement | null>(null);

  const closeMenu = (): void => setOpenMenu(null);

  const showMenu = (id: MenuId): void => {
    const rect = buttonRefs.current[id]?.getBoundingClientRect();
    if (rect !== undefined) {
      const left = Math.min(Math.max(4, rect.left), Math.max(4, window.innerWidth - MENU_WIDTH - 8));
      setPosition({ left, top: rect.bottom + 2 });
    }
    setOpenMenu(id);
  };

  const run = (action: () => void): void => {
    closeMenu();
    action();
  };

  useEffect(() => {
    if (openMenu === null) return;
    const onPointerDown = (event: PointerEvent): void => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (menuRef.current?.contains(target) === true || barRef.current?.contains(target) === true) return;
      setOpenMenu(null);
    };
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key !== "Escape") return;
      setOpenMenu(null);
      if (openMenu !== null) buttonRefs.current[openMenu]?.focus();
    };
    window.addEventListener("pointerdown", onPointerDown);
    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("resize", closeMenu);
    return () => {
      window.removeEventListener("pointerdown", onPointerDown);
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("resize", closeMenu);
    };
  }, [openMenu]);

  const saveNow = (): void => {
    const store = useStudioStore.getState();
    const result = store.saveCurrentArchive();
    store.notice(result.ok ? "success" : "error", result.message ?? t(result.ok ? "menu-file-save-ok" : "menu-file-save-failed"));
  };

  const importAssets = async (files: File[]): Promise<void> => {
    if (files.length === 0) return;
    await importAssetFiles(files);
  };

  const associateAssets = async (files: File[]): Promise<void> => {
    if (files.length === 0) return;
    await associateAnimationFiles(files);
  };

  const importArchive = async (file: File | undefined): Promise<void> => {
    if (file === undefined) return;
    const store = useStudioStore.getState();
    const result = await store.importSessionFile(file);
    store.notice(result.ok ? "success" : "error", result.message ?? t(result.ok ? "menu-file-imported-session" : "menu-file-import-session-failed"));
  };

  const importProfile = async (file: File | undefined): Promise<void> => {
    if (file === undefined) return;
    const store = useStudioStore.getState();
    const result = await store.importProfileFile(file);
    store.notice(
      result.ok ? "success" : "error",
      result.ok ? t("menu-file-imported-profile", { name: file.name }) : result.message ?? t("menu-file-import-profile-failed"),
    );
  };

  const copyProfile = async (): Promise<void> => {
    const store = useStudioStore.getState();
    const result = await store.copyProfileToml();
    if (!result.ok) store.notice("error", result.message ?? t("menu-file-copy-failed"));
  };

  const copySession = async (): Promise<void> => {
    const store = useStudioStore.getState();
    const result = await store.copySessionJson();
    if (!result.ok) store.notice("error", result.message ?? t("menu-file-copy-failed"));
  };

  const clearLocalData = (): void => {
    if (!window.confirm(t("menu-file-clear-confirm"))) return;
    clearStoredSessions();
    const store = useStudioStore.getState();
    store.clearLocalData();
    store.notice("success", t("menu-file-cleared"));
  };

  const removeAsset = (): void => {
    if (!window.confirm(t("menu-asset-remove-confirm"))) return;
    useStudioStore.getState().removeCurrentAsset();
  };

  const renderMenu = (): React.JSX.Element | null => {
    if (openMenu === null) return null;
    const store = useStudioStore.getState();
    if (openMenu === "file") {
      return (
        <>
          <MenuItem label={t("menu-file-new")} shortcut="Ctrl+N" onSelect={() => run(() => store.requestNewArchive())} />
          <MenuItem label={t("menu-file-open")} shortcut="Ctrl+O" onSelect={() => run(() => store.openArchiveDialog("open"))} />
          <MenuItem label={t("menu-file-save")} shortcut="Ctrl+S" onSelect={() => run(saveNow)} />
          <MenuItem label={t("menu-file-save-as")} onSelect={() => run(() => store.openArchiveDialog("saveAs"))} />
          <MenuSeparator />
          <MenuGroup label={t("menu-file-profile-group")} />
          <MenuItem label={t("menu-file-import-profile")} onSelect={() => run(() => profileInputRef.current?.click())} />
          <MenuItem label={t("menu-file-export-profile")} onSelect={() => run(() => store.exportProfileToml())} />
          <MenuItem label={t("menu-file-copy-profile")} onSelect={() => run(() => void copyProfile())} />
          <MenuGroup label={t("menu-file-session-group")} />
          <MenuItem label={t("menu-file-import-session")} onSelect={() => run(() => archiveInputRef.current?.click())} />
          <MenuItem label={t("menu-file-export-session")} onSelect={() => run(() => store.exportSessionJson())} />
          <MenuItem label={t("menu-file-copy-session")} onSelect={() => run(() => void copySession())} />
          <MenuSeparator />
          <MenuItem label={t("menu-file-clear-data")} onSelect={() => run(clearLocalData)} />
        </>
      );
    }
    if (openMenu === "asset") {
      return (
        <>
          <MenuItem label={t("menu-asset-import")} onSelect={() => run(() => assetInputRef.current?.click())} />
          <MenuItem label={t("menu-asset-demo")} onSelect={() => run(() => void loadDemoAssets())} />
          <MenuItem label={t("menu-asset-associate")} disabled={asset.meta === null} onSelect={() => run(() => associateInputRef.current?.click())} />
          <MenuSeparator />
          <MenuGroup label={t("menu-asset-remove-group")} />
          {asset.associations.length === 0 && <MenuItem label={t("menu-asset-none")} disabled onSelect={() => undefined} />}
          {asset.associations.map((association) => (
            <MenuItem
              key={association.id}
              label={t("menu-asset-association", { name: association.name, count: association.clipNames.length })}
              onSelect={() => run(() => removeAnimationAssociation(association.id))}
            />
          ))}
          {asset.associations.length > 0 && (
            <MenuItem label={t("menu-asset-remove-all")} onSelect={() => run(() => { removeAllAnimationAssociations(); })} />
          )}
          <MenuSeparator />
          <MenuItem label={t("menu-asset-remove-current")} disabled={asset.meta === null} onSelect={() => run(removeAsset)} />
        </>
      );
    }
    if (openMenu === "window") {
      return (
        <>
          <MenuItem label={t("menu-window-debug-panel")} checked={!leftCollapsed} onSelect={() => run(() => store.toggleLeftPanel())} />
          <MenuItem label={t("menu-window-parameter-panel")} checked={!rightCollapsed} onSelect={() => run(() => store.toggleRightPanel())} />
          <MenuItem label={t("menu-window-timeline")} checked={!timelineCollapsed} onSelect={() => run(() => store.toggleTimeline())} />
          <MenuSeparator />
          <MenuItem label={t("menu-window-reset-layout")} onSelect={() => run(() => store.resetWindowLayout())} />
        </>
      );
    }
    return (
      <>
        <MenuItem label={t("menu-help-log")} onSelect={() => run(() => store.openLog())} />
        <MenuSeparator />
        <MenuItem label={t("menu-help-shortcuts")} onSelect={() => run(() => store.openHelp("shortcuts"))} />
        <MenuItem label={t("menu-help-guide")} onSelect={() => run(() => store.openHelp("guide"))} />
        <MenuSeparator />
        <MenuItem label={t("menu-help-about")} onSelect={() => run(() => store.openHelp("about"))} />
      </>
    );
  };

  return (
    <div className="menubar" ref={barRef} role="menubar" aria-label={t("menu-title")}>
      <div className="menubar__menus">
        {(Object.keys(MENU_KEYS) as MenuId[]).map((id) => (
          <button
            key={id}
            ref={(element) => { buttonRefs.current[id] = element; }}
            type="button"
            role="menuitem"
            aria-haspopup="menu"
            aria-expanded={openMenu === id}
            className={"menubar__item" + (openMenu === id ? " menubar__item--open" : "")}
            onClick={() => { if (openMenu === id) closeMenu(); else showMenu(id); }}
            onPointerEnter={() => { if (openMenu !== null && openMenu !== id) showMenu(id); }}
          >
            {t(MENU_KEYS[id])}
          </button>
        ))}
      </div>
      <LanguageMenu />
      <input
        ref={assetInputRef}
        type="file"
        accept={ACCEPT}
        multiple
        className="sr-only"
        aria-label={t("menu-asset-file")}
        onChange={(event) => {
          const selected = event.target.files === null ? [] : Array.from(event.target.files);
          event.target.value = "";
          void importAssets(selected);
        }}
      />
      <input
        ref={associateInputRef}
        type="file"
        accept={ACCEPT}
        multiple
        className="sr-only"
        aria-label={t("menu-associate-file")}
        onChange={(event) => {
          const selected = event.target.files === null ? [] : Array.from(event.target.files);
          event.target.value = "";
          void associateAssets(selected);
        }}
      />
      <input
        ref={profileInputRef}
        type="file"
        accept=".toml,text/plain"
        className="sr-only"
        aria-label={t("menu-profile-file")}
        onChange={(event) => {
          const file = event.target.files?.[0];
          event.target.value = "";
          void importProfile(file);
        }}
      />
      <input
        ref={archiveInputRef}
        type="file"
        accept=".json,application/json"
        className="sr-only"
        aria-label={t("menu-session-file")}
        onChange={(event) => {
          const file = event.target.files?.[0];
          event.target.value = "";
          void importArchive(file);
        }}
      />
      {openMenu !== null && position !== null && (
        <div
          ref={menuRef}
          className="menu-popup"
          role="menu"
          aria-label={t(MENU_KEYS[openMenu])}
          style={{ left: position.left, top: position.top }}
        >
          {renderMenu()}
        </div>
      )}
    </div>
  );
}