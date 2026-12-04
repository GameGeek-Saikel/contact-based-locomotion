import { useEffect, useId, useMemo, useRef, useState } from "react";
import { useStudioStore } from "../../state/studioStore";
import { isDemoClip } from "../../core/assets/demoClips";
import { cancelParameterGeneration, generateAnimationParameters } from "../../core/generate/runner";
import { formatNumber } from "../../lib/format";
import type { ClipInfo } from "../../types/asset";
import { useT } from "../../i18n/react";
import { ProgressBar } from "../common/ProgressBar";
import { FilterIcon, SearchIcon } from "../timeline/timelineIcons";
import "./DebugPanel.css";

/** Stable empty list so the clip selector keeps one reference while no asset is loaded. */
const NO_CLIPS: readonly ClipInfo[] = [];

/**
 * Generation tab: choose clips, then generate their profile parameters.
 *
 * The table lists every clip in the loaded asset, including clips that have no profile row yet.
 * It mirrors the export scope (search, demo and selected filters, select-all) but shows the clip
 * duration instead of a contact count because generation has not run yet.
 */
export function GenerateTab(): React.JSX.Element {
  const t = useT();
  const clips = useStudioStore((state) => state.asset.meta?.clips) ?? NO_CLIPS;
  const hasAsset = useStudioStore((state) => state.asset.meta !== null);
  const selection = useStudioStore((state) => state.generateSelection);
  const toggleGenerateClip = useStudioStore((state) => state.toggleGenerateClip);
  const generation = useStudioStore((state) => state.generation);
  const [query, setQuery] = useState("");
  const [onlyDemo, setOnlyDemo] = useState(true);
  const [onlySelected, setOnlySelected] = useState(false);
  const [filterOpen, setFilterOpen] = useState(false);
  const toolsRef = useRef<HTMLDivElement | null>(null);
  const filterButtonRef = useRef<HTMLButtonElement | null>(null);
  const filterId = useId();

  const generating = generation.status === "running";
  const demoCount = useMemo(
    () => clips.filter((clip) => isDemoClip(clip.name)).length,
    [clips],
  );
  const demoFilterActive = onlyDemo && demoCount > 0;
  const filteredClips = useMemo(() => {
    const term = query.trim().toLowerCase();
    return clips.filter((clip) => {
      if (demoFilterActive && !isDemoClip(clip.name)) return false;
      if (onlySelected && !selection.includes(clip.name)) return false;
      return term.length === 0 || clip.name.toLowerCase().includes(term);
    });
  }, [clips, query, demoFilterActive, onlySelected, selection]);
  const allVisibleSelected = filteredClips.length > 0
    && filteredClips.every((clip) => selection.includes(clip.name));

  useEffect(() => {
    if (!filterOpen) return;
    const onPointerDown = (event: PointerEvent): void => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (toolsRef.current?.contains(target) === true) return;
      setFilterOpen(false);
    };
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key !== "Escape") return;
      setFilterOpen(false);
      filterButtonRef.current?.focus();
    };
    document.addEventListener("pointerdown", onPointerDown);
    document.addEventListener("keydown", onKeyDown);
    return () => {
      document.removeEventListener("pointerdown", onPointerDown);
      document.removeEventListener("keydown", onKeyDown);
    };
  }, [filterOpen]);

  const toggleVisibleSelection = (): void => {
    const store = useStudioStore.getState();
    const visible = new Set(filteredClips.map((clip) => clip.name));
    if (allVisibleSelected) {
      store.setGenerateSelection(selection.filter((name) => !visible.has(name)));
      return;
    }
    const next = [...selection];
    for (const name of visible) {
      if (!next.includes(name)) next.push(name);
    }
    store.setGenerateSelection(next);
  };

  const progressTotal = generation.total;
  const progressValue = progressTotal > 0 ? generation.completed / progressTotal : 0;
  const canGenerate = !generating && selection.length > 0;

  const onPrimary = (): void => {
    if (generating) {
      cancelParameterGeneration();
      return;
    }
    if (selection.length === 0) return;
    void generateAnimationParameters(selection);
  };

  return (
    <div className="dbg-tab dbg-generate">
      <div className="dbg-gen-scope" aria-label={t("generate-ui-scope-label")}>
        <div ref={toolsRef} className="dbg-gen-tools">
          <label className="dbg-gen-search">
            <span className="dbg-gen-search-icon" aria-hidden="true">
              <SearchIcon />
            </span>
            <input
              type="search"
              className="dbg-gen-search-input"
              value={query}
              placeholder={t("generate-ui-search-placeholder")}
              aria-label={t("generate-ui-search-label")}
              autoComplete="off"
              spellCheck={false}
              disabled={generating}
              onChange={(event) => setQuery(event.target.value)}
            />
          </label>
          <button
            ref={filterButtonRef}
            type="button"
            className="dbg-gen-filter-btn"
            aria-label={t("generate-ui-filter-label")}
            aria-expanded={filterOpen}
            aria-controls={filterOpen ? filterId : undefined}
            title={t("generate-ui-filter-title", { visible: filteredClips.length, total: clips.length })}
            disabled={generating}
            onClick={() => setFilterOpen((open) => !open)}
          >
            <FilterIcon />
          </button>
          {filterOpen && (
            <div id={filterId} className="dbg-gen-filter" role="group" aria-label={t("generate-ui-filter-group")}>
              <label className="dbg-gen-filter-option">
                <input
                  type="checkbox"
                  checked={demoFilterActive}
                  disabled={generating || demoCount === 0}
                  onChange={(event) => setOnlyDemo(event.target.checked)}
                />
                {t("generate-ui-only-demo", { count: demoCount })}
              </label>
              <label className="dbg-gen-filter-option">
                <input
                  type="checkbox"
                  checked={onlySelected}
                  disabled={generating}
                  onChange={(event) => setOnlySelected(event.target.checked)}
                />
                {t("generate-ui-only-selected", { count: selection.length })}
              </label>
              <p className="dbg-gen-filter-summary mono">
                {t("generate-ui-filter-summary", { visible: filteredClips.length, total: clips.length })}
              </p>
            </div>
          )}
        </div>
        <div className="dbg-gen-head">
          <span className="dbg-gen-head-cell dbg-gen-head-cell--check">
            <input
              type="checkbox"
              className="dbg-gen-check"
              checked={allVisibleSelected}
              disabled={generating || filteredClips.length === 0}
              aria-label={t("generate-ui-select-all-label")}
              title={t("generate-ui-select-all-title")}
              onChange={toggleVisibleSelection}
            />
          </span>
          <span className="dbg-gen-head-cell">{t("generate-ui-column-name")}</span>
          <span className="dbg-gen-head-cell dbg-gen-head-cell--time">{t("generate-ui-column-time")}</span>
        </div>
        {clips.length === 0 ? (
          <p className="dbg-note">{hasAsset ? t("generate-ui-no-clips") : t("generate-ui-no-asset")}</p>
        ) : filteredClips.length === 0 ? (
          <p className="dbg-note">{t("generate-ui-no-match")}</p>
        ) : (
          <ul className="dbg-gen-list">
            {filteredClips.map((clip) => (
              <li key={clip.name}>
                <label className="dbg-gen-row">
                  <span className="dbg-gen-cell dbg-gen-cell--check">
                    <input
                      type="checkbox"
                      className="dbg-gen-check"
                      checked={selection.includes(clip.name)}
                      disabled={generating}
                      aria-label={t("generate-ui-select-clip", { name: clip.name })}
                      onChange={() => toggleGenerateClip(clip.name)}
                    />
                  </span>
                  <span className="dbg-gen-cell dbg-gen-name" title={clip.name}>{clip.name}</span>
                  <span
                    className="dbg-gen-cell dbg-gen-cell--time mono"
                    title={t("generate-ui-clip-tracks", { name: clip.name, count: clip.trackCount })}
                  >
                    {formatNumber(clip.duration, 2)} s
                  </span>
                </label>
              </li>
            ))}
          </ul>
        )}
      </div>

      <div className="dbg-gen-footer">
        {generating && (
          <ProgressBar
            value={progressValue}
            label={generation.currentAnimId === null ? t("generate-ui-preparing") : t("generate-ui-computing", { name: generation.currentAnimId })}
            valueText={generation.completed + " / " + progressTotal}
            tone="accent"
            compact
          />
        )}
        <button
          type="button"
          className="btn btn--accent dbg-gen-action"
          disabled={generating ? false : !canGenerate}
          title={
            generating
              ? t("generate-ui-action-cancel-hint")
              : selection.length === 0
                ? t("generate-ui-action-empty-hint")
                : t("generate-ui-action-run-hint")
          }
          onClick={onPrimary}
        >
          {generating ? t("generate-ui-cancel") : t("generate-ui-run")}
        </button>
      </div>
    </div>
  );
}
