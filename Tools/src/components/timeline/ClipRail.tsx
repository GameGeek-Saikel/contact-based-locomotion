import { useEffect, useId, useMemo, useRef, useState } from "react";
import type { KeyboardEvent as ReactKeyboardEvent } from "react";
import { isDemoClip } from "../../core/assets/demoClips";
import { formatNumber } from "../../lib/format";
import type { ClipInfo } from "../../types/asset";
import { switchTimelineClip } from "./switchClip";
import { FilterIcon, SearchIcon } from "./timelineIcons";
import { useT } from "../../i18n/react";

export interface ClipRailProps {
  clips: ClipInfo[];
  currentName: string | null;
  disabled: boolean;
  disabledReason: string | null;
}

/**
 * Leftmost animation column.
 *
 * The list replaces the former toolbar dropdown: every clip stays visible while the designer
 * scrubs, and search narrows the list without opening a popup. The filter button opens the
 * demo-only switch and the visible clip count.
 */
export function ClipRail(props: ClipRailProps): React.JSX.Element {
  const t = useT();
  const { clips, currentName, disabled, disabledReason } = props;
  const [query, setQuery] = useState("");
  const [onlyDemo, setOnlyDemo] = useState(true);
  const [filterOpen, setFilterOpen] = useState(false);
  const listRef = useRef<HTMLDivElement>(null);
  const toolsRef = useRef<HTMLDivElement>(null);
  const filterButtonRef = useRef<HTMLButtonElement>(null);
  const filterId = useId();

  const demoCount = useMemo(() => clips.filter((clip) => isDemoClip(clip.name)).length, [clips]);
  const demoFilterActive = onlyDemo && demoCount > 0;
  const filtered = useMemo(() => {
    const term = query.trim().toLowerCase();
    return clips.filter((clip) => {
      if (demoFilterActive && !isDemoClip(clip.name)) return false;
      return term.length === 0 || clip.name.toLowerCase().includes(term);
    });
  }, [clips, query, demoFilterActive]);

  // Keep the active clip visible when another surface switches it (session load, A/D keys).
  useEffect(() => {
    const selected = listRef.current?.querySelector<HTMLElement>('[aria-selected="true"]');
    selected?.scrollIntoView({ block: "nearest" });
  }, [currentName, demoFilterActive]);

  // The filter popover closes on an outside pointer press or Escape.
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

  const onListKeyDown = (event: ReactKeyboardEvent<HTMLDivElement>): void => {
    const key = event.key;
    if (key !== "ArrowDown" && key !== "ArrowUp" && key !== "Home" && key !== "End") return;
    const options = Array.from(event.currentTarget.querySelectorAll<HTMLButtonElement>('[role="option"]'));
    if (options.length === 0) return;
    const active = options.indexOf(document.activeElement as HTMLButtonElement);
    const last = options.length - 1;
    let next = active < 0 ? 0 : active;
    if (key === "ArrowDown") next = active < 0 ? 0 : Math.min(last, active + 1);
    else if (key === "ArrowUp") next = Math.max(0, active - 1);
    else if (key === "Home") next = 0;
    else next = last;
    event.preventDefault();
    options[next]?.focus();
  };

  return (
    <aside className="timeline__rail" aria-label={t("timeline-rail-label")}>
      <div ref={toolsRef} className="timeline__rail-tools">
        <label className="timeline__rail-search">
          <span className="timeline__rail-search-icon" aria-hidden="true">
            <SearchIcon />
          </span>
          <input
            type="search"
            className="timeline__rail-search-input"
            value={query}
            placeholder={t("timeline-rail-search-placeholder")}
            aria-label={t("timeline-rail-search-label")}
            autoComplete="off"
            spellCheck={false}
            disabled={disabled}
            onChange={(event) => setQuery(event.target.value)}
          />
        </label>
        <button
          ref={filterButtonRef}
          type="button"
          className="timeline__rail-filter-btn"
          aria-label={t("timeline-rail-filter-label")}
          aria-expanded={filterOpen}
          aria-controls={filterOpen ? filterId : undefined}
          title={t("timeline-rail-filter-title", { shown: filtered.length, total: clips.length })}
          onClick={() => setFilterOpen((open) => !open)}
        >
          <FilterIcon />
        </button>
        {filterOpen && (
          <div id={filterId} className="timeline__rail-filter" role="group" aria-label={t("timeline-rail-filter-group")}>
            <label className="timeline__rail-filter-demo">
              <input
                type="checkbox"
                checked={demoFilterActive}
                disabled={disabled || demoCount === 0}
                onChange={(event) => setOnlyDemo(event.target.checked)}
              />
              {t("timeline-rail-demo-only")}
              <span className="timeline__rail-filter-demo-count">{demoCount}</span>
            </label>
            <p className="timeline__rail-filter-count mono">
              {t("timeline-rail-showing", { shown: filtered.length, total: clips.length })}
            </p>
          </div>
        )}
      </div>
      <div
        ref={listRef}
        className="timeline__rail-list"
        role="listbox"
        aria-label={t("timeline-rail-list-label")}
        onKeyDown={onListKeyDown}
      >
        {filtered.length === 0 ? (
          <p className="timeline__rail-empty">
            {disabledReason ?? t(clips.length === 0 ? "timeline-rail-empty-no-clips" : "timeline-rail-empty-no-match")}
          </p>
        ) : (
          filtered.map((clip) => {
            return (
              <button
                key={clip.name}
                type="button"
                role="option"
                aria-selected={clip.name === currentName}
                className="timeline__rail-item"
                title={
                  clip.source === undefined
                    ? t("timeline-clip-summary", {
                        name: clip.name,
                        duration: formatNumber(clip.duration, 2),
                        count: clip.trackCount,
                      })
                    : t("timeline-clip-summary-source", {
                        name: clip.name,
                        duration: formatNumber(clip.duration, 2),
                        count: clip.trackCount,
                        source: clip.source,
                      })
                }
                disabled={disabled}
                onClick={() => switchTimelineClip(clip)}
              >
                <span className="timeline__rail-item-name">{clip.name}</span>
                <span className="timeline__rail-item-meta mono">{formatNumber(clip.duration, 2)} s</span>
              </button>
            );
          })
        )}
      </div>
    </aside>
  );
}
