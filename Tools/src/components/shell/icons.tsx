/** Small inline icon set. No icon font, no network fetch. */
export function ChevronLeftIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true">
      <path d="M10 3 5 8l5 5" fill="none" stroke="currentColor" strokeWidth="1.5" />
    </svg>
  );
}

export function ChevronRightIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true">
      <path d="M6 3l5 5-5 5" fill="none" stroke="currentColor" strokeWidth="1.5" />
    </svg>
  );
}

/** Pull-up affordance for the collapsed viewport debug dock. */
export function ChevronUpIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true">
      <path d="M3 10l5-5 5 5" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
    </svg>
  );
}

/** Collapse affordance for the expanded viewport debug dock. */
export function ChevronDownIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true">
      <path d="M3 6l5 5 5-5" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
    </svg>
  );
}

/** Two colored soles that identify the initial-contact decal preview. */
export function InitialContactDecalIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <ellipse cx="5.2" cy="8" rx="2.6" ry="5.6" transform="rotate(-9 5.2 8)" fill="var(--c-data-left)" />
      <ellipse cx="10.8" cy="8" rx="2.6" ry="5.6" transform="rotate(9 10.8 8)" fill="var(--c-data-right)" />
    </svg>
  );
}

/** Two sole paths that identify the foot trajectory preview. */
export function FootTrajectoryIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <path d="M2.5 12.5c2.2-.8 2.4-4.8 4-6.8 1.2-1.5 2.8-1.8 4.2-1.7" fill="none" stroke="var(--c-data-left)" strokeWidth="1.5" strokeLinecap="round" />
      <path d="M13.5 3.5c-2.2.8-2.4 4.8-4 6.8-1.2 1.5-2.8 1.8-4.2 1.7" fill="none" stroke="var(--c-data-right)" strokeWidth="1.5" strokeLinecap="round" />
    </svg>
  );
}

/** A red slip trail and the sole that left it. */
export function SlipTrajectoryIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <path d="M2.8 12.2c2.6-.4 3.6-2.8 5.2-4.6 1.2-1.4 2.7-2.2 5.2-2.6" fill="none" stroke="var(--c-data-penetration)" strokeWidth="1.5" strokeLinecap="round" strokeDasharray="1.6 1.4" />
      <ellipse cx="10.8" cy="11.2" rx="2.1" ry="3.1" transform="rotate(18 10.8 11.2)" fill="var(--c-data-penetration)" />
    </svg>
  );
}

/** A red body section below the floor line. */
export function FloorPenetrationIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <path d="M4 10a4 4 0 0 0 8 0z" fill="var(--c-data-penetration)" />
      <path d="M2 10h12" fill="none" stroke="currentColor" strokeWidth="1.3" strokeLinecap="round" />
    </svg>
  );
}

/** Two foot-colored impulse arrows that share one body-center anchor. */
export function DriveImpulseIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <path d="M8 12.2 12 4.4" fill="none" stroke="var(--c-data-left)" strokeWidth="1.5" strokeLinecap="round" />
      <path d="M8.6 4.4H12v3.2" fill="none" stroke="var(--c-data-left)" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
      <path d="M8 12.2 4 4.4" fill="none" stroke="var(--c-data-right)" strokeWidth="1.5" strokeLinecap="round" />
      <path d="M7.4 4.4H4v3.2" fill="none" stroke="var(--c-data-right)" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
      <circle cx="8" cy="12.2" r="1.1" fill="currentColor" opacity="0.7" />
    </svg>
  );
}

/** One body-speed arrow anchored at the model center. */
export function BodyVelocityIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <path d="M3 12.4 12.4 4.2" fill="none" stroke="var(--c-data-root)" strokeWidth="1.6" strokeLinecap="round" />
      <path d="M7.5 3.6h5v5" fill="none" stroke="var(--c-data-root)" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" />
      <circle cx="3" cy="12.4" r="1.4" fill="currentColor" opacity="0.75" />
    </svg>
  );
}

/** Overlapping original and current silhouettes for the ghost preview. */
export function OriginalAnimationIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <circle cx="6.2" cy="4.8" r="1.7" fill="var(--c-data-left)" opacity="0.55" />
      <path d="M3.4 13V9.8c0-1.5 1.3-2.8 2.8-2.8s2.8 1.3 2.8 2.8V13" fill="var(--c-data-left)" opacity="0.18" stroke="var(--c-data-left)" strokeWidth="1" />
      <circle cx="10.6" cy="5.8" r="1.4" fill="none" stroke="var(--c-data-left)" strokeWidth="1" strokeDasharray="1.4 1.2" />
      <path d="M8.4 13V10.5c0-1.2 1-2.2 2.2-2.2s2.2 1 2.2 2.2V13" fill="none" stroke="var(--c-data-left)" strokeWidth="1" strokeDasharray="1.4 1.2" />
    </svg>
  );
}

/** Generic debug preview panel icon: three sliders. */
export function DebugPreviewPanelIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <path d="M2.5 4h11M2.5 8h11M2.5 12h11" fill="none" stroke="currentColor" strokeWidth="1.2" opacity="0.55" />
      <circle cx="6" cy="4" r="1.8" fill="currentColor" />
      <circle cx="10.5" cy="8" r="1.8" fill="currentColor" />
      <circle cx="5" cy="12" r="1.8" fill="currentColor" />
    </svg>
  );
}

/** Disabled debug preview icon. */
export function DebugPreviewOffIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="18" height="18" aria-hidden="true">
      <circle cx="8" cy="8" r="5.2" fill="none" stroke="currentColor" strokeWidth="1.4" />
      <path d="M4.4 11.6 11.6 4.4" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" />
    </svg>
  );
}

/** Workspace mark: the original amber/slate split tile, rebuilt at header scale. */
export function BrandMark(): React.JSX.Element {
  return (
    <svg viewBox="0 0 44 44" width="42" height="42" aria-hidden="true" className="brand-mark">
      <defs>
        <clipPath id="brand-tile">
          <rect width="44" height="44" rx="10" />
        </clipPath>
      </defs>
      <g clipPath="url(#brand-tile)">
        <rect width="44" height="44" fill="#121a24" />
        <path d="M0 0h44L0 44z" fill="#f0b23c" />
        <path d="M44 44H2L44 2z" fill="#3a4c63" />
      </g>
      <rect x="0.5" y="0.5" width="43" height="43" rx="9.5" fill="none" stroke="rgba(255,255,255,0.12)" />
    </svg>
  );
}
/** Camera-angle reset: a circular arrow back to the default view angle. */
export function ResetAngleIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true">
      <path d="M13 8a5 5 0 1 1-1.6-3.7" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" />
      <path d="M13 2.5V5h-2.5" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
    </svg>
  );
}

/** Camera-distance reset: corner brackets back to the default framing distance. */
export function ResetDistanceIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true">
      <path d="M6 2.5H2.5V6M10 2.5h3.5V6M13.5 10v3.5H10M6 13.5H2.5V10" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
    </svg>
  );
}
/** Hamburger menu: three horizontal bars. */
export function MenuIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true">
      <path d="M2.5 4.5h11M2.5 8h11M2.5 11.5h11" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" />
    </svg>
  );
}
/** Analysis chart: one axis pair and one sampled curve, with no playhead clutter at icon size. */
export function AnalysisChartIcon(): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="16" height="16" aria-hidden="true">
      <path d="M2.5 2.75v10.75H13.25" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
      <path d="M4.6 11 7 8.1l2 1.25 3-4.1" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
    </svg>
  );
}

/** Ground grid density: a crosshatched square whose line count follows the current preset. */
export function GridIcon({ divisions = 3 }: { divisions?: number }): React.JSX.Element {
  const count = Math.max(1, Math.round(divisions));
  const lines = Array.from({ length: count - 1 }, (_, index) => 2.5 + ((index + 1) * 11) / count);
  return (
    <svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true">
      <rect x="2.5" y="2.5" width="11" height="11" rx="1" fill="none" stroke="currentColor" strokeWidth="1.5" />
      {lines.map((value) => (
        <g key={value}>
          <path d={"M" + value + " 2.5v11"} fill="none" stroke="currentColor" strokeWidth="1" opacity="0.75" />
          <path d={"M2.5 " + value + "h11"} fill="none" stroke="currentColor" strokeWidth="1" opacity="0.75" />
        </g>
      ))}
    </svg>
  );
}
