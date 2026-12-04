/** Inline timeline icons. No icon font, no network fetch. */

function IconFrame({ children }: { children: React.ReactNode }): React.JSX.Element {
  return (
    <svg viewBox="0 0 16 16" width="13" height="13" aria-hidden="true" focusable="false">
      {children}
    </svg>
  );
}

/** Play triangle. */
export function PlayIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M5 3.2v9.6L13 8 5 3.2Z" fill="currentColor" />
    </IconFrame>
  );
}

/** Pause bars. */
export function PauseIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <rect x="4.4" y="3.2" width="2.6" height="9.6" fill="currentColor" />
      <rect x="9" y="3.2" width="2.6" height="9.6" fill="currentColor" />
    </IconFrame>
  );
}

/** Step one frame backward. */
export function StepBackIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M12 3.4v9.2L5.2 8 12 3.4Z" fill="currentColor" />
      <rect x="3.2" y="3.4" width="1.5" height="9.2" fill="currentColor" />
    </IconFrame>
  );
}

/** Step one frame forward. */
export function StepForwardIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M4 3.4v9.2L10.8 8 4 3.4Z" fill="currentColor" />
      <rect x="11.3" y="3.4" width="1.5" height="9.2" fill="currentColor" />
    </IconFrame>
  );
}

/** Jump to the clip start. */
export function SkipStartIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M13 3.4v9.2L6.4 8 13 3.4Z" fill="currentColor" />
      <rect x="3.4" y="3.4" width="1.6" height="9.2" fill="currentColor" />
    </IconFrame>
  );
}

/** Jump to the clip end. */
export function SkipEndIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M3 3.4v9.2L9.6 8 3 3.4Z" fill="currentColor" />
      <rect x="11" y="3.4" width="1.6" height="9.2" fill="currentColor" />
    </IconFrame>
  );
}

/** Reverse play direction: two arrows pointing back. */
export function ReverseIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M8 3.6 3.6 8 8 12.4V3.6Z" fill="currentColor" />
      <path d="M13.6 3.6 9.2 8l4.4 4.4V3.6Z" fill="currentColor" opacity="0.45" />
    </IconFrame>
  );
}

/** Magnifier for the clip search field. */
export function SearchIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <circle cx="7" cy="7" r="3.7" fill="none" stroke="currentColor" strokeWidth="1.4" />
      <path d="m9.9 9.9 3.1 3.1" fill="none" stroke="currentColor" strokeWidth="1.4" />
    </IconFrame>
  );
}

/** Gauge for the playback speed trigger. */
export function SpeedIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path
        d="M2.8 11.4a5.6 5.6 0 1 1 10.4 0"
        fill="none"
        stroke="currentColor"
        strokeWidth="1.3"
        strokeLinecap="round"
      />
      <path d="m8 9.2 2.6-3.4" fill="none" stroke="currentColor" strokeWidth="1.3" strokeLinecap="round" />
      <circle cx="8" cy="9.4" r="1.1" fill="currentColor" />
    </IconFrame>
  );
}


/** Funnel for the animation filter popover. */
export function FilterIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path
        d="M2.6 3.2h10.8L9.2 7.8v4.4L6.8 13.6V7.8L2.6 3.2Z"
        fill="none"
        stroke="currentColor"
        strokeWidth="1.3"
        strokeLinejoin="round"
      />
    </IconFrame>
  );
}

/** Single pass: one forward arrow. */
export function OnceIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M3.6 8h7.6M8.2 4.8 11.4 8l-3.2 3.2" fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
    </IconFrame>
  );
}

/** Loop playback: two arrows chasing around a circle. */
export function LoopIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M3.2 8a4.8 4.8 0 0 1 4.8-4.8h3.6" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" />
      <path d="m9.8 1.4 2.2 1.8-2.2 1.8" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round" />
      <path d="M12.8 8A4.8 4.8 0 0 1 8 12.8H4.4" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" />
      <path d="m6.2 14.6-2.2-1.8 2.2-1.8" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round" />
    </IconFrame>
  );
}

/** Ping-pong playback: two arrows pointing in opposite directions. */
export function PingPongIcon(): React.JSX.Element {
  return (
    <IconFrame>
      <path d="M2.6 5.6h8.2M8.6 3.2l2.4 2.4-2.4 2.4" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round" />
      <path d="M13.4 10.4H5.2M7.4 8l-2.4 2.4L7.4 12.8" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round" />
    </IconFrame>
  );
}
