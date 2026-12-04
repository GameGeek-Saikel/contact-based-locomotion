import { useCallback, useEffect, useRef, useState } from "react";
import type { MouseEvent, ReactNode } from "react";
import { createPortal } from "react-dom";
import "./FieldHint.css";

interface TipPosition {
  top: number;
  left: number;
  width: number;
}

/** Delay before a row hint appears, matching the info-tip button behavior. */
const HINT_DELAY_MS = 220;

export interface FieldHint {
  handlers: {
    onMouseEnter: (event: MouseEvent<HTMLElement>) => void;
    onMouseLeave: () => void;
  };
  /** Close the hint now, for example when the user starts dragging the value. */
  hide: () => void;
  portal: ReactNode;
}

/**
 * Hover hint for a whole field row. Replaces the per-row help button: pointing at the row
 * opens the same popover after a short delay and closes it when the pointer leaves.
 */
export function useFieldHint(text: string): FieldHint {
  const [position, setPosition] = useState<TipPosition | null>(null);
  const timer = useRef<number | null>(null);

  const clearTimer = useCallback((): void => {
    if (timer.current !== null) {
      window.clearTimeout(timer.current);
      timer.current = null;
    }
  }, []);

  const hide = useCallback((): void => {
    clearTimer();
    setPosition(null);
  }, [clearTimer]);

  const onMouseEnter = (event: MouseEvent<HTMLElement>): void => {
    if (text.length === 0) return;
    const element = event.currentTarget;
    // Do not cover the row while the user is typing in it.
    if (element.contains(document.activeElement)) return;
    clearTimer();
    timer.current = window.setTimeout(() => {
      timer.current = null;
      const rect = element.getBoundingClientRect();
      const width = Math.min(320, Math.max(200, rect.width));
      const left = Math.min(Math.max(8, rect.left + 8), window.innerWidth - width - 8);
      const preferredTop = rect.bottom + 4;
      const top = preferredTop + 76 > window.innerHeight
        ? Math.max(8, rect.top - 80)
        : preferredTop;
      setPosition({ top, left, width });
    }, HINT_DELAY_MS);
  };

  useEffect(() => {
    if (position === null) return;
    const close = (): void => setPosition(null);
    window.addEventListener("scroll", close, true);
    window.addEventListener("resize", close);
    return () => {
      window.removeEventListener("scroll", close, true);
      window.removeEventListener("resize", close);
    };
  }, [position]);

  useEffect(() => clearTimer, [clearTimer]);

  const portal = position === null
    ? null
    : createPortal(
      <div
        role="tooltip"
        className="ctl-tip-pop"
        style={{ top: position.top, left: position.left, width: position.width }}
      >
        {text}
      </div>,
      document.body,
    );

  return { handlers: { onMouseEnter, onMouseLeave: hide }, hide, portal };
}
