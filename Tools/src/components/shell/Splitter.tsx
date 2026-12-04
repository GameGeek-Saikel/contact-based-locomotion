import { useCallback, useRef, useState } from "react";

interface SplitterProps {
  orientation: "vertical" | "horizontal";
  label: string;
  /** Called with the pointer delta in pixels along the splitter axis. */
  onDrag: (delta: number) => void;
  /** Called when the splitter is nudged with the arrow keys. */
  onNudge?: (delta: number) => void;
}

/** Draggable panel divider. Arrow keys nudge it when it has focus. */
export function Splitter({ orientation, label, onDrag, onNudge }: SplitterProps): React.JSX.Element {
  const [dragging, setDragging] = useState(false);
  const last = useRef(0);

  const onPointerDown = useCallback((event: React.PointerEvent<HTMLDivElement>) => {
    event.currentTarget.setPointerCapture(event.pointerId);
    last.current = orientation === "vertical" ? event.clientX : event.clientY;
    setDragging(true);
  }, [orientation]);

  const onPointerMove = useCallback((event: React.PointerEvent<HTMLDivElement>) => {
    if (!dragging) return;
    const current = orientation === "vertical" ? event.clientX : event.clientY;
    const delta = current - last.current;
    last.current = current;
    if (delta !== 0) onDrag(delta);
  }, [dragging, onDrag, orientation]);

  const stop = useCallback((event: React.PointerEvent<HTMLDivElement>) => {
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    setDragging(false);
  }, []);

  return (
    <div
      role="separator"
      aria-orientation={orientation}
      aria-label={label}
      tabIndex={0}
      className={"splitter splitter--" + orientation}
      data-dragging={dragging}
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={stop}
      onPointerCancel={stop}
      onKeyDown={(event) => {
        const step = event.shiftKey ? 24 : 8;
        if (orientation === "vertical" && (event.key === "ArrowLeft" || event.key === "ArrowRight")) {
          event.preventDefault();
          onNudge?.(event.key === "ArrowLeft" ? -step : step);
        }
        if (orientation === "horizontal" && (event.key === "ArrowUp" || event.key === "ArrowDown")) {
          event.preventDefault();
          onNudge?.(event.key === "ArrowUp" ? -step : step);
        }
      }}
    />
  );
}
