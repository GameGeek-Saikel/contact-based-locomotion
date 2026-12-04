/** Target size of the WebGL drawing buffer, in device pixels. */
export interface RenderSize {
  readonly width: number;
  readonly height: number;
  readonly pixelRatio: number;
}

/**
 * Defers drawing-buffer resizes to the start of a rendered frame.
 *
 * A ResizeObserver callback runs after the animation-frame callbacks but before the paint.
 * Resizing the buffer there clears a canvas that was just drawn, so every resize step during a
 * splitter drag would composite as a black frame. This scheduler records the request cheaply and
 * applies it in `beginFrame`, immediately before the renderer clears and redraws.
 */
export class FrameResize {
  private applied: RenderSize | null = null;
  private pending = true;

  /**
   * @param read Measures the current size, or returns null when the container has no drawable area.
   * @param write Applies a measured size to the renderer and the camera.
   */
  constructor(
    private readonly read: () => RenderSize | null,
    private readonly write: (size: RenderSize) => void,
  ) {}

  /** Record that the container changed size. Safe to call at any time. */
  request(): void {
    this.pending = true;
  }

  /** Apply a pending size. Call once per frame, immediately before rendering. */
  beginFrame(): boolean {
    if (!this.pending) return false;
    this.pending = false;
    const next = this.read();
    if (next === null) return false;
    const applied = this.applied;
    if (
      applied !== null &&
      applied.width === next.width &&
      applied.height === next.height &&
      applied.pixelRatio === next.pixelRatio
    ) {
      return false;
    }
    this.applied = next;
    this.write(next);
    return true;
  }

  /** Size last handed to the renderer, or null before the first apply. */
  getAppliedSize(): RenderSize | null {
    return this.applied;
  }
}
