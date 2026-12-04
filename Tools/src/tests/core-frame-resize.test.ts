import { describe, expect, it, vi } from "vitest";
import { FrameResize } from "../core/render/frameResize";
import type { RenderSize } from "../core/render/frameResize";

/** Harness with a mutable measured size and a write spy. */
function createHarness(size: RenderSize | null) {
  let measured = size;
  const writes: RenderSize[] = [];
  const read = vi.fn(() => measured);
  const write = vi.fn((next: RenderSize) => { writes.push(next); });
  const resize = new FrameResize(read, write);
  return {
    resize,
    read,
    write,
    writes,
    measure(next: RenderSize | null): void { measured = next; },
  };
}

const SIZE_A: RenderSize = { width: 640, height: 480, pixelRatio: 1 };
const SIZE_B: RenderSize = { width: 800, height: 480, pixelRatio: 1 };

describe("frame resize scheduling", () => {
  it("applies the first measured size on the first frame", () => {
    const harness = createHarness(SIZE_A);
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A]);
    expect(harness.resize.getAppliedSize()).toEqual(SIZE_A);
  });

  it("defers a requested resize until the next frame starts", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure(SIZE_B);
    harness.resize.request();
    // Recording the request must not touch the drawing buffer: that clears it before the paint.
    expect(harness.read).toHaveBeenCalledTimes(1);
    expect(harness.writes).toEqual([SIZE_A]);
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A, SIZE_B]);
  });

  it("coalesces several requests into one write per frame", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure(SIZE_B);
    harness.resize.request();
    harness.resize.request();
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A, SIZE_B]);
    expect(harness.resize.beginFrame()).toBe(false);
    expect(harness.writes).toHaveLength(2);
  });

  it("skips writes when the measured size is unchanged", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(false);
    expect(harness.writes).toEqual([SIZE_A]);
  });

  it("keeps the last applied size while the container has no drawable area", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure(null);
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(false);
    expect(harness.writes).toEqual([SIZE_A]);
    expect(harness.resize.getAppliedSize()).toEqual(SIZE_A);
    harness.measure(SIZE_B);
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A, SIZE_B]);
  });

  it("reapplies after a pixel ratio change at the same layout size", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure({ ...SIZE_A, pixelRatio: 1.5 });
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes.at(-1)?.pixelRatio).toBe(1.5);
  });
});
