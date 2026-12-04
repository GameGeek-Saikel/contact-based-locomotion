import { MOUSE } from "three";
import { describe, expect, it } from "vitest";
import { PREVIEW_MOUSE_BUTTONS, PREVIEW_SCREEN_SPACE_PANNING } from "../core/render/cameraControls";

describe("preview camera mouse mapping", () => {
  it("orbits with the left button, pans with the middle, and keeps wheel dolly", () => {
    expect(PREVIEW_MOUSE_BUTTONS.LEFT).toBe(MOUSE.ROTATE);
    expect(PREVIEW_MOUSE_BUTTONS.MIDDLE).toBe(MOUSE.PAN);
    expect(PREVIEW_MOUSE_BUTTONS.RIGHT).toBe(MOUSE.PAN);
    // Screen-space pan changes the camera's local up as well, so middle drag can change height.
    expect(PREVIEW_SCREEN_SPACE_PANNING).toBe(true);
  });
});
