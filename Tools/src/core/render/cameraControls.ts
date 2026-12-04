import { MOUSE } from "three";

/**
 * OrbitControls mouse mapping for the preview.
 *
 * Left drag orbits, middle drag pans the camera, and the wheel dollies. Middle dolly was
 * redundant with the wheel, so it now supplies the missing screen-plane camera movement. Right drag
 * keeps the same pan so the gesture also works with a two-button mouse.
 */
export const PREVIEW_MOUSE_BUTTONS = {
  LEFT: MOUSE.ROTATE,
  MIDDLE: MOUSE.PAN,
  RIGHT: MOUSE.PAN,
} as const;

/**
 * Pan in the camera's screen plane.
 *
 * Screen-space panning moves the camera and target along the camera's local up as well as
 * sideways, so a middle drag can raise or lower the viewpoint. Ground-plane panning would lock
 * the camera height and only slide it over the floor.
 */
export const PREVIEW_SCREEN_SPACE_PANNING = true;
