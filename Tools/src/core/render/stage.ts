import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { t } from "../../i18n";
import { PREVIEW_MOUSE_BUTTONS, PREVIEW_SCREEN_SPACE_PANNING } from "./cameraControls";
import { LineMaterial } from "three/addons/lines/LineMaterial.js";
import { LineSegments2 } from "three/addons/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/addons/lines/LineSegmentsGeometry.js";
import { clamp } from "../../lib/misc";
import type { CameraViewAxis, ModelBounds } from "./cameraFraming";
import { axisViewFraming, fitCamera, groundExtent, perspectiveDistanceForHalfHeight } from "./cameraFraming";
import { FrameResize } from "./frameResize";
import type { RenderSize } from "./frameResize";
import { BoneOverlay } from "./boneOverlay";
import { ModelAxes } from "./modelAxes";
import { NavigationGizmo } from "./navigationGizmo";
import { disposeWorldAxes, WorldAxes } from "./worldAxes";

/** Raised when WebGL 2 is not available; the viewport shows a readable fallback instead. */
export class WebglUnavailableError extends Error {
  constructor(message: string) {
    super(message);
    this.name = "WebglUnavailableError";
  }
}

/** Per-frame input handed to the runtime. */
export interface StageFrameInput {
  /** Wall time since the previous frame, clamped to protect against tab switches. */
  dt: number;
}

/** Callback the runtime installs; it runs before the stage renders. */
export type StageFrameHandler = (input: StageFrameInput) => void;

/** Stage options. */
export interface StageOptions {
  /** Called when the GPU context is lost; the runtime shows the fallback state. */
  onContextLost?: () => void;
}

/** Largest frame delta the simulation accepts; larger deltas come from throttled tabs. */
const MAX_FRAME_DT_S = 0.05;
/** Vertical field of view, degrees. */
const CAMERA_FOV_DEG = 50;
/** Highest device pixel ratio the renderer allocates; higher values cost more than they show. */
const MAX_PIXEL_RATIO = 2;
/** Lighting intensities restored when unlit rendering is off. */
const HEMI_INTENSITY = 1.15;
const SUN_INTENSITY = 2.6;
/** Flat ambient fill used for the unlit preview. */
const UNLIT_AMBIENT_INTENSITY = 2.2;

/**
 * Owns the single WebGL renderer, scene, cameras, lights, ground, and the render loop.
 *
 * The React viewport creates one stage per mount and never recreates it for state changes.
 * The runtime installs the frame handler; the stage only renders what the handler produced.
 */
export class ViewportStage {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly perspectiveCamera: THREE.PerspectiveCamera;
  readonly orthographicCamera: THREE.OrthographicCamera;

  private activeCamera: THREE.Camera;
  private controls: OrbitControls;
  private axisView: CameraViewAxis | null = null;
  private baseOrthographic = false;
  private orthoHalfHeight = 1;
  private viewAspect = 1;
  private readonly gizmo: NavigationGizmo;

  private readonly container: HTMLElement;
  private readonly resizeObserver: ResizeObserver;
  private readonly frameResize: FrameResize;
  private readonly groundGroup = new THREE.Group();
  private readonly shadowMesh: THREE.Mesh;
  private readonly shadowMaterial: THREE.ShadowMaterial;
  private readonly floorMesh: THREE.Mesh;
  private readonly floorMaterial: THREE.MeshStandardMaterial;
  private readonly hemiLight: THREE.HemisphereLight;
  private readonly ambientLight: THREE.AmbientLight;
  private readonly sunLight: THREE.DirectionalLight;
  private readonly sunTarget = new THREE.Object3D();
  private grid: THREE.Group | null = null;
  private axes: WorldAxes | null = null;
  private axesVisible = true;
  private modelAxes: ModelAxes | null = null;
  private modelAxesVisible = false;
  private modelAxesSize = 0;
  private gridVisible = true;
  private unlit = false;
  private bonesVisible = false;
  private skeleton: BoneOverlay | null = null;
  private frameHandler: StageFrameHandler | null = null;
  private postFrameHandler: (() => void) | null = null;
  private focusObject: THREE.Object3D | null = null;
  private cameraFollow = false;
  private readonly lastFollowFocus = new THREE.Vector3();
  private hasFollowFocus = false;
  private bounds: ModelBounds | null = null;
  private axisBounds: ModelBounds | null = null;
  private groundHeight = 0;
  private groundOffsetX = 0;
  private groundOffsetY = 0;
  private modelRadius = 1;
  private gridExtent = 0;
  private gridCellSizeM = 0.5;
  private travelExtent = 0;
  private requestedAxisSize = 0;
  private rafId = 0;
  private running = false;
  private disposed = false;
  private lastTimestamp: number | null = null;
  private dragSwitchCleanup: (() => void) | null = null;

  constructor(container: HTMLElement, options: StageOptions = {}) {
    this.container = container;
    this.perspectiveCamera = new THREE.PerspectiveCamera(CAMERA_FOV_DEG, 1, 0.01, 1000);
    this.perspectiveCamera.up.set(0, 0, 1);
    this.perspectiveCamera.position.set(3.2, -3.8, 2.1);
    this.orthographicCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.01, 1000);
    this.orthographicCamera.up.set(0, 0, 1);
    this.activeCamera = this.perspectiveCamera;

    const canvas = document.createElement("canvas");
    canvas.className = "viewport-canvas";
    try {
      this.renderer = new THREE.WebGLRenderer({
        canvas,
        antialias: true,
        powerPreference: "high-performance",
        alpha: false,
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      throw new WebglUnavailableError(t("viewport-renderer-unavailable", { message }));
    }
    this.renderer.setPixelRatio(Math.min(Math.max(window.devicePixelRatio || 1, 1), 2));
    this.renderer.shadowMap.enabled = true;
    // PCFSoftShadowMap was removed in three r187; VSM is the supported soft-shadow path.
    this.renderer.shadowMap.type = THREE.VSMShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    this.container.appendChild(canvas);

    this.scene.background = new THREE.Color("#0a0e13");

    this.hemiLight = new THREE.HemisphereLight(0x9fb4d1, 0x141a20, HEMI_INTENSITY);
    this.scene.add(this.hemiLight);
    this.ambientLight = new THREE.AmbientLight(0xffffff, 0);
    this.scene.add(this.ambientLight);
    this.sunLight = new THREE.DirectionalLight(0xfff1dd, SUN_INTENSITY);
    this.sunLight.castShadow = true;
    this.sunLight.shadow.mapSize.set(2048, 2048);
    this.sunLight.shadow.radius = 4;
    this.sunLight.shadow.blurSamples = 8;
    this.sunLight.shadow.bias = -0.0006;
    this.sunLight.shadow.normalBias = 0.02;
    this.scene.add(this.sunLight);
    this.scene.add(this.sunTarget);
    this.sunLight.target = this.sunTarget;

    this.floorMaterial = new THREE.MeshStandardMaterial({
      color: 0x1b2634,
      roughness: 0.94,
      metalness: 0,
      emissive: 0x0c141e,
      emissiveIntensity: 0.9,
    });
    this.floorMesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), this.floorMaterial);
    this.floorMesh.receiveShadow = true;
    this.floorMesh.renderOrder = 0;
    this.floorMesh.name = "ground-floor";
    this.groundGroup.add(this.floorMesh);

    this.shadowMaterial = new THREE.ShadowMaterial({ color: 0x000000, opacity: 0.5 });
    // Ground decals sit a fraction of a millimeter above the floor; the shadow catcher must not
    // write depth or it z-fights every footprint and support ring.
    this.shadowMaterial.depthWrite = false;
    const shadowGeometry = new THREE.PlaneGeometry(1, 1);
    this.shadowMesh = new THREE.Mesh(shadowGeometry, this.shadowMaterial);
    this.shadowMesh.position.z = 0.0015;
    this.shadowMesh.receiveShadow = true;
    this.shadowMesh.renderOrder = 2;
    this.shadowMesh.name = "ground-shadow";
    this.groundGroup.add(this.shadowMesh);
    this.groundGroup.position.z = this.groundHeight;
    this.scene.add(this.groundGroup);

    this.controls = new OrbitControls(this.perspectiveCamera, canvas);
    this.controls.mouseButtons.LEFT = PREVIEW_MOUSE_BUTTONS.LEFT;
    this.controls.mouseButtons.MIDDLE = PREVIEW_MOUSE_BUTTONS.MIDDLE;
    this.controls.mouseButtons.RIGHT = PREVIEW_MOUSE_BUTTONS.RIGHT;
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.screenSpacePanning = PREVIEW_SCREEN_SPACE_PANNING;
    this.controls.minDistance = 0.05;
    this.controls.maxDistance = 400;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.target.set(0, 0, 0.9);
    this.controls.update();

    // A normal left drag in an axis view returns to free perspective. OrbitControls has already
    // started the gesture with the orthographic camera; swapping the object keeps the drag alive.
    // A plain click is not a drag and leaves the axis view alone.
    const onPointerDown = (event: PointerEvent): void => {
      if (event.button !== 0 || this.axisView === null) return;
      this.dragSwitchCleanup?.();
      const startX = event.clientX;
      const startY = event.clientY;
      const cleanup = (): void => {
        window.removeEventListener("pointermove", onPointerMove);
        window.removeEventListener("pointerup", cleanup);
        window.removeEventListener("pointercancel", cleanup);
        if (this.dragSwitchCleanup === cleanup) this.dragSwitchCleanup = null;
      };
      const onPointerMove = (move: PointerEvent): void => {
        if (Math.hypot(move.clientX - startX, move.clientY - startY) < 4) return;
        cleanup();
        this.resumeFreeView();
      };
      window.addEventListener("pointermove", onPointerMove);
      window.addEventListener("pointerup", cleanup);
      window.addEventListener("pointercancel", cleanup);
      this.dragSwitchCleanup = cleanup;
    };
    canvas.addEventListener("pointerdown", onPointerDown, false);
    this.disposeHooks.push(() => canvas.removeEventListener("pointerdown", onPointerDown, false));

    // Middle-click starts the browser autoscroll on some platforms. OrbitControls uses the
    // pointer stream for panning, so suppressing the mouse default only removes the scroll cursor.
    const onMiddleMouseDown = (event: MouseEvent): void => {
      if (event.button === 1) event.preventDefault();
    };
    canvas.addEventListener("mousedown", onMiddleMouseDown, false);
    this.disposeHooks.push(() => canvas.removeEventListener("mousedown", onMiddleMouseDown, false));

    const onContextLost = (event: Event): void => {
      event.preventDefault();
      this.stop();
      options.onContextLost?.();
    };
    canvas.addEventListener("webglcontextlost", onContextLost, false);
    this.disposeHooks.push(() => canvas.removeEventListener("webglcontextlost", onContextLost, false));

    this.gizmo = new NavigationGizmo(container, {
      onAxis: (axis) => this.setAxisView(axis === "x" ? "front" : axis === "y" ? "left" : "top"),
    });

    // ResizeObserver fires after the frame callbacks but before the paint, so it must not touch
    // the drawing buffer itself. It only schedules the resize that tick applies before drawing.
    this.frameResize = new FrameResize(
      () => this.measureSize(),
      (size) => this.applySize(size),
    );
    this.resizeObserver = new ResizeObserver(() => this.frameResize.request());
    this.resizeObserver.observe(container);
    this.frameResize.beginFrame();
    this.updateEnvironment();
  }

  /** Cleanup hooks registered during construction. */
  private readonly disposeHooks: Array<() => void> = [];

  /** Active camera; the gizmo and the axis arrows read its orientation. */
  get camera(): THREE.Camera {
    return this.activeCamera;
  }

  /** Install the per-frame callback. Only one runtime exists per stage. */
  setFrameHandler(handler: StageFrameHandler | null): void {
    this.frameHandler = handler;
  }

  /** Install a callback that runs after the camera settles and before the draw. */
  setPostFrameHandler(handler: (() => void) | null): void {
    this.postFrameHandler = handler;
  }

  /** The object the shadow frustum follows, usually the character holder. */
  setFocusObject(object: THREE.Object3D | null): void {
    this.focusObject = object;
    this.axisBounds = null;
    this.hasFollowFocus = false;
    if (this.bonesVisible) this.refreshSkeleton();
  }

  /**
   * Keep the camera on the moving character without changing the user's angle or distance.
   *
   * The fixed-ground CBL preview translates the character instead of scrolling the floor, so the
   * camera has to carry the same delta or the character leaves the frame.
   */
  setCameraFollow(enabled: boolean): void {
    if (enabled === this.cameraFollow) return;
    this.cameraFollow = enabled;
    this.hasFollowFocus = false;
  }

  /**
   * Drop the follow baseline so the next frame does not apply a teleport delta.
   *
   * A camera reset or a model refit moves the camera in one step; the next frame must not apply
   * the focus delta again on top of the new framing.
   */
  resetCameraFollowBaseline(): void {
    this.hasFollowFocus = false;
  }

  /** True once the loop is running. */
  isRunning(): boolean {
    return this.running;
  }

  start(): void {
    if (this.running || this.disposed) return;
    this.running = true;
    this.lastTimestamp = null;
    this.rafId = requestAnimationFrame(this.tick);
  }

  stop(): void {
    this.running = false;
    if (this.rafId !== 0) {
      cancelAnimationFrame(this.rafId);
      this.rafId = 0;
    }
  }

  /**
   * Update the model bounds, grid, and shadow frustum. A live settings edit keeps the camera
   * where the designer put it, so the change is visible instead of being reframed away.
   */
  setModelBounds(bounds: ModelBounds | null, refit = true): void {
    this.bounds = bounds;
    this.axisBounds = null;
    this.modelRadius = bounds === null ? 1 : Math.max(0.5, Math.hypot(bounds.size[0], bounds.size[1], bounds.size[2]) * 0.5);
    this.updateEnvironment();
    if (refit) this.fit();
  }

  /** Grow the ground grid and shadow plane so a travelling clip stays inside, meters. */
  setTravelExtent(extent: number): void {
    const next = Math.max(0, extent);
    if (Math.abs(next - this.travelExtent) < 0.5) return;
    this.travelExtent = next;
    this.updateEnvironment();
  }

  /** Set the ground grid cell size in meters. */
  setGridCellSize(meters: number): void {
    if (!Number.isFinite(meters)) return;
    const next = clamp(meters, 0.05, 10);
    if (Math.abs(next - this.gridCellSizeM) < 1e-9) return;
    this.gridCellSizeM = next;
    const extent = Math.max(groundExtent(this.bounds), this.travelExtent);
    this.gridExtent = extent;
    this.rebuildGrid(extent);
  }

  /** Show or hide the world-origin reference axes. */
  setAxesVisible(visible: boolean): void {
    if (visible === this.axesVisible) return;
    this.axesVisible = visible;
    if (this.axes !== null) this.axes.visible = visible;
  }

  /** Show or hide the ground grid. */
  setGridVisible(visible: boolean): void {
    if (visible === this.gridVisible) return;
    this.gridVisible = visible;
    if (this.grid !== null) this.grid.visible = visible;
  }

  /** Flat unlit shading for model inspection. */
  setUnlit(enabled: boolean): void {
    if (enabled === this.unlit) return;
    this.unlit = enabled;
    this.hemiLight.intensity = enabled ? 0 : HEMI_INTENSITY;
    this.sunLight.intensity = enabled ? 0 : SUN_INTENSITY;
    this.sunLight.castShadow = !enabled;
    this.ambientLight.intensity = enabled ? UNLIT_AMBIENT_INTENSITY : 0;
    this.shadowMesh.visible = !enabled;
  }

  /** Show or hide the character skeleton. */
  setBonesVisible(visible: boolean): void {
    if (visible === this.bonesVisible) return;
    this.bonesVisible = visible;
    this.refreshSkeleton();
  }

  /** Rebuild the skeleton helper after the asset or focus object changes. */
  refreshSkeleton(): void {
    this.disposeSkeleton();
    if (!this.bonesVisible || this.focusObject === null) return;
    const overlay = new BoneOverlay(this.focusObject);
    this.scene.add(overlay);
    this.skeleton = overlay;
  }

  private disposeSkeleton(): void {
    if (this.skeleton === null) return;
    this.skeleton.dispose();
    this.skeleton = null;
  }

  /** Show or hide the model-center direction axes. */
  setModelAxesVisible(visible: boolean): void {
    if (visible === this.modelAxesVisible) return;
    this.modelAxesVisible = visible;
    this.refreshModelAxes();
  }

  /** Place the ground plane and grid at a world height, meters. */
  setGroundHeight(height: number): void {
    if (height === this.groundHeight) return;
    this.groundHeight = height;
    this.groundGroup.position.z = height;
    if (this.axes !== null) this.axes.position.z = height + 0.004;
  }

  /**
   * Recenter the ground plane and grid in world XY, meters.
   *
   * The fixed-ground preview translates the character, so the ground group follows it on whole
   * meters. Every grid step divides one meter, so a whole-meter shift moves the same lattice and
   * leaves the world axes and debug overlays untouched.
   */
  setGroundOffset(x: number, y: number): void {
    const nextX = Number.isFinite(x) ? x : 0;
    const nextY = Number.isFinite(y) ? y : 0;
    if (nextX === this.groundOffsetX && nextY === this.groundOffsetY) return;
    this.groundOffsetX = nextX;
    this.groundOffsetY = nextY;
    this.groundGroup.position.set(nextX, nextY, this.groundHeight);
  }

  /** Current ground-group recenter offset, meters. Exposed for diagnostics and tests. */
  getGroundOffset(): [number, number] {
    return [this.groundOffsetX, this.groundOffsetY];
  }

  /** Frame the current model in the active projection. */
  fit(): void {
    this.hasFollowFocus = false;
    if (this.axisView !== null) {
      this.applyAxisView(this.axisView);
      return;
    }
    const framing = fitCamera(this.bounds, this.perspectiveCamera.fov, this.perspectiveCamera.aspect);
    if (this.baseOrthographic) this.applyOrthoFraming(framing);
    else this.applyFraming(framing);
  }

  /** Restore the default view in the active projection. */
  reset(): void {
    this.hasFollowFocus = false;
    this.axisView = null;
    this.gizmo.setActiveAxis(null);
    const framing = fitCamera(this.bounds, this.perspectiveCamera.fov, this.perspectiveCamera.aspect);
    if (this.baseOrthographic) this.applyOrthoFraming(framing);
    else this.applyFraming(framing);
  }

  /** Restore the default viewing angle while keeping the current distance or scale. */
  resetAngle(): void {
    if (this.axisView !== null) this.resumeFreeView();
    const target = this.controls.target.clone();
    const direction = this.defaultFraming().direction;
    if (this.baseOrthographic) {
      const halfHeight = this.orthoHalfHeight / Math.max(0.01, this.orthographicCamera.zoom);
      this.enterFreeOrthographic(target, direction, halfHeight);
      return;
    }
    const distance = Math.max(0.05, this.perspectiveCamera.position.distanceTo(target));
    this.placePerspective(target, direction, distance);
  }

  /** Restore the default viewing distance while keeping the current angle. */
  resetDistance(): void {
    if (this.axisView !== null) this.resumeFreeView();
    const target = this.controls.target.clone();
    const framing = this.defaultFraming();
    const direction = (this.activeCamera === this.orthographicCamera
      ? this.orthographicCamera.position.clone()
      : this.perspectiveCamera.position.clone()).sub(target);
    if (direction.lengthSq() < 1e-12) direction.copy(framing.direction);
    else direction.normalize();
    if (this.baseOrthographic) {
      const halfHeight = framing.distance * Math.tan((this.perspectiveCamera.fov * Math.PI) / 360);
      this.enterFreeOrthographic(target, direction, halfHeight);
      return;
    }
    this.placePerspective(target, direction, framing.distance);
  }

  /** Switch to one orthographic axis view. */
  setAxisView(axis: CameraViewAxis): void {
    this.axisView = axis;
    this.applyAxisView(axis);
    this.gizmo.setActiveAxis(axis === "front" ? "x" : axis === "left" ? "y" : "z");
  }

  /** Toggle the free camera projection while keeping the current framing. */
  setOrthographicView(enabled: boolean): void {
    if (enabled === this.baseOrthographic) return;
    this.baseOrthographic = enabled;
    if (enabled) {
      if (this.activeCamera === this.orthographicCamera) {
        // An axis snap is already orthographic; keep its direction and scale as the free view.
        this.axisView = null;
        this.gizmo.setActiveAxis(null);
        return;
      }
      const target = this.controls.target.clone();
      const direction = this.perspectiveCamera.position.clone().sub(target);
      const distance = this.perspectiveCamera.position.distanceTo(target);
      if (direction.lengthSq() < 1e-12) direction.set(1, 1, 1);
      direction.normalize();
      const halfHeight = Math.max(0.05, distance * Math.tan((this.perspectiveCamera.fov * Math.PI) / 360));
      this.enterFreeOrthographic(target, direction, halfHeight);
      return;
    }
    if (this.activeCamera === this.perspectiveCamera) {
      this.axisView = null;
      this.gizmo.setActiveAxis(null);
      return;
    }
    const target = this.controls.target.clone();
    const direction = this.orthographicCamera.position.clone().sub(target);
    if (direction.lengthSq() < 1e-12) direction.set(1, 1, 1);
    direction.normalize();
    const halfHeight = this.orthoHalfHeight / Math.max(0.01, this.orthographicCamera.zoom);
    this.placePerspective(target, direction, perspectiveDistanceForHalfHeight(halfHeight, this.perspectiveCamera.fov));
  }

  /** Current bound height, used by the runtime to size marker geometry. */
  getModelHeight(): number | null {
    return this.bounds === null ? null : this.bounds.size[2];
  }

  /** World position of the model center, the same anchor the model-direction axes use. */
  getModelCenter(): [number, number, number] | null {
    if (this.focusObject === null) return null;
    this.focusObject.getWorldPosition(this.tmpFocus);
    const center = this.bounds?.center;
    if (center === undefined) return [this.tmpFocus.x, this.tmpFocus.y, this.tmpFocus.z];
    return [this.tmpFocus.x + center[0], this.tmpFocus.y + center[1], this.tmpFocus.z + center[2]];
  }

  /**
   * Leave an axis snap without losing its direction or apparent scale.
   *
   * The base projection decides whether the free view is perspective or orthographic.
   */
  private resumeFreeView(): void {
    if (this.axisView === null) return;
    if (this.baseOrthographic) {
      this.axisView = null;
      this.activeCamera = this.orthographicCamera;
      this.controls.object = this.orthographicCamera;
      this.gizmo.setActiveAxis(null);
      return;
    }
    const target = this.controls.target.clone();
    const direction = this.orthographicCamera.position.clone().sub(target);
    if (direction.lengthSq() < 1e-12) direction.set(1, 1, 1);
    direction.normalize();
    const halfHeight = this.orthoHalfHeight / Math.max(0.01, this.orthographicCamera.zoom);
    const distance = perspectiveDistanceForHalfHeight(halfHeight, this.perspectiveCamera.fov);
    this.placePerspective(target, direction, distance);
  }

  /** Activate the free orthographic camera at one target, direction, and visible half-height. */
  private enterFreeOrthographic(target: THREE.Vector3, direction: THREE.Vector3, halfHeight: number): void {
    if (direction.lengthSq() < 1e-12) direction.set(1, 1, 1);
    direction.normalize();
    const distance = this.modelRadius * 4 + 2;
    this.axisView = null;
    this.activeCamera = this.orthographicCamera;
    this.controls.object = this.orthographicCamera;
    this.orthographicCamera.zoom = 1;
    this.orthographicCamera.up.set(0, 0, 1);
    this.orthographicCamera.position.copy(target).addScaledVector(direction, distance);
    this.orthographicCamera.near = 0.01;
    this.orthographicCamera.far = distance + this.modelRadius * 8 + 10;
    this.orthoHalfHeight = Math.max(0.05, halfHeight);
    this.updateOrthoFrustum();
    this.orthographicCamera.lookAt(target);
    this.controls.target.copy(target);
    this.controls.update();
    this.gizmo.setActiveAxis(null);
  }

  /** Apply a perspective-style framing to the free orthographic camera. */
  private applyOrthoFraming(framing: { position: [number, number, number]; target: [number, number, number] }): void {
    const target = new THREE.Vector3(framing.target[0], framing.target[1], framing.target[2]);
    const offset = new THREE.Vector3(framing.position[0], framing.position[1], framing.position[2]).sub(target);
    const distance = Math.max(0.05, offset.length());
    const halfHeight = distance * Math.tan((this.perspectiveCamera.fov * Math.PI) / 360);
    this.enterFreeOrthographic(target, offset.normalize(), halfHeight);
  }

  /** Default three-quarter direction and fit distance for the current bounds and aspect. */
  private defaultFraming(): { direction: THREE.Vector3; distance: number } {
    const framing = fitCamera(this.bounds, this.perspectiveCamera.fov, this.perspectiveCamera.aspect);
    const target = new THREE.Vector3(framing.target[0], framing.target[1], framing.target[2]);
    const offset = new THREE.Vector3(framing.position[0], framing.position[1], framing.position[2]).sub(target);
    const distance = Math.max(0.05, offset.length());
    if (offset.lengthSq() < 1e-12) offset.set(0, 0, 1);
    return { direction: offset.normalize(), distance };
  }

  /** Activate the perspective camera at one target, direction, and distance. */
  private placePerspective(target: THREE.Vector3, direction: THREE.Vector3, distance: number): void {
    const safeDistance = Math.max(0.05, distance);
    if (direction.lengthSq() < 1e-12) direction.set(0, 0, 1);
    direction.normalize();
    this.axisView = null;
    this.activeCamera = this.perspectiveCamera;
    this.controls.object = this.perspectiveCamera;
    this.perspectiveCamera.up.set(0, 0, 1);
    this.perspectiveCamera.position.copy(target).addScaledVector(direction, safeDistance);
    this.perspectiveCamera.near = Math.max(0.01, this.modelRadius * 0.02);
    this.perspectiveCamera.far = Math.max(120, safeDistance + this.modelRadius * 120);
    this.perspectiveCamera.updateProjectionMatrix();
    this.controls.target.copy(target);
    this.controls.update();
    this.gizmo.setActiveAxis(null);
  }

  private applyFraming(framing: { position: [number, number, number]; target: [number, number, number]; near: number; far: number }): void {
    this.axisView = null;
    this.gizmo.setActiveAxis(null);
    this.activeCamera = this.perspectiveCamera;
    this.controls.object = this.perspectiveCamera;
    this.perspectiveCamera.position.set(framing.position[0], framing.position[1], framing.position[2]);
    this.perspectiveCamera.near = framing.near;
    this.perspectiveCamera.far = framing.far;
    this.perspectiveCamera.up.set(0, 0, 1);
    this.perspectiveCamera.updateProjectionMatrix();
    this.controls.target.set(framing.target[0], framing.target[1], framing.target[2]);
    this.controls.update();
  }

  private applyAxisView(axis: CameraViewAxis): void {
    const bounds = this.axisBounds ?? this.computePoseBounds();
    this.axisBounds = bounds;
    const framing = axisViewFraming(bounds, axis, this.viewAspect);
    this.orthoHalfHeight = framing.halfHeight;
    this.activeCamera = this.orthographicCamera;
    this.controls.object = this.orthographicCamera;
    this.orthographicCamera.position.set(framing.position[0], framing.position[1], framing.position[2]);
    this.orthographicCamera.up.set(framing.up[0], framing.up[1], framing.up[2]);
    this.orthographicCamera.near = framing.near;
    this.orthographicCamera.far = framing.far;
    this.updateOrthoFrustum();
    this.orthographicCamera.lookAt(framing.target[0], framing.target[1], framing.target[2]);
    this.controls.target.set(framing.target[0], framing.target[1], framing.target[2]);
    this.controls.update();
  }

  /** Current-pose bounds from bone joints, so axis views do not fit a stale bind pose. */
  private computePoseBounds(): ModelBounds | null {
    if (this.focusObject === null) return this.bounds;
    const box = new THREE.Box3();
    const point = new THREE.Vector3();
    let found = false;
    this.focusObject.traverse((object) => {
      if ((object as THREE.Bone).isBone !== true) return;
      object.getWorldPosition(point);
      box.expandByPoint(point);
      found = true;
    });
    if (!found) return this.bounds;
    const size = new THREE.Vector3();
    const center = new THREE.Vector3();
    box.getSize(size);
    box.getCenter(center);
    box.expandByScalar(Math.max(0.03, size.z * 0.08));
    box.getSize(size);
    box.getCenter(center);
    // Bone joints stop at the head and ankle centres; use the mesh's vertical bounds so the
    // axis view does not crop the top of the head or the soles.
    const verticalMin = this.bounds?.min[2] ?? box.min.z;
    const verticalMax = this.bounds?.max[2] ?? box.max.z;
    const verticalSize = Math.max(0.001, verticalMax - verticalMin);
    return {
      min: [box.min.x, box.min.y, verticalMin],
      max: [box.max.x, box.max.y, verticalMax],
      size: [size.x, size.y, verticalSize],
      center: [center.x, center.y, (verticalMin + verticalMax) / 2],
    };
  }

  private updateOrthoFrustum(): void {
    const halfHeight = Math.max(0.01, this.orthoHalfHeight);
    const halfWidth = halfHeight * Math.max(0.2, this.viewAspect);
    this.orthographicCamera.left = -halfWidth;
    this.orthographicCamera.right = halfWidth;
    this.orthographicCamera.top = halfHeight;
    this.orthographicCamera.bottom = -halfHeight;
    this.orthographicCamera.updateProjectionMatrix();
  }

  /** Current drawable size, or null while the container has no area. */
  private measureSize(): RenderSize | null {
    const width = Math.floor(this.container.clientWidth);
    const height = Math.floor(this.container.clientHeight);
    if (width <= 0 || height <= 0) return null;
    const devicePixelRatio = window.devicePixelRatio || 1;
    return {
      width,
      height,
      pixelRatio: Math.min(Math.max(devicePixelRatio, 1), MAX_PIXEL_RATIO),
    };
  }

  /** Apply a measured size. The drawing buffer is cleared here, so call it right before a draw. */
  private applySize(size: RenderSize): void {
    if (size.pixelRatio !== this.renderer.getPixelRatio()) {
      this.renderer.setPixelRatio(size.pixelRatio);
    }
    this.renderer.setSize(size.width, size.height, false);
    this.viewAspect = size.width / size.height;
    this.perspectiveCamera.aspect = this.viewAspect;
    this.perspectiveCamera.updateProjectionMatrix();
    // An axis snap must be recomputed for the new aspect, otherwise resizing while in X leaves
    // the old scale and a following Y click appears to jump.
    if (this.axisView !== null) this.applyAxisView(this.axisView);
    else if (this.activeCamera === this.orthographicCamera) this.updateOrthoFrustum();
  }

  /** Rebuild the grid, shadow plane, light frustum, and world axes for the current bounds. */
  private updateEnvironment(): void {
    const extent = Math.max(groundExtent(this.bounds), this.travelExtent);
    if (Math.abs(extent - this.gridExtent) > 0.5) {
      this.gridExtent = extent;
      this.rebuildGrid(extent);
    }
    this.shadowMesh.scale.set(extent, extent, 1);
    this.floorMesh.scale.set(extent * 4, extent * 4, 1);
    const axisSize = clamp(this.modelRadius * 0.55, 0.25, 3);
    if (Math.abs(axisSize - this.requestedAxisSize) > 0.05) {
      this.requestedAxisSize = axisSize;
      this.rebuildAxes(axisSize);
    }
    if (this.modelAxesVisible) {
      const modelAxisSize = this.bounds === null ? 0 : clamp(this.modelRadius * 0.22, 0.12, 0.8);
      if (this.bounds === null || Math.abs(modelAxisSize - this.modelAxesSize) > 0.03) {
        this.refreshModelAxes();
      }
    }
    const lightDistance = this.modelRadius * 3 + 2;
    this.sunLight.position.set(lightDistance * 0.6, lightDistance * 0.45, lightDistance);
    const shadowCamera = this.sunLight.shadow.camera;
    const half = this.modelRadius * 1.9 + 1;
    shadowCamera.left = -half;
    shadowCamera.right = half;
    shadowCamera.top = half;
    shadowCamera.bottom = -half;
    shadowCamera.near = 0.1;
    shadowCamera.far = lightDistance * 4 + 20;
    shadowCamera.updateProjectionMatrix();
  }

  private rebuildGrid(extent: number): void {
    this.disposeGrid();
    const grid = new THREE.Group();
    grid.name = "ground-grid";
    grid.position.z = 0.001;
    grid.visible = this.gridVisible;
    // The selected cell size drives the minor lines; 1 m lines stay thicker and brighter.
    const minorStep = Math.max(this.gridCellSizeM, extent / 200);
    if (minorStep < 0.999) {
      grid.add(this.createGridLines(extent, minorStep, 0x30465c, 0.9, 0.62, 1));
    }
    grid.add(this.createGridLines(extent, 1, 0x54718e, 1.8, 0.82, 1.5));
    this.groundGroup.add(grid);
    this.grid = grid;
  }

  /** Create one level of grid lines as a screen-space-width fat line mesh. */
  private createGridLines(
    extent: number,
    step: number,
    color: number,
    widthCss: number,
    opacity: number,
    renderOrder: number,
  ): LineSegments2 {
    const half = extent / 2;
    const count = Math.max(1, Math.floor(half / step));
    const positions = new Float32Array((count * 2 + 1) * 12);
    let offset = 0;
    for (let index = -count; index <= count; index += 1) {
      const position = index * step;
      positions[offset] = position;
      positions[offset + 1] = -half;
      positions[offset + 2] = 0;
      positions[offset + 3] = position;
      positions[offset + 4] = half;
      positions[offset + 5] = 0;
      positions[offset + 6] = -half;
      positions[offset + 7] = position;
      positions[offset + 8] = 0;
      positions[offset + 9] = half;
      positions[offset + 10] = position;
      positions[offset + 11] = 0;
      offset += 12;
    }
    const geometry = new LineSegmentsGeometry();
    geometry.setPositions(positions);
    const material = new LineMaterial({
      color,
      transparent: true,
      opacity,
      depthTest: true,
      depthWrite: false,
      toneMapped: false,
    });
    material.uniforms.linewidth.value = widthCss;
    const lines = new LineSegments2(geometry, material);
    lines.renderOrder = renderOrder;
    lines.frustumCulled = false;
    return lines;
  }

  private disposeGrid(): void {
    if (this.grid === null) return;
    this.grid.traverse((object) => {
      if (object instanceof LineSegments2 === false) return;
      object.geometry.dispose();
      object.material.dispose();
    });
    this.grid.removeFromParent();
    this.grid = null;
  }

  private rebuildAxes(size: number): void {
    if (this.axes !== null) {
      disposeWorldAxes(this.axes);
      this.axes = null;
    }
    const axes = new WorldAxes(size);
    axes.visible = this.axesVisible;
    // The tiny lift keeps the triad above the floor without letting it z-fight the grid.
    axes.position.z = this.groundHeight + 0.004;
    this.scene.add(axes);
    this.axes = axes;
  }

  /** Rebuild the model-center triad after a bounds or visibility change. */
  private refreshModelAxes(): void {
    if (this.modelAxes !== null) {
      this.modelAxes.dispose();
      this.modelAxes = null;
    }
    if (!this.modelAxesVisible || this.bounds === null) {
      this.modelAxesSize = 0;
      return;
    }
    const size = clamp(this.modelRadius * 0.22, 0.12, 0.8);
    this.modelAxesSize = size;
    const axes = new ModelAxes(size);
    this.scene.add(axes);
    this.modelAxes = axes;
    this.updateModelAxesPosition();
  }

  /** Keep the model triad at the model center while preserving the studio forward/right/up frame. */
  private updateModelAxesPosition(): void {
    if (this.modelAxes === null) return;
    const center = this.getModelCenter();
    if (center === null) {
      this.modelAxes.visible = false;
      return;
    }
    this.modelAxes.visible = true;
    this.modelAxes.position.set(center[0], center[1], center[2]);
  }

  private tick = (timestamp: number): void => {
    if (!this.running) return;
    this.rafId = requestAnimationFrame(this.tick);
    const previous = this.lastTimestamp;
    this.lastTimestamp = timestamp;
    const dt = previous === null ? 0 : clamp((timestamp - previous) / 1000, 0, MAX_FRAME_DT_S);
    // Apply layout resizes before drawing so the cleared buffer is filled in the same frame.
    this.frameResize.beginFrame();
    if (this.frameHandler !== null) this.frameHandler({ dt });
    this.skeleton?.update();
    this.applyCameraFollow();
    this.controls.update();
    if (this.axes !== null) this.axes.faceCamera(this.activeCamera);
    if (this.modelAxes !== null) this.updateModelAxesPosition();
    this.gizmo.update(this.activeCamera);
    this.updateSunFocus();
    if (this.postFrameHandler !== null) this.postFrameHandler();
    this.renderer.render(this.scene, this.activeCamera);
  };

  /** Shift the camera and its orbit target by the focus object's frame delta. */
  private applyCameraFollow(): void {
    if (!this.cameraFollow || this.focusObject === null) return;
    this.focusObject.getWorldPosition(this.tmpFocus);
    if (!this.hasFollowFocus) {
      this.lastFollowFocus.copy(this.tmpFocus);
      this.hasFollowFocus = true;
      return;
    }
    const dx = this.tmpFocus.x - this.lastFollowFocus.x;
    const dy = this.tmpFocus.y - this.lastFollowFocus.y;
    const dz = this.tmpFocus.z - this.lastFollowFocus.z;
    this.lastFollowFocus.copy(this.tmpFocus);
    if (Math.abs(dx) + Math.abs(dy) + Math.abs(dz) < 1e-9) return;
    this.activeCamera.position.x += dx;
    this.activeCamera.position.y += dy;
    this.activeCamera.position.z += dz;
    this.controls.target.x += dx;
    this.controls.target.y += dy;
    this.controls.target.z += dz;
  }

  private updateSunFocus(): void {
    if (this.focusObject === null) return;
    const focus = this.focusObject.getWorldPosition(this.tmpFocus);
    const distance = this.modelRadius * 3 + 2;
    this.sunLight.position.set(
      focus.x + distance * 0.6,
      focus.y + distance * 0.45,
      focus.z + distance,
    );
    this.sunTarget.position.copy(focus);
    this.sunTarget.updateMatrixWorld();
  }

  private readonly tmpFocus = new THREE.Vector3();

  /** Release every GPU resource the stage owns. The asset is owned elsewhere. */
  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.stop();
    this.dragSwitchCleanup?.();
    this.dragSwitchCleanup = null;
    for (const hook of this.disposeHooks) hook();
    this.disposeHooks.length = 0;
    this.resizeObserver.disconnect();
    this.gizmo.dispose();
    this.controls.dispose();
    this.disposeSkeleton();
    this.disposeGrid();
    if (this.axes !== null) {
      disposeWorldAxes(this.axes);
      this.axes = null;
    }
    if (this.modelAxes !== null) {
      this.modelAxes.dispose();
      this.modelAxes = null;
    }
    this.shadowMesh.geometry.dispose();
    this.shadowMaterial.dispose();
    this.floorMesh.geometry.dispose();
    this.floorMaterial.dispose();
    this.scene.remove(this.groundGroup);
    this.scene.clear();
    this.renderer.dispose();
    this.renderer.forceContextLoss();
    this.renderer.domElement.remove();
  }
}
