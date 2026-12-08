import {
  cameraRayFromUv,
  computeGizmoScale,
  computeRotateDragQuat,
  computeTranslateDragPos,
  GIZMO_AXIS,
  GIZMO_MODE,
  GizmoAxisCode,
  GizmoModeCode,
  hitTestRotateGizmo,
  hitTestTranslateGizmo,
  Ray3,
} from "./TransformGizmo";
import {
  BevyWasmExports,
  BevyWasmSceneConfig,
  BridgeInfo,
  CameraPoseInfo,
  EntityPoseInfo,
  InteractionMode,
  LiveStats,
  ORBIT_MODE,
  PoseTuple,
  QualityTier,
  QuatTuple,
  RayPickResult,
  RemoteRendererKind,
  RENDERER_FEATURE,
  RendererSettings,
  SceneEntityInfo,
  Vec3Tuple,
  WorldControlCommand,
  WrenchPayload,
} from "./types";

/**
 * Converts Gazebo Z-up extrinsic XYZ / intrinsic ZYX Euler angles (roll, pitch, yaw in radians)
 * into a unit quaternion `[qx, qy, qz, qw]` matching `gz::math::Quaternion::SetFromEuler`.
 */
export function eulerRpyToQuat(
  roll: number,
  pitch: number,
  yaw: number,
): QuatTuple {
  const cr = Math.cos(roll * 0.5);
  const sr = Math.sin(roll * 0.5);
  const cp = Math.cos(pitch * 0.5);
  const sp = Math.sin(pitch * 0.5);
  const cy = Math.cos(yaw * 0.5);
  const sy = Math.sin(yaw * 0.5);
  const qx = sr * cp * cy - cr * sp * sy;
  const qy = cr * sp * cy + sr * cp * sy;
  const qz = cr * cp * sy - sr * sp * cy;
  const qw = cr * cp * cy + sr * sp * sy;
  const norm = Math.hypot(qx, qy, qz, qw) || 1;
  return [qx / norm, qy / norm, qz / norm, qw / norm];
}

/**
 * Parses a Gazebo camera pose query parameter (`"x y z roll pitch yaw"` or
 * `"x y z qx qy qz qw"`) into `[px, py, pz, qx, qy, qz, qw]`.
 */
export function parseCameraPoseParam(
  raw: string | null | undefined,
): PoseTuple | null {
  if (!raw) {
    return null;
  }
  const parts = raw
    .trim()
    .split(/[\s,]+/)
    .filter((s) => s.length > 0)
    .map(Number);
  if (parts.some((n) => !Number.isFinite(n))) {
    return null;
  }
  if (parts.length === 6) {
    const [px, py, pz, roll, pitch, yaw] = parts;
    const [qx, qy, qz, qw] = eulerRpyToQuat(roll, pitch, yaw);
    return [px, py, pz, qx, qy, qz, qw];
  }
  if (parts.length === 7) {
    const [px, py, pz, qx, qy, qz, qw] = parts;
    const norm = Math.hypot(qx, qy, qz, qw) || 1;
    return [px, py, pz, qx / norm, qy / norm, qz / norm, qw / norm];
  }
  return null;
}

let nextCanvasUid = 1;

/** Cap canvas backing-store DPR to 1.5 to cut Retina fragment load by 44%. */
export const MAX_CANVAS_DPR = 1.5;

function stripTrailingSlash(url: string): string {
  return url.endsWith("/") ? url.slice(0, -1) : url;
}

function defaultWsUrl(): string {
  if (typeof window !== "undefined" && window.location) {
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    return `${proto}//${window.location.host}/ws/render/v2/default`;
  }
  return "ws://127.0.0.1:8080/ws/render/v2/default";
}

function defaultAssetBaseUrl(): string {
  if (typeof window !== "undefined" && window.location) {
    return window.location.origin;
  }
  return "http://127.0.0.1:8080";
}

function isWinitControlFlowError(err: unknown): boolean {
  if (!err) {
    return false;
  }
  const msg =
    typeof err === "string"
      ? err
      : err instanceof Error
        ? err.message
        : String(err);
  return msg.indexOf("Using exceptions for control flow") !== -1;
}

async function defaultDynamicImport(url: string): Promise<BevyWasmExports> {
  const resolved =
    typeof window !== "undefined" && window.location
      ? new URL(url, window.location.href).href
      : url;
  // Function wrapper preserves native dynamic ESM import under tsc (es2015) and Rollup UMD.
  const importer = new Function("u", "return import(u)") as (
    u: string,
  ) => Promise<BevyWasmExports>;
  return importer(resolved);
}

function normalizeTier(tier: string | undefined): QualityTier {
  switch ((tier ?? "").toLowerCase()) {
    case "0":
    case "low":
      return "low";
    case "1":
    case "medium":
    case "med":
      return "medium";
    case "3":
    case "ultra":
      return "ultra";
    case "2":
    case "high":
    default:
      return "high";
  }
}

interface ActiveDragState {
  entityId: number;
  entityName: string;
  anchor: Vec3Tuple;
  anchorOffset: Vec3Tuple | null;
  target: Vec3Tuple;
  distance: number;
  startClientX: number;
  startClientY: number;
  lastClientX: number;
  lastClientY: number;
  lastPublishMs: number;
  pointerId: number;
  timerId: ReturnType<typeof setInterval> | null;
}

interface ActiveGizmoDragState {
  entityId: number;
  entityName: string;
  mode: GizmoModeCode;
  axis: GizmoAxisCode;
  scale: number;
  startPos: Vec3Tuple;
  startQuat: QuatTuple;
  currentPos: Vec3Tuple;
  currentQuat: QuatTuple;
  startRay: Ray3;
  startClientX: number;
  startClientY: number;
  lastPublishMs: number;
  pointerId: number;
}

interface ActivePointerState {
  pointerId: number;
  button: number;
  downX: number;
  downY: number;
  lastX: number;
  lastY: number;
  moved: boolean;
  action: "orbit" | "pan" | "select" | "drag" | "drive" | "gizmo";
}

/**
 * Thin TypeScript adapter hosting the Bevy 0.20 WebGPU Wasm renderer inside
 * a gzweb container (`#elementId`).
 *
 * Manages dynamic `wasm-pack --target web` loading, canvas creation +
 * `ResizeObserver`, orbit/pan/zoom, `SelectEntities` ray picking & wireframe
 * highlight, and `MouseDrag` force arrow + wrench publishing.
 */
export class BevyWasmScene {
  private readonly config: BevyWasmSceneConfig;
  private readonly rendererKind: RemoteRendererKind;
  private readonly elementId: string;
  private readonly remoteRenderUrl: string;
  private readonly assetBaseUrl: string;
  private readonly envMapUrl: string;
  private readonly wasmPkgUrl: string;
  private readonly wasmModuleName: string;
  private readonly initialQuality: QualityTier;
  private readonly dragStiffness: number;
  private readonly maxDragForce: number;
  private readonly wrenchThrottleMs: number;

  private worldName: string;
  private container: HTMLElement | null = null;
  private canvas: HTMLCanvasElement | null = null;
  private resizeObserver: ResizeObserver | null = null;
  private wasm: BevyWasmExports | null = null;

  private status: string = "disconnected";
  private mounted: boolean = false;
  private disposed: boolean = false;
  private interactionMode: InteractionMode = "orbit";
  private selectedEntityId: number | null = null;
  private lastPick: RayPickResult | null = null;
  private pointerState: ActivePointerState | null = null;
  private dragState: ActiveDragState | null = null;
  private gizmoDrag: ActiveGizmoDragState | null = null;
  private hoveredGizmoAxis: GizmoAxisCode = GIZMO_AXIS.NONE;

  private boundHandlers: Array<{
    target: EventTarget;
    type: string;
    listener: EventListenerOrEventListenerObject;
    options?: boolean | AddEventListenerOptions;
  }> = [];

  constructor(config: BevyWasmSceneConfig = {}) {
    this.config = config;
    this.rendererKind = config.renderer === "filament" ? "filament" : "bevy";
    this.elementId = config.elementId ?? "gz-scene";
    this.remoteRenderUrl = config.remoteRenderUrl ?? defaultWsUrl();
    this.assetBaseUrl = stripTrailingSlash(
      config.assetBaseUrl ?? defaultAssetBaseUrl(),
    );
    this.envMapUrl = config.envMapUrl ?? "";
    const defaultPkg =
      this.rendererKind === "filament" ? "/filament_pkg" : "/pkg";
    this.wasmPkgUrl = stripTrailingSlash(config.wasmPkgUrl ?? defaultPkg);
    this.wasmModuleName =
      config.wasmModuleName ??
      (this.rendererKind === "filament"
        ? "gz_filament_renderer.js"
        : "gz_bevy_renderer.js");
    this.initialQuality = config.quality ?? "medium";
    this.worldName = config.worldName ?? "";
    this.dragStiffness = config.dragStiffness ?? 40.0;
    this.maxDragForce = config.maxDragForce ?? 500.0;
    this.wrenchThrottleMs = config.wrenchThrottleMs ?? 33;
  }

  /**
   * Mounts the `<canvas>`, dynamically loads the Wasm ES module
   * (`gz_bevy_renderer.js` or `gz_filament_renderer.js`), and starts the
   * WebGPU/WebGL2 Wasm runtime.
   */
  public async mount(): Promise<void> {
    if (this.mounted) {
      return;
    }
    this.disposed = false;
    this.setStatus("connecting");

    const container = this.resolveContainer();
    if (!container) {
      const err = new Error(
        `Unable to find HTML element with id "${this.elementId}"`,
      );
      this.setStatus("error");
      this.config.onError?.(err);
      throw err;
    }
    this.container = container;

    const canvas = this.createCanvas(container);
    this.canvas = canvas;
    this.attachResizeObserver(container, canvas);
    this.attachInputListeners(canvas);

    const moduleUrl = `${this.wasmPkgUrl}/${this.wasmModuleName}`;
    const loader = this.config.wasmModuleLoader ?? defaultDynamicImport;

    try {
      const mod = await loader(moduleUrl);
      if (this.disposed) {
        return;
      }

      let api: BevyWasmExports = mod;
      if (this.rendererKind === "filament") {
        // Support both wasm-pack-style wrapper modules (start_filament_v2_sab
        // directly on `mod`) and raw Emscripten `-sMODULARIZE=1 -sEXPORT_ES6=1`
        // factories (`await mod.default({ canvas, locateFile })` -> instance).
        const hasNamedEntry =
          typeof mod.start_filament_v2_sab === "function" ||
          typeof mod.start_filament_v2 === "function";
        if (typeof mod.default === "function") {
          const pkgBase = this.wasmPkgUrl;
          const inst = await mod.default({
            canvas,
            locateFile: (file: string) => `${pkgBase}/${file}`,
          });
          if (!hasNamedEntry && inst && typeof inst === "object") {
            api = inst as BevyWasmExports;
          }
        }
      } else if (typeof mod.default === "function") {
        // wasm-pack --target web init takes no arguments (or a wasm URL).
        await mod.default();
      }

      if (this.disposed) {
        return;
      }
      this.wasm = api;

      try {
        let startRes: void | Promise<void>;
        const useSab = Boolean(
          this.config.sabControl && this.config.sabSensorPool,
        );
        if (this.rendererKind === "filament") {
          if (useSab) {
            if (typeof api.start_filament_v2_sab !== "function") {
              throw new Error(
                "Filament Wasm package does not export start_filament_v2_sab; rebuild filament_renderer/wasm_dist.",
              );
            }
            startRes = api.start_filament_v2_sab(
              `#${canvas.id}`,
              this.config.sabControl!,
              this.config.sabSensorPool!,
              this.assetBaseUrl,
              this.envMapUrl,
              this.initialQuality,
            );
          } else {
            if (typeof api.start_filament_v2 !== "function") {
              throw new Error(
                "Filament Wasm package does not export start_filament_v2.",
              );
            }
            startRes = api.start_filament_v2(
              `#${canvas.id}`,
              this.remoteRenderUrl,
              this.assetBaseUrl,
              this.envMapUrl,
              this.initialQuality,
            );
          }
        } else if (useSab) {
          if (typeof api.start_bevy_v2_sab !== "function") {
            throw new Error(
              "Bevy Wasm package does not export start_bevy_v2_sab; rebuild bevy_renderer/pkg for Phase W2/W3.",
            );
          }
          startRes = api.start_bevy_v2_sab(
            `#${canvas.id}`,
            this.config.sabControl!,
            this.config.sabSensorPool!,
            this.assetBaseUrl,
            this.envMapUrl,
            this.initialQuality,
          );
        } else {
          if (typeof api.start_bevy_v2 !== "function") {
            throw new Error(
              "Bevy Wasm package does not export start_bevy_v2.",
            );
          }
          startRes = api.start_bevy_v2(
            `#${canvas.id}`,
            this.remoteRenderUrl,
            this.assetBaseUrl,
            this.envMapUrl,
            this.initialQuality,
          );
        }
        if (startRes && typeof (startRes as Promise<void>).then === "function") {
          await (startRes as Promise<void>).catch((e) => {
            if (!isWinitControlFlowError(e)) {
              throw e;
            }
          });
        }
      } catch (e) {
        if (!isWinitControlFlowError(e)) {
          throw e;
        }
      }

      this.mounted = true;
      this.setStatus("ready");
    } catch (rawErr) {
      const err =
        rawErr instanceof Error ? rawErr : new Error(String(rawErr));
      this.setStatus("error");
      this.config.onError?.(err);
      throw err;
    }
  }

  public getRendererKind(): RemoteRendererKind {
    return this.rendererKind;
  }

  public getStatus(): string {
    return this.status;
  }

  public isMounted(): boolean {
    return this.mounted;
  }

  public getCanvas(): HTMLCanvasElement | null {
    return this.canvas;
  }

  public getWasmExports(): BevyWasmExports | null {
    return this.wasm;
  }

  public getWorldName(): string {
    return this.worldName;
  }

  public setWorldName(world: string): void {
    this.worldName = world;
  }

  public getInteractionMode(): InteractionMode {
    return this.interactionMode;
  }

  public setInteractionMode(mode: InteractionMode): void {
    if (this.interactionMode !== mode && this.dragState) {
      this.endMouseDrag();
    }
    if (this.interactionMode !== mode && this.gizmoDrag) {
      this.endGizmoDrag();
    }
    this.interactionMode = mode;
    this.hoveredGizmoAxis = GIZMO_AXIS.NONE;
    if (this.canvas) {
      this.canvas.style.cursor =
        mode === "select" || mode === "drive"
          ? "crosshair"
          : mode === "drag"
            ? "grab"
            : "default";
    }
    this.syncTransformGizmo();
  }

  public getSelectedEntityId(): number | null {
    return this.selectedEntityId;
  }

  public getLastPick(): RayPickResult | null {
    return this.lastPick;
  }

  // -------------------------------------------------------------------------
  // Renderer Settings & Live Stats
  // -------------------------------------------------------------------------

  public setQualityTier(tier: QualityTier): void {
    this.wasm?.set_quality_tier(tier);
  }

  public setFeature(mask: number, values: number): void {
    this.wasm?.set_feature(mask >>> 0, values >>> 0);
  }

  public setFeatureEnabled(featureBit: number, enabled: boolean): void {
    this.setFeature(featureBit, enabled ? featureBit : 0);
  }

  public setExposureEv(ev: number): void {
    this.wasm?.set_exposure_ev(ev);
  }

  public setIblIntensity(lux: number): void {
    this.wasm?.set_ibl_intensity(lux);
  }

  public setEnvMap(url: string): void {
    if (this.wasm && typeof this.wasm.set_env_map === "function") {
      const resolver = (globalThis as Record<string, any>).__gzResolveAssetUrl;
      const resolved =
        url && typeof resolver === "function" ? resolver(url) || url : url;
      this.wasm.set_env_map(resolved);
    }
  }

  public resetDefaults(): void {
    this.wasm?.reset_defaults();
  }

  public getRendererSettings(): RendererSettings | null {
    if (!this.wasm || typeof this.wasm.get_renderer_settings_json !== "function") {
      return null;
    }
    try {
      const raw = JSON.parse(this.wasm.get_renderer_settings_json());
      const flags = Number(raw.feature_flags ?? raw.featureFlags ?? 0) >>> 0;
      const supported =
        Number(raw.supported_features ?? raw.supportedFeatures ?? 0) >>> 0;
      const defaultBackend =
        this.rendererKind === "filament"
          ? "Filament (WebGL2)"
          : "Bevy 0.20 WebGPU";
      return {
        backend: String(raw.backend ?? defaultBackend),
        tier: normalizeTier(raw.tier),
        tierCode: Number(raw.tier_code ?? raw.tierCode ?? 1),
        featureFlags: flags,
        supportedFeatures: supported,
        exposureEv: Number(raw.exposure_ev ?? raw.exposureEv ?? 9.7),
        iblIntensity: Number(raw.ibl_intensity ?? raw.iblIntensity ?? 350.0),
        envMapUrl: String(raw.env_map_url ?? raw.envMapUrl ?? ""),
        giEnabled: Boolean(raw.gi_enabled ?? (flags & RENDERER_FEATURE.GI) !== 0),
        ibl: (flags & RENDERER_FEATURE.IBL) !== 0,
        ssao: (flags & RENDERER_FEATURE.SSAO) !== 0,
        bloom: (flags & RENDERER_FEATURE.BLOOM) !== 0,
        agx: (flags & RENDERER_FEATURE.AGX) !== 0,
        shadows: (flags & RENDERER_FEATURE.SHADOWS) !== 0,
        msaa: (flags & RENDERER_FEATURE.MSAA) !== 0,
        gi: Boolean(raw.gi_enabled ?? (flags & RENDERER_FEATURE.GI) !== 0),
      };
    } catch {
      return null;
    }
  }

  public getLiveStats(): LiveStats | null {
    if (!this.wasm || typeof this.wasm.get_live_stats_json !== "function") {
      return null;
    }
    try {
      const raw = JSON.parse(this.wasm.get_live_stats_json());
      const defaultBackend =
        this.rendererKind === "filament"
          ? "Filament (WebGL2)"
          : "Bevy 0.20 WebGPU";
      return {
        fps: Number(raw.fps ?? 0),
        frameMs: Number(raw.frame_ms ?? raw.frameMs ?? 0),
        visualCount: Number(raw.visual_count ?? raw.visuals ?? 0),
        meshCount: Number(raw.mesh_count ?? raw.meshes ?? 0),
        lightCount: Number(raw.light_count ?? raw.lights ?? 0),
        nodeCount: Number(raw.node_count ?? raw.nodes ?? 0),
        wsConnected: Boolean(raw.ws_connected ?? raw.wsConnected ?? false),
        backend: String(raw.backend ?? defaultBackend),
        tier: String(raw.tier ?? this.initialQuality),
        width: Number(raw.width ?? this.canvas?.clientWidth ?? 0),
        height: Number(raw.height ?? this.canvas?.clientHeight ?? 0),
        deltasReceived: Number(raw.deltas_received ?? raw.deltasReceived ?? 0),
        pendingAssets: Number(raw.pending_assets ?? raw.pendingAssets ?? 0),
      };
    } catch {
      return null;
    }
  }

  public getSensorStats(): Record<string, any> | null {
    if (!this.wasm || typeof this.wasm.get_sensor_stats_json !== "function") {
      return null;
    }
    try {
      return JSON.parse(this.wasm.get_sensor_stats_json());
    } catch {
      return null;
    }
  }

  public getSceneEntities(): SceneEntityInfo[] {
    if (!this.wasm || typeof this.wasm.get_scene_entities_json !== "function") {
      return [];
    }
    try {
      const parsed = JSON.parse(this.wasm.get_scene_entities_json());
      if (!Array.isArray(parsed)) {
        return [];
      }
      return parsed.map((e: any) => ({
        entityId: Number(e.entity_id ?? e.entityId ?? 0),
        visualId: Number(e.visual_id ?? e.visualId ?? 0),
        nodeId: Number(e.node_id ?? e.nodeId ?? 0),
        parentId: Number(e.parent_id ?? e.parentId ?? 0),
        name: String(e.name ?? ""),
        isVisual: Boolean(e.is_visual ?? e.isVisual ?? false),
        worldPose: Array.isArray(e.world_pose) && e.world_pose.length === 7
          ? [
              Number(e.world_pose[0]),
              Number(e.world_pose[1]),
              Number(e.world_pose[2]),
              Number(e.world_pose[3]),
              Number(e.world_pose[4]),
              Number(e.world_pose[5]),
              Number(e.world_pose[6]),
            ]
          : [0, 0, 0, 0, 0, 0, 1],
        aabbMin:
          Array.isArray(e.aabb_min) && e.aabb_min.length === 3
            ? [Number(e.aabb_min[0]), Number(e.aabb_min[1]), Number(e.aabb_min[2])]
            : undefined,
        aabbMax:
          Array.isArray(e.aabb_max) && e.aabb_max.length === 3
            ? [Number(e.aabb_max[0]), Number(e.aabb_max[1]), Number(e.aabb_max[2])]
            : undefined,
      }));
    } catch {
      return [];
    }
  }

  public getCameraPose(): CameraPoseInfo | null {
    if (!this.wasm || typeof this.wasm.get_camera_pose_json !== "function") {
      return null;
    }
    try {
      const raw = JSON.parse(this.wasm.get_camera_pose_json());
      if (!Array.isArray(raw.pos) || !Array.isArray(raw.quat)) {
        return null;
      }
      return {
        pos: [Number(raw.pos[0]), Number(raw.pos[1]), Number(raw.pos[2])],
        quat: [
          Number(raw.quat[0]),
          Number(raw.quat[1]),
          Number(raw.quat[2]),
          Number(raw.quat[3]),
        ],
        hfovRad: Number(raw.hfov_rad ?? raw.hfovRad ?? 1.0472),
        aspect: Number(raw.aspect ?? 1.5),
        width: Number(raw.width ?? this.canvas?.clientWidth ?? 1280),
        height: Number(raw.height ?? this.canvas?.clientHeight ?? 720),
      };
    } catch {
      return null;
    }
  }

  // -------------------------------------------------------------------------
  // Camera & Viewport Control
  // -------------------------------------------------------------------------

  public setCameraPose(
    px: number,
    py: number,
    pz: number,
    qx: number,
    qy: number,
    qz: number,
    qw: number,
  ): void {
    this.wasm?.set_camera_pose(px, py, pz, qx, qy, qz, qw);
  }

  public orbitPanZoom(mode: number, dx: number, dy: number): void {
    this.wasm?.orbit_pan_zoom(mode, dx, dy);
  }

  public resetCamera(): void {
    this.wasm?.reset_camera();
  }

  /** Alias matching gzweb `Scene.resetView()`. */
  public resetView(): void {
    this.resetCamera();
  }

  /** Resize hook matching gzweb `Scene.setSize(width, height)`. */
  public setSize(width: number, height: number): void {
    const w = Math.max(1, Math.round(width));
    const h = Math.max(1, Math.round(height));
    if (this.rendererKind === "filament" && this.canvas) {
      const dpr =
        typeof window !== "undefined" && window.devicePixelRatio
          ? Math.min(window.devicePixelRatio, MAX_CANVAS_DPR)
          : 1;
      const pw = Math.max(1, Math.round(w * dpr));
      const ph = Math.max(1, Math.round(h * dpr));
      this.canvas.width = pw;
      this.canvas.height = ph;
      if (this.wasm && typeof this.wasm.set_viewport_size === "function") {
        this.wasm.set_viewport_size(pw, ph);
      }
      return;
    }
    if (this.wasm && typeof this.wasm.set_viewport_size === "function") {
      this.wasm.set_viewport_size(w, h);
    }
  }

  /**
   * Moves the camera to frame an entity by ID or name in Gazebo Z-up space.
   */
  public focusEntity(entityIdOrName: number | string): boolean {
    const entities = this.getSceneEntities();
    const target = entities.find((e) =>
      typeof entityIdOrName === "number"
        ? e.entityId === entityIdOrName || e.visualId === entityIdOrName
        : e.name === entityIdOrName,
    );
    if (!target) {
      return false;
    }
    let cx = target.worldPose[0];
    let cy = target.worldPose[1];
    let cz = target.worldPose[2];
    let radius = 1.0;
    if (target.aabbMin && target.aabbMax) {
      cx = 0.5 * (target.aabbMin[0] + target.aabbMax[0]);
      cy = 0.5 * (target.aabbMin[1] + target.aabbMax[1]);
      cz = 0.5 * (target.aabbMin[2] + target.aabbMax[2]);
      const dx = target.aabbMax[0] - target.aabbMin[0];
      const dy = target.aabbMax[1] - target.aabbMin[1];
      const dz = target.aabbMax[2] - target.aabbMin[2];
      radius = Math.max(0.4, 0.5 * Math.sqrt(dx * dx + dy * dy + dz * dz));
    }
    const dist = Math.max(2.0, radius * 3.0);
    // Position camera along (-0.7, -0.7, +0.55) looking toward (cx, cy, cz) in Gazebo Z-up.
    const camX = cx - dist * 0.65;
    const camY = cy - dist * 0.65;
    const camZ = cz + dist * 0.45;
    const fx = cx - camX;
    const fy = cy - camY;
    const fz = cz - camZ;
    const horiz = Math.sqrt(fx * fx + fy * fy) || 1e-6;
    const yaw = Math.atan2(fy, fx);
    const pitch = -Math.atan2(fz, horiz);
    const [qx, qy, qz, qw] = eulerRpyToQuat(0, pitch, yaw);
    this.setCameraPose(camX, camY, camZ, qx, qy, qz, qw);
    return true;
  }

  /** Downloads a PNG screenshot of the WebGPU canvas. */
  public saveScreenshot(worldName?: string): void {
    if (!this.canvas || typeof document === "undefined") {
      return;
    }
    try {
      const dataUrl = this.canvas.toDataURL("image/png");
      const link = document.createElement("a");
      link.download = `${worldName || this.worldName || "gazebo"}_${this.rendererKind}.png`;
      link.href = dataUrl;
      link.click();
    } catch (e) {
      console.warn("Unable to capture canvas screenshot:", e);
    }
  }

  // -------------------------------------------------------------------------
  // Picking, Selection & Force Arrow
  // -------------------------------------------------------------------------

  public rayPick(u: number, v: number): RayPickResult | null {
    if (!this.wasm || typeof this.wasm.ray_pick !== "function") {
      return null;
    }
    const cu = Math.max(0, Math.min(1, u));
    const cv = Math.max(0, Math.min(1, v));
    try {
      const raw = JSON.parse(this.wasm.ray_pick(cu, cv));
      const hitPos: Vec3Tuple =
        Array.isArray(raw.hit_pos) && raw.hit_pos.length === 3
          ? [Number(raw.hit_pos[0]), Number(raw.hit_pos[1]), Number(raw.hit_pos[2])]
          : [0, 0, 0];
      const hitNormal: Vec3Tuple =
        Array.isArray(raw.hit_normal) && raw.hit_normal.length === 3
          ? [
              Number(raw.hit_normal[0]),
              Number(raw.hit_normal[1]),
              Number(raw.hit_normal[2]),
            ]
          : [0, 0, 1];
      return {
        hit: Boolean(raw.hit),
        entityId: Number(raw.entity_id ?? raw.entityId ?? 0),
        visualId: Number(raw.visual_id ?? raw.visualId ?? 0),
        name: String(raw.name ?? ""),
        hitPos,
        hitNormal,
        distance: Number(raw.distance ?? 0),
      };
    } catch {
      return null;
    }
  }

  public rayPickAtClient(
    clientX: number,
    clientY: number,
  ): RayPickResult | null {
    const uv = this.clientToUv(clientX, clientY);
    if (!uv) {
      return null;
    }
    return this.rayPick(uv[0], uv[1]);
  }

  public setSelectedEntity(entityId: number): void {
    this.selectedEntityId = entityId;
    this.wasm?.set_selected_entity(entityId);
    this.syncTransformGizmo();
  }

  public selectEntityByName(name: string): boolean {
    const match = this.getSceneEntities().find((e) => e.name === name);
    if (!match) {
      return false;
    }
    const id = match.entityId || match.visualId;
    this.setSelectedEntity(id);
    const pick: RayPickResult = {
      hit: true,
      entityId: match.entityId,
      visualId: match.visualId,
      name: match.name,
      hitPos: [match.worldPose[0], match.worldPose[1], match.worldPose[2]],
      hitNormal: [0, 0, 1],
      distance: 0,
    };
    this.lastPick = pick;
    this.config.onSelect?.(pick);
    return true;
  }

  public clearSelection(): void {
    if (this.gizmoDrag) {
      this.endGizmoDrag();
    }
    this.selectedEntityId = null;
    this.lastPick = null;
    this.hoveredGizmoAxis = GIZMO_AXIS.NONE;
    this.wasm?.clear_selection();
    this.setTransformGizmo(GIZMO_MODE.NONE, false, 0, 0, 0, 0, 0, 0, 1, 1, GIZMO_AXIS.NONE);
    this.config.onSelect?.(null);
  }

  public setForceArrow(
    visible: boolean,
    sx: number,
    sy: number,
    sz: number,
    ex: number,
    ey: number,
    ez: number,
  ): void {
    this.wasm?.set_force_arrow(visible, sx, sy, sz, ex, ey, ez);
  }

  public setTransformGizmo(
    mode: GizmoModeCode,
    visible: boolean,
    px: number,
    py: number,
    pz: number,
    qx: number,
    qy: number,
    qz: number,
    qw: number,
    scale: number,
    activeAxis: GizmoAxisCode = GIZMO_AXIS.NONE,
  ): void {
    if (this.wasm && typeof this.wasm.set_transform_gizmo === "function") {
      this.wasm.set_transform_gizmo(
        mode >>> 0,
        Boolean(visible),
        px,
        py,
        pz,
        qx,
        qy,
        qz,
        qw,
        scale,
        activeAxis >>> 0,
      );
    }
  }

  public getEntityPose(entityId: number): EntityPoseInfo | null {
    if (!Number.isFinite(entityId) || entityId <= 0) {
      return null;
    }
    if (this.wasm && typeof this.wasm.get_entity_pose_json === "function") {
      try {
        const raw = JSON.parse(this.wasm.get_entity_pose_json(entityId >>> 0));
        if (raw && raw.found) {
          const pos: Vec3Tuple =
            Array.isArray(raw.pos) && raw.pos.length === 3
              ? [Number(raw.pos[0]), Number(raw.pos[1]), Number(raw.pos[2])]
              : [0, 0, 0];
          const quat: QuatTuple =
            Array.isArray(raw.quat) && raw.quat.length === 4
              ? [
                  Number(raw.quat[0]),
                  Number(raw.quat[1]),
                  Number(raw.quat[2]),
                  Number(raw.quat[3]),
                ]
              : [0, 0, 0, 1];
          const aabbMin: Vec3Tuple =
            Array.isArray(raw.aabb_min) && raw.aabb_min.length === 3
              ? [
                  Number(raw.aabb_min[0]),
                  Number(raw.aabb_min[1]),
                  Number(raw.aabb_min[2]),
                ]
              : [pos[0] - 0.5, pos[1] - 0.5, pos[2] - 0.5];
          const aabbMax: Vec3Tuple =
            Array.isArray(raw.aabb_max) && raw.aabb_max.length === 3
              ? [
                  Number(raw.aabb_max[0]),
                  Number(raw.aabb_max[1]),
                  Number(raw.aabb_max[2]),
                ]
              : [pos[0] + 0.5, pos[1] + 0.5, pos[2] + 0.5];
          const radius = Number(raw.radius);
          return {
            found: true,
            entityId: Number(raw.entity_id ?? entityId),
            name: String(raw.name ?? ""),
            pos,
            quat,
            aabbMin,
            aabbMax,
            radius: Number.isFinite(radius) && radius > 0 ? radius : 0.5,
          };
        }
      } catch {
        // Fall through to scene entity snapshot fallback.
      }
    }

    const match = this.getSceneEntities().find(
      (e) => e.entityId === entityId || e.visualId === entityId,
    );
    if (!match) {
      return null;
    }
    const pos: Vec3Tuple = [
      match.worldPose[0],
      match.worldPose[1],
      match.worldPose[2],
    ];
    const quat: QuatTuple = [
      match.worldPose[3],
      match.worldPose[4],
      match.worldPose[5],
      match.worldPose[6],
    ];
    const aabbMin: Vec3Tuple = match.aabbMin ?? [
      pos[0] - 0.5,
      pos[1] - 0.5,
      pos[2] - 0.5,
    ];
    const aabbMax: Vec3Tuple = match.aabbMax ?? [
      pos[0] + 0.5,
      pos[1] + 0.5,
      pos[2] + 0.5,
    ];
    const radius = Math.max(
      0.25,
      0.5 *
        Math.hypot(
          aabbMax[0] - aabbMin[0],
          aabbMax[1] - aabbMin[1],
          aabbMax[2] - aabbMin[2],
        ),
    );
    return {
      found: true,
      entityId: match.entityId || match.visualId,
      name: match.name,
      pos,
      quat,
      aabbMin,
      aabbMax,
      radius,
    };
  }

  public syncTransformGizmo(
    activeAxis: GizmoAxisCode = this.hoveredGizmoAxis,
  ): EntityPoseInfo | null {
    const modeCode: GizmoModeCode =
      this.interactionMode === "translate"
        ? GIZMO_MODE.TRANSLATE
        : this.interactionMode === "rotate"
          ? GIZMO_MODE.ROTATE
          : GIZMO_MODE.NONE;

    if (modeCode === GIZMO_MODE.NONE || this.selectedEntityId === null) {
      this.setTransformGizmo(
        GIZMO_MODE.NONE,
        false,
        0,
        0,
        0,
        0,
        0,
        0,
        1,
        1,
        GIZMO_AXIS.NONE,
      );
      return null;
    }

    if (this.gizmoDrag) {
      const d = this.gizmoDrag;
      this.setTransformGizmo(
        d.mode,
        true,
        d.currentPos[0],
        d.currentPos[1],
        d.currentPos[2],
        d.currentQuat[0],
        d.currentQuat[1],
        d.currentQuat[2],
        d.currentQuat[3],
        d.scale,
        d.axis,
      );
      return null;
    }

    const pose = this.getEntityPose(this.selectedEntityId);
    if (!pose || !pose.found) {
      this.setTransformGizmo(
        GIZMO_MODE.NONE,
        false,
        0,
        0,
        0,
        0,
        0,
        0,
        1,
        1,
        GIZMO_AXIS.NONE,
      );
      return null;
    }
    const cam = this.getCameraPose();
    const scale = computeGizmoScale(pose, cam);
    this.setTransformGizmo(
      modeCode,
      true,
      pose.pos[0],
      pose.pos[1],
      pose.pos[2],
      pose.quat[0],
      pose.quat[1],
      pose.quat[2],
      pose.quat[3],
      scale,
      activeAxis,
    );
    return pose;
  }

  public async setEntityPose(
    entityId: number,
    entityName: string,
    position: Vec3Tuple,
    orientation: QuatTuple,
  ): Promise<boolean> {
    const update = {
      entityId,
      entityName,
      position: [...position] as Vec3Tuple,
      orientation: [...orientation] as QuatTuple,
    };
    this.config.onSetPose?.(update);

    const transport = this.config.transport;
    if (
      transport &&
      typeof transport.isMessagePortMode === "function" &&
      transport.isMessagePortMode() &&
      typeof transport.requestService === "function"
    ) {
      const targetWorld = this.worldName || transport.getWorld?.() || "default";
      transport.requestService(`/world/${targetWorld}/set_pose`, "gz.msgs.Pose", {
        id: entityId,
        name: entityName,
        position: { x: position[0], y: position[1], z: position[2] },
        orientation: {
          x: orientation[0],
          y: orientation[1],
          z: orientation[2],
          w: orientation[3],
        },
      });
      return true;
    }
    return false;
  }

  // -------------------------------------------------------------------------
  // Bridge HTTP / Transport Integration (Wrench, World Control, Bridge Info)
  // -------------------------------------------------------------------------

  public async fetchBridgeInfo(): Promise<BridgeInfo | null> {
    const fetchImpl = this.getFetch();
    if (!fetchImpl) {
      return null;
    }
    try {
      const resp = await fetchImpl(`${this.assetBaseUrl}/api/info`);
      if (!resp.ok) {
        return null;
      }
      const data = await resp.json();
      if (data.world && !this.worldName) {
        this.worldName = String(data.world);
      }
      return {
        session: String(data.session ?? "default"),
        world: String(data.world ?? ""),
        wsUrl: data.ws_url,
        gzWsPort: data.gz_ws_port,
        connectedClients: data.connected_clients,
        authoritativePresent: data.authoritative_present,
        worldEpoch: data.world_epoch,
        replayedNodes: data.replayed_nodes,
        wrenchEnabled: data.wrench_enabled,
      };
    } catch {
      return null;
    }
  }

  public async publishWrench(payload: WrenchPayload): Promise<boolean> {
    this.config.onWrench?.(payload);
    const world = payload.world || this.worldName || undefined;

    // Serverless in-browser MessagePort transport (zero HTTP backend needed).
    const transport = this.config.transport;
    if (
      transport &&
      typeof transport.isMessagePortMode === "function" &&
      transport.isMessagePortMode() &&
      typeof transport.publishObject === "function"
    ) {
      const targetWorld = world || transport.getWorld?.() || "default";
      const torque = payload.torque ?? [0, 0, 0];
      transport.publishObject(
        `/world/${targetWorld}/wrench`,
        "gz.msgs.EntityWrench",
        {
          world: targetWorld,
          entity_id: payload.entityId,
          entity_name: payload.entityName ?? "",
          entity: {
            id: payload.entityId,
            name: payload.entityName ?? "",
          },
          force: payload.force,
          torque,
          wrench: {
            force: {
              x: payload.force[0],
              y: payload.force[1],
              z: payload.force[2],
            },
            torque: { x: torque[0], y: torque[1], z: torque[2] },
          },
          persistent: payload.persistent ?? true,
        },
      );
      return true;
    }

    const fetchImpl = this.getFetch();
    if (!fetchImpl) {
      return false;
    }
    try {
      const body: Record<string, unknown> = {
        entity_id: payload.entityId,
        force: payload.force,
        torque: payload.torque ?? [0, 0, 0],
        persistent: payload.persistent ?? true,
      };
      if (world) {
        body.world = world;
      }
      if (payload.entityName) {
        body.entity_name = payload.entityName;
      }
      if (payload.entityType !== undefined) {
        body.entity_type = payload.entityType;
      }
      if (payload.forceOffset) {
        body.force_offset = payload.forceOffset;
      }
      const resp = await fetchImpl(`${this.assetBaseUrl}/api/wrench`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      return resp.ok;
    } catch {
      return false;
    }
  }

  public async clearWrench(
    entityId?: number,
    entityName?: string,
  ): Promise<boolean> {
    const transport = this.config.transport;
    if (
      transport &&
      typeof transport.isMessagePortMode === "function" &&
      transport.isMessagePortMode() &&
      typeof transport.publishObject === "function"
    ) {
      const targetWorld = this.worldName || transport.getWorld?.() || "default";
      transport.publishObject(
        `/world/${targetWorld}/wrench`,
        "gz.msgs.EntityWrench",
        {
          world: targetWorld,
          entity_id: entityId ?? 0,
          entity_name: entityName ?? "",
          entity: { id: entityId ?? 0, name: entityName ?? "" },
          force: [0, 0, 0],
          torque: [0, 0, 0],
          wrench: {
            force: { x: 0, y: 0, z: 0 },
            torque: { x: 0, y: 0, z: 0 },
          },
          persistent: false,
          clear: true,
        },
      );
      return true;
    }

    const fetchImpl = this.getFetch();
    if (!fetchImpl) {
      return false;
    }
    try {
      const body: Record<string, unknown> = {};
      if (this.worldName) {
        body.world = this.worldName;
      }
      if (entityId !== undefined) {
        body.entity_id = entityId;
      }
      if (entityName) {
        body.entity_name = entityName;
      }
      const resp = await fetchImpl(`${this.assetBaseUrl}/api/wrench/clear`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      return resp.ok;
    } catch {
      return false;
    }
  }

  public async sendWorldControl(cmd: WorldControlCommand): Promise<boolean> {
    const transport = this.config.transport;
    if (
      transport &&
      typeof transport.isMessagePortMode === "function" &&
      transport.isMessagePortMode() &&
      typeof transport.requestService === "function"
    ) {
      const targetWorld =
        cmd.world || this.worldName || transport.getWorld?.() || "default";
      const data: Record<string, unknown> = {};
      if (cmd.pause !== undefined) data.pause = cmd.pause;
      if (cmd.step !== undefined) data.step = cmd.step;
      if (cmd.multiStep !== undefined) data.multi_step = cmd.multiStep;
      if (cmd.resetAll !== undefined) {
        data.reset_all = cmd.resetAll;
        data.reset = { all: cmd.resetAll };
      }
      transport.requestService(
        `/world/${targetWorld}/control`,
        "gz.msgs.WorldControl",
        data,
      );
      return true;
    }

    const fetchImpl = this.getFetch();
    if (!fetchImpl) {
      return false;
    }
    try {
      const body: Record<string, unknown> = {};
      if (cmd.world || this.worldName) {
        body.world = cmd.world || this.worldName;
      }
      if (cmd.pause !== undefined) {
        body.pause = cmd.pause;
      }
      if (cmd.step !== undefined) {
        body.step = cmd.step;
      }
      if (cmd.multiStep !== undefined) {
        body.multi_step = cmd.multiStep;
      }
      if (cmd.resetAll !== undefined) {
        body.reset_all = cmd.resetAll;
      }
      const resp = await fetchImpl(`${this.assetBaseUrl}/api/world/control`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      return resp.ok;
    } catch {
      return false;
    }
  }

  /**
   * Unmounts canvas, disconnects ResizeObserver, removes input listeners,
   * and clears any active drag force.
   */
  public destroy(): void {
    this.disposed = true;
    if (this.dragState) {
      this.endMouseDrag();
    }
    if (this.gizmoDrag) {
      this.endGizmoDrag();
    }
    if (this.resizeObserver) {
      this.resizeObserver.disconnect();
      this.resizeObserver = null;
    }
    for (const h of this.boundHandlers) {
      h.target.removeEventListener(h.type, h.listener, h.options);
    }
    this.boundHandlers = [];
    if (this.canvas && this.canvas.parentElement) {
      this.canvas.parentElement.removeChild(this.canvas);
    }
    this.canvas = null;
    this.container = null;
    this.mounted = false;
    this.setStatus("disconnected");
  }

  /** Alias matching gzweb `Scene.cleanup()`. */
  public cleanup(): void {
    this.destroy();
  }

  // -------------------------------------------------------------------------
  // Internal DOM & Pointer / MouseDrag Wiring
  // -------------------------------------------------------------------------

  private setStatus(next: string): void {
    if (this.status !== next) {
      this.status = next;
      this.config.onStatusChange?.(next);
    }
  }

  private getFetch(): typeof fetch | null {
    if (this.config.fetchFn) {
      return this.config.fetchFn;
    }
    if (typeof fetch === "function") {
      return fetch;
    }
    return null;
  }

  private resolveContainer(): HTMLElement | null {
    if (this.config.container) {
      return this.config.container;
    }
    if (typeof document !== "undefined") {
      return document.getElementById(this.elementId);
    }
    return null;
  }

  private createCanvas(container: HTMLElement): HTMLCanvasElement {
    const canvas = document.createElement("canvas");
    canvas.id = `gz-${this.rendererKind}-canvas-${nextCanvasUid++}`;
    canvas.tabIndex = 0;
    canvas.style.width = "100%";
    canvas.style.height = "100%";
    canvas.style.display = "block";
    canvas.style.outline = "none";
    canvas.style.touchAction = "none";
    if (this.rendererKind === "filament") {
      const dpr =
        typeof window !== "undefined" && window.devicePixelRatio
          ? Math.min(window.devicePixelRatio, MAX_CANVAS_DPR)
          : 1;
      const cw = container.clientWidth || 1280;
      const ch = container.clientHeight || 720;
      canvas.width = Math.max(1, Math.round(cw * dpr));
      canvas.height = Math.max(1, Math.round(ch * dpr));
    }
    container.appendChild(canvas);
    return canvas;
  }

  private attachResizeObserver(
    container: HTMLElement,
    canvas: HTMLCanvasElement,
  ): void {
    if (typeof ResizeObserver === "undefined") {
      return;
    }
    this.resizeObserver = new ResizeObserver((entries) => {
      for (const entry of entries) {
        const w = Math.max(1, Math.round(entry.contentRect.width));
        const h = Math.max(1, Math.round(entry.contentRect.height));
        if (w > 0 && h > 0) {
          this.setSize(w, h);
        }
      }
    });
    this.resizeObserver.observe(container);
    if (canvas.clientWidth > 0 && canvas.clientHeight > 0) {
      this.setSize(canvas.clientWidth, canvas.clientHeight);
    }
  }

  private addListener(
    target: EventTarget,
    type: string,
    listener: EventListenerOrEventListenerObject,
    options?: boolean | AddEventListenerOptions,
  ): void {
    target.addEventListener(type, listener, options);
    this.boundHandlers.push({ target, type, listener, options });
  }

  private clientToUv(
    clientX: number,
    clientY: number,
  ): [number, number] | null {
    if (!this.canvas) {
      return null;
    }
    const rect = this.canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) {
      return null;
    }
    const u = (clientX - rect.left) / rect.width;
    const v = (clientY - rect.top) / rect.height;
    return [Math.max(0, Math.min(1, u)), Math.max(0, Math.min(1, v))];
  }

  private attachInputListeners(canvas: HTMLCanvasElement): void {
    this.addListener(canvas, "contextmenu", (ev: Event) => {
      ev.preventDefault();
    });

    this.addListener(canvas, "pointerdown", (ev: Event) => {
      const pe = ev as PointerEvent;
      if (canvas.setPointerCapture) {
        try {
          canvas.setPointerCapture(pe.pointerId);
        } catch {
          // Ignore if synthetic event has no active pointer.
        }
      }
      canvas.focus?.();

      const isDragGesture =
        pe.button === 0 &&
        (this.interactionMode === "drag" || pe.altKey || pe.ctrlKey);

      if (isDragGesture) {
        const pick = this.rayPickAtClient(pe.clientX, pe.clientY);
        if (pick && pick.hit && (pick.entityId > 0 || pick.visualId > 0)) {
          const eid = pick.entityId || pick.visualId;
          this.setSelectedEntity(eid);
          this.lastPick = pick;
          this.config.onSelect?.(pick);
          const ent = this.getSceneEntities().find(
            (e) => e.entityId === eid || e.visualId === eid,
          );
          const anchorOffset: Vec3Tuple | null = ent
            ? [
                pick.hitPos[0] - ent.worldPose[0],
                pick.hitPos[1] - ent.worldPose[1],
                pick.hitPos[2] - ent.worldPose[2],
              ]
            : null;
          this.dragState = {
            entityId: eid,
            entityName: pick.name,
            anchor: [...pick.hitPos] as Vec3Tuple,
            anchorOffset,
            target: [...pick.hitPos] as Vec3Tuple,
            distance: Math.max(0.5, pick.distance || 3.0),
            startClientX: pe.clientX,
            startClientY: pe.clientY,
            lastClientX: pe.clientX,
            lastClientY: pe.clientY,
            lastPublishMs: 0,
            pointerId: pe.pointerId,
            timerId: setInterval(() => {
              if (this.dragState) {
                this.updateMouseDrag(
                  this.dragState.lastClientX,
                  this.dragState.lastClientY,
                );
              }
            }, Math.max(33, this.wrenchThrottleMs)),
          };
          this.pointerState = {
            pointerId: pe.pointerId,
            button: pe.button,
            downX: pe.clientX,
            downY: pe.clientY,
            lastX: pe.clientX,
            lastY: pe.clientY,
            moved: false,
            action: "drag",
          };
          canvas.style.cursor = "grabbing";
          this.config.onDragUpdate?.({
            active: true,
            entityId: eid,
            entityName: pick.name,
            anchor: [...pick.hitPos] as Vec3Tuple,
            target: [...pick.hitPos] as Vec3Tuple,
            force: [0, 0, 0],
          });
          return;
        }
      }

      const isGizmoMode =
        pe.button === 0 &&
        !pe.altKey &&
        !pe.ctrlKey &&
        (this.interactionMode === "translate" ||
          this.interactionMode === "rotate");

      if (isGizmoMode && this.selectedEntityId !== null) {
        const uv = this.clientToUv(pe.clientX, pe.clientY);
        const cam = this.getCameraPose();
        const pose = this.getEntityPose(this.selectedEntityId);
        if (uv && cam && pose && pose.found) {
          const ray = cameraRayFromUv(cam, uv[0], uv[1]);
          const scale = computeGizmoScale(pose, cam);
          const modeCode: GizmoModeCode =
            this.interactionMode === "translate"
              ? GIZMO_MODE.TRANSLATE
              : GIZMO_MODE.ROTATE;
          const hitAxis =
            modeCode === GIZMO_MODE.TRANSLATE
              ? hitTestTranslateGizmo(ray, pose.pos, scale)
              : hitTestRotateGizmo(ray, pose.pos, scale);
          if (hitAxis !== GIZMO_AXIS.NONE) {
            this.hoveredGizmoAxis = hitAxis;
            this.gizmoDrag = {
              entityId: pose.entityId || this.selectedEntityId,
              entityName: pose.name || this.lastPick?.name || "",
              mode: modeCode,
              axis: hitAxis,
              scale,
              startPos: [...pose.pos] as Vec3Tuple,
              startQuat: [...pose.quat] as QuatTuple,
              currentPos: [...pose.pos] as Vec3Tuple,
              currentQuat: [...pose.quat] as QuatTuple,
              startRay: ray,
              startClientX: pe.clientX,
              startClientY: pe.clientY,
              lastPublishMs: 0,
              pointerId: pe.pointerId,
            };
            this.pointerState = {
              pointerId: pe.pointerId,
              button: pe.button,
              downX: pe.clientX,
              downY: pe.clientY,
              lastX: pe.clientX,
              lastY: pe.clientY,
              moved: false,
              action: "gizmo",
            };
            canvas.style.cursor = "grabbing";
            this.setTransformGizmo(
              modeCode,
              true,
              pose.pos[0],
              pose.pos[1],
              pose.pos[2],
              pose.quat[0],
              pose.quat[1],
              pose.quat[2],
              pose.quat[3],
              scale,
              hitAxis,
            );
            return;
          }
        }
      }

      let action: ActivePointerState["action"] = "orbit";
      if (pe.button === 1 || pe.button === 2 || (pe.button === 0 && pe.shiftKey)) {
        action = "pan";
      } else if (pe.button === 0 && this.interactionMode === "select") {
        action = "select";
      } else if (pe.button === 0 && this.interactionMode === "drive") {
        action = "drive";
      } else if (pe.button === 0) {
        action = "orbit";
      }

      this.pointerState = {
        pointerId: pe.pointerId,
        button: pe.button,
        downX: pe.clientX,
        downY: pe.clientY,
        lastX: pe.clientX,
        lastY: pe.clientY,
        moved: false,
        action,
      };
    });

    this.addListener(canvas, "pointermove", (ev: Event) => {
      const pe = ev as PointerEvent;
      if (!this.pointerState) {
        if (
          this.selectedEntityId !== null &&
          (this.interactionMode === "translate" ||
            this.interactionMode === "rotate")
        ) {
          this.updateGizmoHover(pe.clientX, pe.clientY);
        }
        return;
      }
      if (this.pointerState.pointerId !== pe.pointerId) {
        return;
      }
      const dx = pe.clientX - this.pointerState.lastX;
      const dy = pe.clientY - this.pointerState.lastY;
      this.pointerState.lastX = pe.clientX;
      this.pointerState.lastY = pe.clientY;

      const totalDist = Math.hypot(
        pe.clientX - this.pointerState.downX,
        pe.clientY - this.pointerState.downY,
      );
      if (totalDist > 4) {
        this.pointerState.moved = true;
      }

      if (this.pointerState.action === "gizmo" && this.gizmoDrag) {
        this.updateGizmoDrag(pe.clientX, pe.clientY, pe.shiftKey);
      } else if (this.pointerState.action === "drag" && this.dragState) {
        this.updateMouseDrag(pe.clientX, pe.clientY);
      } else if (this.pointerState.action === "orbit") {
        this.orbitPanZoom(ORBIT_MODE.ORBIT, dx, dy);
      } else if (this.pointerState.action === "pan") {
        this.orbitPanZoom(ORBIT_MODE.PAN, dx, dy);
      }
    });

    const handlePointerFinish = (ev: Event) => {
      const pe = ev as PointerEvent;
      if (!this.pointerState || this.pointerState.pointerId !== pe.pointerId) {
        return;
      }
      if (canvas.releasePointerCapture) {
        try {
          canvas.releasePointerCapture(pe.pointerId);
        } catch {
          // Ignore synthetic events.
        }
      }

      const st = this.pointerState;
      this.pointerState = null;

      if (st.action === "gizmo") {
        this.endGizmoDrag();
        return;
      }

      if (st.action === "drag") {
        this.endMouseDrag();
        return;
      }

      if (!st.moved && st.button === 0 && st.action === "drive") {
        let pick = this.rayPickAtClient(pe.clientX, pe.clientY);
        if (!pick || !pick.hit) {
          pick = this.intersectGroundPlaneAtClient(pe.clientX, pe.clientY);
        }
        if (pick && pick.hit) {
          this.config.onDriveGoal?.(pick);
        }
        return;
      }

      if (!st.moved && st.button === 0 && (st.action === "orbit" || st.action === "select")) {
        const pick = this.rayPickAtClient(pe.clientX, pe.clientY);
        if (pick && pick.hit && (pick.entityId > 0 || pick.visualId > 0)) {
          const eid = pick.entityId || pick.visualId;
          this.lastPick = pick;
          this.setSelectedEntity(eid);
          this.config.onSelect?.(pick);
        } else {
          this.clearSelection();
        }
      }
    };

    this.addListener(canvas, "pointerup", handlePointerFinish);
    this.addListener(canvas, "pointercancel", handlePointerFinish);

    this.addListener(
      canvas,
      "wheel",
      (ev: Event) => {
        const we = ev as WheelEvent;
        we.preventDefault();
        this.orbitPanZoom(ORBIT_MODE.ZOOM, we.deltaX, we.deltaY);
      },
      { passive: false },
    );

    this.addListener(canvas, "keydown", (ev: Event) => {
      const ke = ev as KeyboardEvent;
      if (ke.key === "Escape") {
        if (this.gizmoDrag) {
          this.endGizmoDrag();
        } else if (this.dragState) {
          this.endMouseDrag();
        } else {
          this.clearSelection();
        }
      } else if (ke.key === "Home") {
        this.resetCamera();
      }
    });
  }

  private updateGizmoHover(clientX: number, clientY: number): void {
    if (this.selectedEntityId === null) return;
    const uv = this.clientToUv(clientX, clientY);
    const cam = this.getCameraPose();
    const pose = this.getEntityPose(this.selectedEntityId);
    if (!uv || !cam || !pose || !pose.found) return;
    const ray = cameraRayFromUv(cam, uv[0], uv[1]);
    const scale = computeGizmoScale(pose, cam);
    const modeCode: GizmoModeCode =
      this.interactionMode === "translate"
        ? GIZMO_MODE.TRANSLATE
        : GIZMO_MODE.ROTATE;
    const axis =
      modeCode === GIZMO_MODE.TRANSLATE
        ? hitTestTranslateGizmo(ray, pose.pos, scale)
        : hitTestRotateGizmo(ray, pose.pos, scale);
    if (axis !== this.hoveredGizmoAxis) {
      this.hoveredGizmoAxis = axis;
      this.setTransformGizmo(
        modeCode,
        true,
        pose.pos[0],
        pose.pos[1],
        pose.pos[2],
        pose.quat[0],
        pose.quat[1],
        pose.quat[2],
        pose.quat[3],
        scale,
        axis,
      );
      if (this.canvas) {
        this.canvas.style.cursor = axis !== GIZMO_AXIS.NONE ? "grab" : "default";
      }
    }
  }

  private updateGizmoDrag(
    clientX: number,
    clientY: number,
    shiftHeld: boolean,
  ): void {
    const drag = this.gizmoDrag;
    if (!drag) return;
    const uv = this.clientToUv(clientX, clientY);
    const cam = this.getCameraPose();
    if (!uv || !cam) return;
    const ray = cameraRayFromUv(cam, uv[0], uv[1]);

    if (drag.mode === GIZMO_MODE.TRANSLATE) {
      const snapMeters = shiftHeld ? 0.25 : 0;
      drag.currentPos = computeTranslateDragPos(
        ray,
        drag.startRay,
        drag.startPos,
        drag.axis,
        snapMeters,
      );
    } else if (drag.mode === GIZMO_MODE.ROTATE) {
      const snapRad = shiftHeld ? Math.PI / 12 : 0;
      drag.currentQuat = computeRotateDragQuat(
        ray,
        drag.startRay,
        drag.startPos,
        drag.startQuat,
        drag.axis,
        snapRad,
        clientX - drag.startClientX,
      );
    }

    this.setTransformGizmo(
      drag.mode,
      true,
      drag.currentPos[0],
      drag.currentPos[1],
      drag.currentPos[2],
      drag.currentQuat[0],
      drag.currentQuat[1],
      drag.currentQuat[2],
      drag.currentQuat[3],
      drag.scale,
      drag.axis,
    );

    const now = Date.now();
    if (now - drag.lastPublishMs >= 16) {
      drag.lastPublishMs = now;
      void this.setEntityPose(
        drag.entityId,
        drag.entityName,
        drag.currentPos,
        drag.currentQuat,
      );
    }
  }

  private endGizmoDrag(): void {
    const drag = this.gizmoDrag;
    this.gizmoDrag = null;
    this.hoveredGizmoAxis = GIZMO_AXIS.NONE;
    if (this.canvas) {
      this.canvas.style.cursor = "default";
    }
    if (drag) {
      void this.setEntityPose(
        drag.entityId,
        drag.entityName,
        drag.currentPos,
        drag.currentQuat,
      );
      this.setTransformGizmo(
        drag.mode,
        true,
        drag.currentPos[0],
        drag.currentPos[1],
        drag.currentPos[2],
        drag.currentQuat[0],
        drag.currentQuat[1],
        drag.currentQuat[2],
        drag.currentQuat[3],
        drag.scale,
        GIZMO_AXIS.NONE,
      );
    }
  }

  private intersectGroundPlaneAtClient(
    clientX: number,
    clientY: number,
    planeZ: number = 0,
  ): RayPickResult | null {
    const uv = this.clientToUv(clientX, clientY);
    const cam = this.getCameraPose();
    if (!uv || !cam) {
      return null;
    }
    const aspect =
      cam.aspect > 0
        ? cam.aspect
        : cam.height > 0
          ? cam.width / cam.height
          : 1.5;
    const hfov = Math.max(0.05, Math.min(3.0, cam.hfovRad || 1.0472));
    const tanHalfH = Math.tan(hfov * 0.5);
    const tanHalfV = tanHalfH / aspect;

    // Gazebo camera frame: +X forward, +Y left, +Z up
    const ndcX = 2 * uv[0] - 1;
    const ndcY = 1 - 2 * uv[1];
    const lx = 1.0;
    const ly = -ndcX * tanHalfH;
    const lz = ndcY * tanHalfV;
    const invLen = 1 / Math.hypot(lx, ly, lz);
    const vx = lx * invLen;
    const vy = ly * invLen;
    const vz = lz * invLen;

    // Rotate local ray direction by quaternion [qx, qy, qz, qw]
    const [qx, qy, qz, qw] = cam.quat;
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    const dx = vx + qw * tx + (qy * tz - qz * ty);
    const dy = vy + qw * ty + (qz * tx - qx * tz);
    const dz = vz + qw * tz + (qx * ty - qy * tx);

    if (Math.abs(dz) < 1e-5) {
      return null;
    }
    const t = (planeZ - cam.pos[2]) / dz;
    if (!Number.isFinite(t) || t <= 0.05 || t > 200) {
      return null;
    }
    const hx = cam.pos[0] + dx * t;
    const hy = cam.pos[1] + dy * t;
    return {
      hit: true,
      entityId: 0,
      visualId: 0,
      name: "ground_plane",
      hitPos: [hx, hy, planeZ],
      hitNormal: [0, 0, 1],
      distance: t,
    };
  }

  private unprojectDragPoint(
    clientX: number,
    clientY: number,
    drag: ActiveDragState,
  ): Vec3Tuple {
    const uv = this.clientToUv(clientX, clientY);
    if (
      uv &&
      this.wasm &&
      typeof this.wasm.unproject_drag_point === "function"
    ) {
      try {
        const raw = JSON.parse(
          this.wasm.unproject_drag_point(
            uv[0],
            uv[1],
            drag.anchor[0],
            drag.anchor[1],
            drag.anchor[2],
          ),
        );
        if (raw.ok && Array.isArray(raw.pos) && raw.pos.length === 3) {
          return [Number(raw.pos[0]), Number(raw.pos[1]), Number(raw.pos[2])];
        }
      } catch {
        // Fall through to screen-delta approximation.
      }
    }

    // Fallback: scale pixel displacement by pick distance in Gazebo Z-up (Y-left, Z-up).
    const rect = this.canvas?.getBoundingClientRect();
    const h = rect && rect.height > 0 ? rect.height : 720;
    const scale = (drag.distance * 1.15) / h;
    const dx = (clientX - drag.startClientX) * scale;
    const dy = (drag.startClientY - clientY) * scale;
    return [drag.anchor[0], drag.anchor[1] - dx, drag.anchor[2] + dy];
  }

  private resolveCurrentAnchor(drag: ActiveDragState): Vec3Tuple {
    if (drag.anchorOffset) {
      const ent = this.getSceneEntities().find(
        (e) => e.entityId === drag.entityId || e.visualId === drag.entityId,
      );
      if (ent) {
        return [
          ent.worldPose[0] + drag.anchorOffset[0],
          ent.worldPose[1] + drag.anchorOffset[1],
          ent.worldPose[2] + drag.anchorOffset[2],
        ];
      }
    }
    return drag.anchor;
  }

  private updateMouseDrag(clientX: number, clientY: number): void {
    const drag = this.dragState;
    if (!drag) {
      return;
    }
    drag.lastClientX = clientX;
    drag.lastClientY = clientY;
    const anchor = this.resolveCurrentAnchor(drag);
    const target = this.unprojectDragPoint(clientX, clientY, drag);
    drag.target = target;

    this.setForceArrow(
      true,
      anchor[0],
      anchor[1],
      anchor[2],
      target[0],
      target[1],
      target[2],
    );

    const dx = target[0] - anchor[0];
    const dy = target[1] - anchor[1];
    const dz = target[2] - anchor[2];
    let fx = dx * this.dragStiffness;
    let fy = dy * this.dragStiffness;
    let fz = dz * this.dragStiffness;
    const mag = Math.hypot(fx, fy, fz);
    if (mag > this.maxDragForce && mag > 1e-6) {
      const s = this.maxDragForce / mag;
      fx *= s;
      fy *= s;
      fz *= s;
    }

    const force: Vec3Tuple = [fx, fy, fz];
    this.config.onDragUpdate?.({
      active: true,
      entityId: drag.entityId,
      entityName: drag.entityName,
      anchor: [...anchor] as Vec3Tuple,
      target: [...target] as Vec3Tuple,
      force,
    });

    const now = Date.now();
    if (now - drag.lastPublishMs >= this.wrenchThrottleMs) {
      drag.lastPublishMs = now;
      void this.publishWrench({
        world: this.worldName || undefined,
        entityId: drag.entityId,
        entityName: drag.entityName,
        force,
        torque: [0, 0, 0],
        persistent: true,
      });
    }
  }

  private endMouseDrag(): void {
    const drag = this.dragState;
    this.dragState = null;
    if (drag && drag.timerId !== null) {
      clearInterval(drag.timerId);
    }
    this.setForceArrow(false, 0, 0, 0, 0, 0, 0);
    if (this.canvas) {
      this.canvas.style.cursor =
        this.interactionMode === "drag" ? "grab" : "default";
    }
    this.config.onDragUpdate?.({ active: false });
    if (drag) {
      void this.clearWrench(drag.entityId, drag.entityName);
    }
  }
}
