/**
 * Supported in-browser Wasm remote rendering engines.
 */
export type RemoteRendererKind = "bevy" | "filament";

/**
 * Quality tiers supported by Wire Protocol v2 Wasm renderers (Bevy & Filament).
 */
export type QualityTier = "low" | "medium" | "high" | "ultra";

/**
 * Interactive viewport tool mode.
 */
export type InteractionMode =
  | "orbit"
  | "select"
  | "translate"
  | "rotate"
  | "drag"
  | "drive";

/**
 * Orbit/pan/zoom mode codes matching Bevy `wasm_api::orbit_pan_zoom`.
 */
export const ORBIT_MODE = {
  ORBIT: 0,
  PAN: 1,
  ZOOM: 2,
} as const;

/**
 * Renderer feature flag bitmask matching `protocol_v2.rs` (`FEATURE_*`).
 */
export const RENDERER_FEATURE = {
  IBL: 1 << 0,
  SSAO: 1 << 1,
  BLOOM: 1 << 2,
  AGX: 1 << 3,
  SHADOWS: 1 << 4,
  MSAA: 1 << 5,
  GI: 1 << 6,
  EXPOSURE: 1 << 7,
  IBL_INTENSITY: 1 << 8,
  QUALITY_TIERS: 1 << 9,
} as const;

export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];
export type PoseTuple = [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
];

/**
 * Shared JS/Wasm API exported by `bevy_renderer/pkg/gz_bevy_renderer.js`
 * and `filament_renderer/wasm_dist/gz_filament_renderer.js`.
 */
export interface BevyWasmExports {
  default?: (moduleOrOptions?: any) => Promise<any>;
  start_bevy_v2?: (
    canvas_selector: string,
    ws_url: string,
    asset_base_url: string,
    env_map_url: string,
    quality: string,
  ) => void | Promise<void>;
  start_bevy_v2_sab?: (
    canvas_selector: string,
    sab_control: SharedArrayBuffer,
    sab_sensor_pool: SharedArrayBuffer,
    asset_base_url: string,
    env_map_url: string,
    quality: string,
  ) => void | Promise<void>;
  start_filament_v2?: (
    canvas_selector: string,
    ws_url: string,
    asset_base_url: string,
    env_map_url: string,
    quality: string,
  ) => void | Promise<void>;
  start_filament_v2_sab?: (
    canvas_selector: string,
    sab_control: SharedArrayBuffer,
    sab_sensor_pool: SharedArrayBuffer,
    asset_base_url: string,
    env_map_url: string,
    quality: string,
  ) => void | Promise<void>;
  set_env_map?: (url: string) => void;
  set_quality_tier: (tier: string) => void;
  set_feature: (mask: number, values: number) => void;
  set_exposure_ev: (ev: number) => void;
  set_ibl_intensity: (lux: number) => void;
  reset_defaults: () => void;
  set_camera_pose: (
    px: number,
    py: number,
    pz: number,
    qx: number,
    qy: number,
    qz: number,
    qw: number,
  ) => void;
  orbit_pan_zoom: (mode: number, dx: number, dy: number) => void;
  reset_camera: () => void;
  set_selected_entity: (entity_id: number) => void;
  clear_selection: () => void;
  set_force_arrow: (
    visible: boolean,
    sx: number,
    sy: number,
    sz: number,
    ex: number,
    ey: number,
    ez: number,
  ) => void;
  set_transform_gizmo?: (
    mode: number,
    visible: boolean,
    px: number,
    py: number,
    pz: number,
    qx: number,
    qy: number,
    qz: number,
    qw: number,
    scale: number,
    active_axis: number,
  ) => void;
  get_entity_pose_json?: (entity_id: number) => string;
  ray_pick: (u: number, v: number) => string;
  get_renderer_settings_json: () => string;
  get_live_stats_json: () => string;
  get_sensor_stats_json?: () => string;
  get_scene_entities_json?: () => string;
  get_camera_pose_json?: () => string;
  unproject_drag_point?: (
    u: number,
    v: number,
    ax: number,
    ay: number,
    az: number,
  ) => string;
  set_viewport_size?: (width: number, height: number) => void;
}

export type RemoteWasmExports = BevyWasmExports;

export interface RendererSettings {
  backend: string;
  tier: QualityTier;
  tierCode: number;
  featureFlags: number;
  supportedFeatures: number;
  exposureEv: number;
  iblIntensity: number;
  envMapUrl: string;
  giEnabled: boolean;
  ibl: boolean;
  ssao: boolean;
  bloom: boolean;
  agx: boolean;
  shadows: boolean;
  msaa: boolean;
  gi: boolean;
}

export interface LiveStats {
  fps: number;
  frameMs: number;
  visualCount: number;
  meshCount: number;
  lightCount: number;
  nodeCount: number;
  wsConnected: boolean;
  backend: string;
  tier: string;
  width: number;
  height: number;
  deltasReceived: number;
  pendingAssets?: number;
}

export interface RayPickResult {
  hit: boolean;
  entityId: number;
  visualId: number;
  name: string;
  hitPos: Vec3Tuple;
  hitNormal: Vec3Tuple;
  distance: number;
}

export interface CameraPoseInfo {
  pos: Vec3Tuple;
  quat: QuatTuple;
  hfovRad: number;
  aspect: number;
  width: number;
  height: number;
}

export interface SceneEntityInfo {
  entityId: number;
  visualId: number;
  nodeId: number;
  parentId: number;
  name: string;
  isVisual: boolean;
  worldPose: PoseTuple;
  aabbMin?: Vec3Tuple;
  aabbMax?: Vec3Tuple;
}

export interface EntityPoseInfo {
  found: boolean;
  entityId: number;
  name: string;
  pos: Vec3Tuple;
  quat: QuatTuple;
  aabbMin: Vec3Tuple;
  aabbMax: Vec3Tuple;
  radius: number;
}

export interface EntityPoseUpdate {
  entityId: number;
  entityName: string;
  position: Vec3Tuple;
  orientation: QuatTuple;
}

export interface WorkerLogEntry {
  level: "info" | "warn" | "error";
  source: string;
  message: string;
}

export interface BridgeInfo {
  session: string;
  world: string;
  wsUrl?: string;
  gzWsPort?: number;
  connectedClients?: number;
  authoritativePresent?: boolean;
  worldEpoch?: number;
  replayedNodes?: number;
  wrenchEnabled?: boolean;
}

export interface WrenchPayload {
  world?: string;
  entityId: number;
  entityName?: string;
  entityType?: number;
  force: Vec3Tuple;
  torque?: Vec3Tuple;
  forceOffset?: Vec3Tuple;
  persistent?: boolean;
}

export interface WorldControlCommand {
  world?: string;
  pause?: boolean;
  step?: boolean;
  multiStep?: number;
  resetAll?: boolean;
}

export interface BevyWasmSceneConfig {
  /** Which Wasm rendering engine to load ("bevy" WebGPU or "filament" WebGL2). Defaults to "bevy". */
  renderer?: RemoteRendererKind;
  /** ID of the HTML element hosting the WebGPU/WebGL2 canvas. Defaults to "gz-scene". */
  elementId?: string;
  /** Direct HTMLElement container (takes precedence over elementId). */
  container?: HTMLElement;
  /** Wire Protocol v2 WebSocket URL. Defaults to same-origin `/ws/render/v2/default`. */
  remoteRenderUrl?: string;
  /** Optional SharedArrayBuffer control ring for zero-copy serverless SAB mode (Phase W2/W3). */
  sabControl?: SharedArrayBuffer;
  /** Optional SharedArrayBuffer sensor pool for zero-copy serverless SAB mode (Phase W2/W3). */
  sabSensorPool?: SharedArrayBuffer;
  /** HTTP base URL for `/assets/` and `/api/`. Defaults to `window.location.origin`. */
  assetBaseUrl?: string;
  /** Optional HDR environment map URL or URI. */
  envMapUrl?: string;
  /** URL directory containing the Wasm JS/Wasm artifacts. Defaults to `"/pkg"` (bevy) or `"/filament_pkg"` (filament). */
  wasmPkgUrl?: string;
  /** Optional JS entrypoint filename inside `wasmPkgUrl`. Defaults to `gz_bevy_renderer.js` or `gz_filament_renderer.js`. */
  wasmModuleName?: string;
  /** Initial quality tier. Defaults to `"medium"`. */
  quality?: QualityTier;
  /** Optional world name for wrench and world control APIs. */
  worldName?: string;
  /** Optional gzweb Transport instance for topic/service integration. */
  transport?: any;
  /** Spring stiffness (N/m) for MouseDrag force vector. Defaults to 40. */
  dragStiffness?: number;
  /** Maximum MouseDrag force magnitude (N). Defaults to 500. */
  maxDragForce?: number;
  /** Minimum interval (ms) between MouseDrag wrench posts. Defaults to 33. */
  wrenchThrottleMs?: number;
  /** Optional custom ES module loader (for tests or custom bundlers). */
  wasmModuleLoader?: (moduleUrl: string) => Promise<BevyWasmExports>;
  /** Optional custom fetch implementation (for tests). */
  fetchFn?: typeof fetch;
  /** Called whenever selection changes via canvas click or API. */
  onSelect?: (pick: RayPickResult | null) => void;
  /** Called when the user clicks a 3D target point in "drive" (Click-to-Drive) mode. */
  onDriveGoal?: (pick: RayPickResult) => void;
  /** Called on connection / lifecycle status changes. */
  onStatusChange?: (status: string) => void;
  /** Called when initialization or runtime errors occur. */
  onError?: (error: Error) => void;
  /** Called whenever MouseDrag computes a wrench (before/alongside bridge publish). */
  onWrench?: (payload: WrenchPayload) => void;
  /** Called whenever a Translate/Rotate gizmo drag updates an entity pose. */
  onSetPose?: (update: EntityPoseUpdate) => void;
  /** Called on drag state change (active, start/end world coords, force). */
  onDragUpdate?: (state: {
    active: boolean;
    entityId?: number;
    entityName?: string;
    anchor?: Vec3Tuple;
    target?: Vec3Tuple;
    force?: Vec3Tuple;
  }) => void;
}

export type RemoteWasmSceneConfig = BevyWasmSceneConfig;
