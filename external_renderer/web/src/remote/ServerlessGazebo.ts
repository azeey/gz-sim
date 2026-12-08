import {
  clearVirtualAssets,
  installGlobalAssetResolver,
  loadStaticAssetMap,
  registerVirtualAssets,
  resolveEnvMapUrl,
  StaticAssetMap,
  VirtualAssetEntry,
} from "./AssetResolver";
import {
  BevyWasmScene,
  eulerRpyToQuat,
  parseCameraPoseParam,
} from "./BevyWasmScene";
import {
  LoadedPluginInfo,
  MessagePortLike,
  MessagePortTransport,
  TopicInfo,
} from "./MessagePortTransport";
import {
  createSabControl,
  createSabSensorPool,
  isSharedArrayBufferAvailable,
  readSabControlHeader,
  SAB_CONTROL_DEFAULT_BYTES,
  SAB_SENSOR_POOL_DEFAULT_BYTES,
  SabControlHeaderInfo,
} from "./SabRing";
import { SceneTreeEntityInfo } from "./SceneTree";
import {
  BevyWasmExports,
  EntityPoseUpdate,
  PoseTuple,
  QualityTier,
  QuatTuple,
  RayPickResult,
  RemoteRendererKind,
  Vec3Tuple,
  WorkerLogEntry,
} from "./types";

export interface WorkerLike {
  postMessage(message: any, transfer?: any[]): void;
  terminate(): void;
  onmessage: ((ev: any) => void) | null;
  onerror: ((ev: any) => void) | null;
}

export interface ServerlessWorldPreset {
  id: string;
  label: string;
  worldName: string;
  sdfUrl: string;
  envMapUrl?: string;
  cameraPose?: string;
  iblIntensity?: number;
  exposureEv?: number;
  hasSensors?: boolean;
  hasDiffDrive?: boolean;
  demoGoal?: Vec3Tuple;
}

export const SERVERLESS_WORLD_PRESETS: Record<string, ServerlessWorldPreset> = {
  shapes: {
    id: "shapes",
    label: "Shapes (MuJoCo Physics)",
    worldName: "shapes",
    sdfUrl: "/worlds/shapes.sdf",
    cameraPose: "5.0 -5.0 3.0 0.0 0.42 2.356",
    iblIntensity: 450,
    exposureEv: 9.7,
    hasSensors: false,
    hasDiffDrive: false,
  },
  damaged_helmet: {
    id: "damaged_helmet",
    label: "Damaged Helmet (PBR + HDRI)",
    worldName: "damaged_helmet",
    sdfUrl: "/worlds/damaged_helmet.sdf",
    envMapUrl: "/assets/resolve?uri=brown_photostudio_02_2k.hdr",
    cameraPose: "0 -3.2 0.15 0 0.05 1.5708",
    iblIntensity: 1000,
    exposureEv: 9.7,
    hasSensors: false,
    hasDiffDrive: false,
  },
  mobile_robot: {
    id: "mobile_robot",
    label: "Mobile Robot (RGB-D + 3D Lidar)",
    worldName: "mobile_robot_sensors",
    sdfUrl: "/worlds/mobile_robot_sensors.sdf",
    cameraPose: "5.5 -5.5 3.8 0.0 0.48 2.356",
    iblIntensity: 450,
    exposureEv: 9.7,
    hasSensors: true,
    hasDiffDrive: true,
    demoGoal: [1.8, 1.8, 0.0],
  },
  warehouse: {
    id: "warehouse",
    label: "Warehouse Intralogistics (487k tris)",
    worldName: "warehouse_intralogistics",
    sdfUrl: "/worlds/warehouse_intralogistics.sdf",
    envMapUrl: "/assets/resolve?uri=warehouse_probe.hdr",
    cameraPose: "7.4 -9.2 4.55 0.0 0.21 2.22",
    iblIntensity: 450,
    exposureEv: 9.7,
    hasSensors: true,
    hasDiffDrive: true,
    demoGoal: [-0.6, -3.6, 0.0],
  },
};

export interface OdometryData {
  topic: string;
  x: number;
  y: number;
  z: number;
  yaw: number;
  linearVel: number;
  angularVel: number;
  timestampMs: number;
}

export interface CmdVelData {
  topic: string;
  linearX: number;
  angularZ: number;
  timestampMs: number;
}

export interface NavGoalData {
  topic: string;
  x: number;
  y: number;
  z: number;
  yaw: number;
  reached: boolean;
  timestampMs: number;
}

export interface TopicCounters {
  cmdPose: number;
  cmdVel: number;
  odom: number;
  reachedPose: number;
}

export interface WorldStats {
  simTime: number;
  realTime: number;
  iterations: number;
  paused: boolean;
  rtf: number;
  stepSize: number;
  sensorsEnabled?: boolean;
}

export interface SensorImageFrame {
  topic: string;
  width: number;
  height: number;
  pixelFormat: string;
  data: Uint8Array;
  timestampMs: number;
}

export interface SensorDepthFrame {
  topic: string;
  width: number;
  height: number;
  minDepth: number;
  maxDepth: number;
  data: Float32Array;
  timestampMs: number;
}

export interface SensorLidarFrame {
  topic: string;
  width: number;
  height: number;
  hMin: number;
  hMax: number;
  vMin: number;
  vMax: number;
  rangeMin: number;
  rangeMax: number;
  ranges?: Float32Array;
  points?: Float32Array;
  hitCount: number;
  timestampMs: number;
}

export interface VirtualFileEntry {
  path: string;
  bytes: Uint8Array;
}

export interface CustomWorldSpec {
  worldName: string;
  sdfXml: string;
  envMapUrl?: string;
  cameraPose?: PoseTuple | string | null;
  iblIntensity?: number | null;
  exposureEv?: number | null;
  virtualFiles?: VirtualFileEntry[];
  virtualAssets?: ReadonlyMap<string, VirtualAssetEntry>;
  virtualAliasMap?: Readonly<Record<string, string>>;
  warnings?: string[];
  paused?: boolean;
}

export interface ServerlessGazeboConfig {
  /** Rendering engine to mount ("bevy" WebGPU or "filament" WebGL2). Defaults to "bevy". */
  renderer?: RemoteRendererKind;
  elementId?: string;
  container?: HTMLElement;
  /** URL of the Emscripten gz-sim + MuJoCo Worker entry script. Defaults to `/wasm_sim/gz_sim_worker.js`. */
  workerUrl?: string;
  /** URL directory of the Bevy WebGPU Wasm pkg (or override for selected renderer). Defaults to `/pkg`. */
  wasmPkgUrl?: string;
  /** URL directory of the Filament WebGL2 Wasm pkg. Defaults to `/filament_pkg`. */
  filamentPkgUrl?: string;
  /** HTTP origin/base for static assets. Defaults to `window.location.origin`. */
  assetBaseUrl?: string;
  /** Optional static asset map URL (defaults to `/assets/asset-map.json`). Pass `""` to skip fetch. */
  assetMapUrl?: string;
  /** Optional pre-loaded static asset map (skips fetching `assetMapUrl`). */
  staticAssetMap?: StaticAssetMap | null;
  /** Optional HDR environment map URL. */
  envMapUrl?: string;
  /** Initial rendering quality tier. Defaults to `"medium"`. */
  quality?: QualityTier;
  /** Initial world name. Defaults to `"shapes"`. */
  worldName?: string;
  /** Optional static SDF URL to fetch and pass to the Worker. */
  sdfUrl?: string;
  /** Optional raw SDF XML string (skips fetching `sdfUrl`). */
  sdfXml?: string;
  /** Start simulation paused. Defaults to `false`. */
  paused?: boolean;
  /** Initial sensor rendering enabled state (`set_sensors_enabled` on Worker). Defaults to `true`. */
  sensorsEnabled?: boolean;
  /** Byte size of `sab_control` (default 16 MiB). */
  sabControlBytes?: number;
  /** Byte size of `sab_sensor_pool` (default 64 MiB). */
  sabSensorPoolBytes?: number;
  /** Optional initial camera pose `[px, py, pz, qx, qy, qz, qw]`. */
  cameraPose?: PoseTuple | null;
  /** Optional initial IBL intensity (lux). */
  iblIntensity?: number | null;
  /** Optional initial exposure (EV100). */
  exposureEv?: number | null;
  /** Optional gzweb `Transport` instance (if omitted, uses zero-dep `MessagePortTransport`). */
  transport?: any;
  /** Optional Worker constructor override (for tests). */
  workerFactory?: (url: string) => WorkerLike;
  /** Optional MessageChannel factory override (for tests). */
  channelFactory?: () => { port1: MessagePortLike; port2: MessagePortLike };
  /** Optional Bevy Wasm module loader override (for tests). */
  wasmModuleLoader?: (moduleUrl: string) => Promise<BevyWasmExports>;
  /** Optional fetch override (for tests). */
  fetchFn?: typeof fetch;
  onStatusChange?: (status: string) => void;
  onError?: (error: Error) => void;
  onSelect?: (pick: RayPickResult | null) => void;
  onDragUpdate?: (state: {
    active: boolean;
    entityId?: number;
    entityName?: string;
    anchor?: Vec3Tuple;
    target?: Vec3Tuple;
    force?: Vec3Tuple;
  }) => void;
  onStats?: (stats: WorldStats) => void;
  onRgbFrame?: (frame: SensorImageFrame) => void;
  onDepthFrame?: (frame: SensorDepthFrame) => void;
  onLidarFrame?: (frame: SensorLidarFrame) => void;
  onTopics?: (topics: TopicInfo[]) => void;
  onPlugins?: (plugins: LoadedPluginInfo[]) => void;
  onSceneTree?: (entities: SceneTreeEntityInfo[]) => void;
  onWarnings?: (warnings: string[]) => void;
  onOdom?: (odom: OdometryData) => void;
  onCmdVel?: (cmd: CmdVelData) => void;
  onDriveGoal?: (goal: NavGoalData) => void;
  onPoseChange?: (update: EntityPoseUpdate) => void;
  onLog?: (entry: WorkerLogEntry) => void;
}

function defaultAssetBaseUrl(): string {
  if (typeof window !== "undefined" && window.location) {
    return window.location.origin;
  }
  return "http://127.0.0.1:8080";
}

function toUint8Array(raw: any): Uint8Array | null {
  if (!raw) return null;
  if (raw instanceof Uint8Array) return raw;
  if (raw instanceof Uint8ClampedArray) {
    return new Uint8Array(raw.buffer, raw.byteOffset, raw.byteLength);
  }
  if (raw instanceof ArrayBuffer) return new Uint8Array(raw);
  if (ArrayBuffer.isView(raw)) {
    return new Uint8Array(raw.buffer, raw.byteOffset, raw.byteLength);
  }
  if (Array.isArray(raw)) return new Uint8Array(raw);
  return null;
}

function toFloat32Array(raw: any): Float32Array | null {
  if (!raw) return null;
  if (raw instanceof Float32Array) return raw;
  if (raw instanceof ArrayBuffer) return new Float32Array(raw);
  if (ArrayBuffer.isView(raw)) {
    return new Float32Array(
      raw.buffer,
      raw.byteOffset,
      Math.floor(raw.byteLength / 4),
    );
  }
  if (Array.isArray(raw)) return new Float32Array(raw);
  return null;
}

/**
 * 100% Serverless In-Browser Gazebo orchestrator (Phase W3).
 *
 * Allocates standalone `sab_control` (16 MiB) + `sab_sensor_pool` (64 MiB),
 * mounts Bevy 0.20 WebGPU Wasm in zero-copy SAB mode (`start_bevy_v2_sab`),
 * boots the Emscripten `gz-sim` + MuJoCo Web Worker, and routes topics,
 * `MouseDrag` wrenches, simulation controls, and live RGB-D + 3D Lidar frames
 * over `MessagePort` — zero native backend server required.
 */
export class ServerlessGazebo {
  private readonly config: ServerlessGazeboConfig;
  private readonly rendererKind: RemoteRendererKind;
  private readonly workerUrl: string;
  private readonly assetBaseUrl: string;

  private sabControl: SharedArrayBuffer | null = null;
  private sabSensorPool: SharedArrayBuffer | null = null;
  private portTransport: MessagePortTransport;
  private externalTransport: any = null;
  private scene: BevyWasmScene | null = null;
  private worker: WorkerLike | null = null;

  private worldName: string;
  private status: string = "disconnected";
  private worldReadySeq: number = 0;
  private booted: boolean = false;
  private destroyed: boolean = false;
  private sensorsEnabled: boolean = true;
  private latestStats: WorldStats | null = null;
  private latestRgb: SensorImageFrame | null = null;
  private latestDepth: SensorDepthFrame | null = null;
  private latestLidar: SensorLidarFrame | null = null;
  private loadedPlugins: LoadedPluginInfo[] = [];
  private sceneTreeEntities: SceneTreeEntityInfo[] = [];
  private latestWarnings: string[] = [];
  private staticAssetMap: StaticAssetMap | null = null;
  private isCustomWorldActive: boolean = false;
  private customCameraOverrideApplied: boolean = false;
  private latestOdom: OdometryData | null = null;
  private latestCmdVel: CmdVelData | null = null;
  private activeGoal: NavGoalData | null = null;
  private topicCounts: TopicCounters = {
    cmdPose: 0,
    cmdVel: 0,
    odom: 0,
    reachedPose: 0,
  };
  private cmdPoseTopic: string = "/cmd_pose";
  private cmdVelTopic: string = "/cmd_vel";
  private topicUnsubs: Array<() => void> = [];
  private subscribedTopics = new Set<string>();

  constructor(config: ServerlessGazeboConfig = {}) {
    this.config = config;
    this.rendererKind = config.renderer === "filament" ? "filament" : "bevy";
    this.workerUrl = config.workerUrl ?? "/wasm_sim/gz_sim_worker.js";
    this.assetBaseUrl = (config.assetBaseUrl ?? defaultAssetBaseUrl()).replace(
      /\/$/,
      "",
    );
    this.worldName = config.worldName ?? "shapes";
    this.sensorsEnabled = config.sensorsEnabled ?? true;
    this.portTransport = new MessagePortTransport();
    this.externalTransport = config.transport ?? null;
  }

  public getRendererKind(): RemoteRendererKind {
    return this.rendererKind;
  }

  public getSensorStats(): Record<string, any> | null {
    return this.scene?.getSensorStats() ?? null;
  }

  public getStatus(): string {
    return this.status;
  }

  /**
   * Monotonically increments every time the MuJoCo Wasm Worker finishes
   * loading a world and emits a `ready` message. Allows UI loading overlays
   * to distinguish the new world's `ready` signal from a previous world.
   */
  public getWorldReadySeq(): number {
    return this.worldReadySeq;
  }

  public isBooted(): boolean {
    return this.booted;
  }

  public getWorldName(): string {
    return this.worldName;
  }

  public getScene(): BevyWasmScene | null {
    return this.scene;
  }

  public getTransport(): MessagePortTransport {
    return this.portTransport;
  }

  public getSabControl(): SharedArrayBuffer | null {
    return this.sabControl;
  }

  public getSabSensorPool(): SharedArrayBuffer | null {
    return this.sabSensorPool;
  }

  public getSabHeader(): SabControlHeaderInfo | null {
    return this.sabControl ? readSabControlHeader(this.sabControl) : null;
  }

  public getLatestStats(): WorldStats | null {
    return this.latestStats;
  }

  public getLatestRgbFrame(): SensorImageFrame | null {
    return this.latestRgb;
  }

  public getLatestDepthFrame(): SensorDepthFrame | null {
    return this.latestDepth;
  }

  public getLatestLidarFrame(): SensorLidarFrame | null {
    return this.latestLidar;
  }

  public getLoadedPlugins(): LoadedPluginInfo[] {
    return this.loadedPlugins;
  }

  public getSceneTreeEntities(): SceneTreeEntityInfo[] {
    return this.sceneTreeEntities;
  }

  public getLatestWarnings(): string[] {
    return this.latestWarnings;
  }

  public getStaticAssetMap(): StaticAssetMap | null {
    return this.staticAssetMap;
  }

  public getLatestOdom(): OdometryData | null {
    return this.latestOdom;
  }

  public getLatestCmdVel(): CmdVelData | null {
    return this.latestCmdVel;
  }

  public getActiveGoal(): NavGoalData | null {
    return this.activeGoal;
  }

  public getTopicCounts(): TopicCounters {
    return { ...this.topicCounts };
  }

  public getNavTopics(): { cmdPose: string; cmdVel: string } {
    return { cmdPose: this.cmdPoseTopic, cmdVel: this.cmdVelTopic };
  }

  public isSensorsEnabled(): boolean {
    return this.sensorsEnabled;
  }

  /**
   * Enables or disables GPU/CPU sensor rendering (`SensorBatchTrigger` RPCs)
   * inside the MuJoCo Wasm Worker. When disabled, sensor CPU/GPU cost drops to 0%.
   */
  public setSensorsEnabled(enabled: boolean): void {
    const next = Boolean(enabled);
    this.sensorsEnabled = next;
    if (this.booted) {
      this.portTransport.postRaw({
        type: "set_sensors_enabled",
        enabled: next,
      });
    }
  }

  /**
   * Allocates SAB rings, mounts Bevy WebGPU in SAB mode, spawns the MuJoCo
   * `gz-sim` Web Worker, and wires `MessagePort` topics.
   */
  public async boot(): Promise<void> {
    if (this.booted) {
      return;
    }
    this.destroyed = false;
    this.setStatus("initializing");

    if (!isSharedArrayBufferAvailable()) {
      const err = new Error(
        "SharedArrayBuffer is unavailable. Ensure COOP (same-origin) and COEP (require-corp) headers are active.",
      );
      this.setStatus("error");
      this.config.onError?.(err);
      throw err;
    }

    try {
      // 0. Load static /assets/asset-map.json BEFORE booting Filament or Bevy
      //    so globalThis.__gzResolveAssetUrl(uri) resolves assets directly with
      //    zero /assets/resolve round-trips on static hosts (Netlify --no-build).
      if (this.config.staticAssetMap !== undefined) {
        this.staticAssetMap = this.config.staticAssetMap;
      } else if (this.config.assetMapUrl !== "") {
        const mapUrl = this.config.assetMapUrl ?? "/assets/asset-map.json";
        this.staticAssetMap = await loadStaticAssetMap(
          mapUrl,
          this.config.fetchFn,
        );
      }
      installGlobalAssetResolver(this.staticAssetMap);

      this.sabControl = createSabControl(
        this.config.sabControlBytes ?? SAB_CONTROL_DEFAULT_BYTES,
      );
      this.sabSensorPool = createSabSensorPool(
        this.config.sabSensorPoolBytes ?? SAB_SENSOR_POOL_DEFAULT_BYTES,
      );

      // 1. Mount Wasm renderer (Bevy WebGPU or Filament WebGL2) in SAB mode
      //    FIRST so it is ready to consume sim_to_ren deltas & answer Handshake.
      const pkgUrl =
        this.rendererKind === "filament"
          ? this.config.filamentPkgUrl ??
            this.config.wasmPkgUrl ??
            "/filament_pkg"
          : this.config.wasmPkgUrl ?? "/pkg";

      const resolvedEnvMapUrl = resolveEnvMapUrl(
        this.config.envMapUrl,
        this.staticAssetMap,
      );

      this.scene = new BevyWasmScene({
        renderer: this.rendererKind,
        elementId: this.config.elementId ?? "gz-scene",
        container: this.config.container,
        sabControl: this.sabControl,
        sabSensorPool: this.sabSensorPool,
        assetBaseUrl: this.assetBaseUrl,
        envMapUrl: resolvedEnvMapUrl,
        wasmPkgUrl: pkgUrl,
        quality: this.config.quality ?? "medium",
        worldName: this.worldName,
        transport: this.portTransport,
        wasmModuleLoader: this.config.wasmModuleLoader,
        fetchFn: this.config.fetchFn,
        onSelect: this.config.onSelect,
        onDriveGoal: (pick: RayPickResult) => {
          this.sendDriveGoal(pick.hitPos[0], pick.hitPos[1], 0);
        },
        onDragUpdate: this.config.onDragUpdate,
        onSetPose: this.config.onPoseChange,
        onError: this.config.onError,
      });

      await this.scene.mount();
      if (this.destroyed) {
        return;
      }

      this.applyViewOverrides(
        this.config.cameraPose,
        this.config.iblIntensity,
        this.config.exposureEv,
      );

      // 2. Fetch SDF XML (optional; falls back gracefully to sdfUrl if unavailable).
      const sdfXml =
        this.config.sdfXml ?? (await this.fetchSdfXml(this.config.sdfUrl));

      // 3. Create MessageChannel and connect MessagePortTransport (and optional Transport.ts).
      const channel = this.createChannel();
      this.portTransport.connect(channel.port1);
      if (
        this.externalTransport &&
        typeof this.externalTransport.connectMessagePort === "function"
      ) {
        // Optional secondary listener mirror when caller also passes Transport.ts.
        // Primary port1 stays owned by portTransport.
      }

      this.portTransport.onStatus((st) => {
        if (st === "error") {
          this.setStatus("error");
        }
      });

      this.portTransport.onReady(() => {
        this.worldReadySeq += 1;
        const w = this.portTransport.getWorld();
        if (w) {
          this.worldName = w;
          this.scene?.setWorldName(w);
        }
        const topics = this.portTransport.getAvailableTopics();
        const plugins = this.portTransport.getLoadedPlugins();
        const treeEntities = this.portTransport.getSceneTreeEntities();
        const warnings = this.portTransport.getReadyWarnings();
        const readyCam = this.portTransport.getReadyCameraPose();

        this.loadedPlugins = plugins;
        if (treeEntities.length > 0) {
          this.sceneTreeEntities = treeEntities;
          this.config.onSceneTree?.(treeEntities);
        }
        if (warnings.length > 0) {
          this.latestWarnings = warnings;
          this.config.onWarnings?.(warnings);
        }
        if (
          this.isCustomWorldActive &&
          !this.customCameraOverrideApplied &&
          readyCam
        ) {
          const parsedReadyCam = Array.isArray(readyCam)
            ? parseCameraPoseParam(readyCam.join(" "))
            : parseCameraPoseParam(readyCam);
          if (parsedReadyCam) {
            this.applyViewOverrides(parsedReadyCam, null, null);
          }
        }
        this.detectNavTopics(topics, plugins);
        this.config.onTopics?.(topics);
        this.config.onPlugins?.(plugins);
        this.subscribeDiscoveredTopics(topics, plugins);
        this.setStatus("ready");
      });

      this.portTransport.onSceneInfo((payload) => {
        this.handleSceneInfo(payload);
      });

      this.portTransport.onError((msg) => {
        this.config.onError?.(new Error(msg));
      });

      this.portTransport.onLog((entry) => {
        this.config.onLog?.(entry);
      });

      this.subscribeDefaultWorldTopics(this.worldName);

      // 4. Boot the Emscripten gz-sim + MuJoCo Web Worker.
      const worker = this.spawnWorker(this.workerUrl);
      this.worker = worker;
      worker.onerror = (ev: any) => {
        const msg = ev?.message || "gz-sim Wasm Worker error";
        this.setStatus("error");
        this.config.onError?.(new Error(msg));
      };

      const transfer: any[] = [];
      if (
        typeof MessagePort !== "undefined" &&
        channel.port2 instanceof MessagePort
      ) {
        transfer.push(channel.port2);
      }

      worker.postMessage(
        {
          type: "init",
          sabControl: this.sabControl,
          sabSensorPool: this.sabSensorPool,
          port: channel.port2,
          worldName: this.worldName,
          sdfXml: sdfXml ?? undefined,
          sdfUrl: this.config.sdfUrl,
          assetBaseUrl: this.assetBaseUrl,
          paused: this.config.paused ?? false,
          sensorsEnabled: this.sensorsEnabled,
        },
        transfer,
      );

      this.booted = true;
      if (this.status === "initializing") {
        this.setStatus("running");
      }
    } catch (rawErr) {
      const err = rawErr instanceof Error ? rawErr : new Error(String(rawErr));
      this.setStatus("error");
      this.config.onError?.(err);
      throw err;
    }
  }

  /**
   * Switches worlds live inside the running MuJoCo Wasm Worker without
   * tearing down the Bevy WebGPU canvas context.
   */
  public async loadWorld(
    presetOrSpec:
      | string
      | (Partial<ServerlessWorldPreset> & { worldName: string }),
  ): Promise<void> {
    const spec: ServerlessWorldPreset =
      typeof presetOrSpec === "string"
        ? SERVERLESS_WORLD_PRESETS[presetOrSpec] ?? {
            id: presetOrSpec,
            label: presetOrSpec,
            worldName: presetOrSpec,
            sdfUrl: `/worlds/${presetOrSpec}.sdf`,
          }
        : {
            id: presetOrSpec.id ?? presetOrSpec.worldName,
            label: presetOrSpec.label ?? presetOrSpec.worldName,
            worldName: presetOrSpec.worldName,
            sdfUrl: presetOrSpec.sdfUrl ?? `/worlds/${presetOrSpec.worldName}.sdf`,
            envMapUrl: presetOrSpec.envMapUrl,
            cameraPose: presetOrSpec.cameraPose,
            iblIntensity: presetOrSpec.iblIntensity,
            exposureEv: presetOrSpec.exposureEv,
            hasSensors: presetOrSpec.hasSensors,
            hasDiffDrive: presetOrSpec.hasDiffDrive,
          };

    clearVirtualAssets();
    this.isCustomWorldActive = false;
    this.customCameraOverrideApplied = false;
    this.latestWarnings = [];
    this.worldName = spec.worldName;
    this.scene?.setWorldName(spec.worldName);
    this.scene?.clearSelection();
    this.latestStats = null;
    this.latestRgb = null;
    this.latestDepth = null;
    this.latestLidar = null;
    this.loadedPlugins = [];
    this.sceneTreeEntities = [];
    this.latestOdom = null;
    this.latestCmdVel = null;
    this.activeGoal = null;
    this.topicCounts = { cmdPose: 0, cmdVel: 0, odom: 0, reachedPose: 0 };
    this.cmdPoseTopic = "/cmd_pose";
    this.cmdVelTopic = "/cmd_vel";

    this.clearTopicSubscriptions();
    this.subscribeDefaultWorldTopics(spec.worldName);

    const sdfXml = await this.fetchSdfXml(spec.sdfUrl);
    if (this.booted) {
      this.setStatus("running");
    }
    this.portTransport.postRaw({
      type: "load_world",
      worldName: spec.worldName,
      sdfXml: sdfXml ?? undefined,
      sdfUrl: spec.sdfUrl,
      assetBaseUrl: this.assetBaseUrl,
      paused: false,
      sensorsEnabled: this.sensorsEnabled,
    });

    const parsedPose = parseCameraPoseParam(spec.cameraPose);
    this.scene?.setEnvMap(
      resolveEnvMapUrl(spec.envMapUrl, this.staticAssetMap),
    );
    this.applyViewOverrides(
      parsedPose,
      spec.iblIntensity ?? null,
      spec.exposureEv ?? null,
    );
  }

  /**
   * Loads an arbitrary client-side uploaded SDF world (e.g. from `ZipWorldLoader`)
   * with optional virtual collision files (`virtualFiles`) written to MuJoCo MEMFS
   * without tearing down the active WebGPU/WebGL2 renderer.
   */
  public async loadCustomWorld(spec: CustomWorldSpec): Promise<void> {
    if (spec.virtualAssets && spec.virtualAssets.size > 0) {
      clearVirtualAssets();
      registerVirtualAssets(spec.virtualAssets, spec.virtualAliasMap ?? {});
    }
    this.isCustomWorldActive = true;
    this.worldName = spec.worldName || "uploaded_world";
    this.scene?.setWorldName(this.worldName);
    this.scene?.clearSelection();
    this.latestStats = null;
    this.latestRgb = null;
    this.latestDepth = null;
    this.latestLidar = null;
    this.loadedPlugins = [];
    this.sceneTreeEntities = [];
    this.latestWarnings = spec.warnings ? [...spec.warnings] : [];
    this.latestOdom = null;
    this.latestCmdVel = null;
    this.activeGoal = null;
    this.topicCounts = { cmdPose: 0, cmdVel: 0, odom: 0, reachedPose: 0 };
    this.cmdPoseTopic = "/cmd_pose";
    this.cmdVelTopic = "/cmd_vel";

    this.clearTopicSubscriptions();
    this.subscribeDefaultWorldTopics(this.worldName);

    const virtualFilesPayload = Array.isArray(spec.virtualFiles)
      ? spec.virtualFiles.map((vf) => ({
          path: vf.path,
          bytes: vf.bytes,
        }))
      : undefined;

    if (this.booted) {
      this.setStatus("running");
    }
    this.portTransport.postRaw({
      type: "load_world",
      worldName: this.worldName,
      sdfXml: spec.sdfXml,
      assetBaseUrl: this.assetBaseUrl,
      paused: spec.paused ?? false,
      sensorsEnabled: this.sensorsEnabled,
      virtualFiles: virtualFilesPayload,
    });

    const parsedPose =
      Array.isArray(spec.cameraPose) && spec.cameraPose.length === 7
        ? (spec.cameraPose as PoseTuple)
        : typeof spec.cameraPose === "string"
          ? parseCameraPoseParam(spec.cameraPose)
          : null;
    this.customCameraOverrideApplied = parsedPose !== null;

    this.scene?.setEnvMap(
      spec.envMapUrl ? resolveEnvMapUrl(spec.envMapUrl) : "",
    );
    const defaultCustomPose = parseCameraPoseParam("5.0 -5.0 3.2 0 0.42 2.356");
    this.applyViewOverrides(
      parsedPose ?? defaultCustomPose,
      spec.iblIntensity ?? 450,
      spec.exposureEv ?? 9.7,
    );

    if (this.latestWarnings.length > 0) {
      this.config.onWarnings?.(this.latestWarnings);
    }
  }

  public play(): void {
    void this.scene?.sendWorldControl({
      world: this.worldName,
      pause: false,
    });
  }

  public pause(): void {
    void this.scene?.sendWorldControl({
      world: this.worldName,
      pause: true,
    });
  }

  public step(count: number = 1): void {
    void this.scene?.sendWorldControl({
      world: this.worldName,
      step: count === 1,
      multiStep: count > 1 ? count : undefined,
    });
  }

  public resetWorld(): void {
    void this.scene?.sendWorldControl({
      world: this.worldName,
      resetAll: true,
    });
  }

  /**
   * Repositions or reorients an entity (dynamic or static, running or paused)
   * via the worker `/world/<w>/set_pose` service and syncs any active gizmo.
   */
  public setEntityPose(
    entityId: number,
    entityName: string,
    position: Vec3Tuple,
    orientation: QuatTuple,
  ): void {
    if (this.scene) {
      void this.scene.setEntityPose(entityId, entityName, position, orientation);
      this.scene.syncTransformGizmo();
      return;
    }
    this.portTransport.requestService(
      `/world/${this.worldName || "default"}/set_pose`,
      "gz.msgs.Pose",
      {
        id: entityId,
        name: entityName,
        position: { x: position[0], y: position[1], z: position[2] },
        orientation: {
          x: orientation[0],
          y: orientation[1],
          z: orientation[2],
          w: orientation[3],
        },
      },
    );
  }

  /**
   * Publishes a velocity command (`gz.msgs.Twist`) to `/cmd_vel` (or the
   * active upstream DiffDrive cmd_vel topic) for manual teleop override.
   */
  public sendCmdVel(
    linearX: number,
    angularZ: number,
    topic?: string,
  ): void {
    const targetTopic = topic || this.cmdVelTopic || "/cmd_vel";
    this.portTransport.publishObject(targetTopic, "gz.msgs.Twist", {
      linear: { x: linearX, y: 0, z: 0 },
      angular: { x: 0, y: 0, z: angularZ },
    });
    if (this.activeGoal && (linearX !== 0 || angularZ !== 0)) {
      this.activeGoal = null;
    }
    this.topicCounts.cmdVel++;
    this.latestCmdVel = {
      topic: targetTopic,
      linearX,
      angularZ,
      timestampMs: Date.now(),
    };
    this.config.onCmdVel?.(this.latestCmdVel);
  }

  /**
   * Publishes a navigation goal (`gz.msgs.Pose_V` / `gz.msgs.Pose`) to
   * `/cmd_pose` (or the discovered upstream DriveToPoseController topic).
   * If `yaw` is omitted, omits orientation so the worker computes arrival
   * heading `atan2(ty - cy, tx - cx)` from the robot's exact live pose.
   */
  public sendDriveGoal(
    x: number,
    y: number,
    z: number = 0,
    yaw?: number,
    topic?: string,
  ): NavGoalData {
    const hasExplicitYaw = yaw !== undefined && Number.isFinite(yaw);
    const targetTopic = topic || this.cmdPoseTopic || "/cmd_pose";
    const position = { x, y, z };
    const payload: Record<string, any> = { position };
    let displayYaw = 0;

    if (hasExplicitYaw) {
      displayYaw = yaw!;
      const [qx, qy, qz, qw] = eulerRpyToQuat(0, 0, displayYaw);
      const orientation = { x: qx, y: qy, z: qz, w: qw };
      payload.orientation = orientation;
      payload.yaw = displayYaw;
      payload.pose = [{ position, orientation }];
    } else {
      if (this.latestOdom) {
        const dx = x - this.latestOdom.x;
        const dy = y - this.latestOdom.y;
        displayYaw =
          Math.hypot(dx, dy) > 0.05 ? Math.atan2(dy, dx) : this.latestOdom.yaw;
      }
      payload.pose = [{ position }];
    }

    this.portTransport.publishObject(targetTopic, "gz.msgs.Pose_V", payload);
    this.topicCounts.cmdPose++;
    const goal: NavGoalData = {
      topic: targetTopic,
      x,
      y,
      z,
      yaw: displayYaw,
      reached: false,
      timestampMs: Date.now(),
    };
    this.activeGoal = goal;
    this.config.onDriveGoal?.(goal);
    return goal;
  }

  /**
   * Immediately terminates the MuJoCo Web Worker and disconnects MessagePort
   * without mutating the active WebGL2/WebGPU canvas (safe right before page
   * navigation when switching renderers).
   */
  public terminateWorkerFast(): void {
    this.destroyed = true;
    this.booted = false;
    try {
      this.clearTopicSubscriptions();
    } catch {
      // Best-effort cleanup before unload.
    }
    if (this.worker) {
      try {
        this.worker.onerror = null;
        this.worker.onmessage = null;
        this.worker.terminate();
      } catch {
        // Ignore worker teardown error during navigation.
      }
      this.worker = null;
    }
    try {
      this.portTransport.disconnect();
    } catch {
      // Ignore port teardown error during navigation.
    }
  }

  /**
   * Terminates the Worker, disconnects MessagePort transport, and unmounts Bevy.
   */
  public destroy(): void {
    this.destroyed = true;
    this.booted = false;
    this.clearTopicSubscriptions();
    if (this.worker) {
      this.worker.onerror = null;
      this.worker.onmessage = null;
      this.worker.terminate();
      this.worker = null;
    }
    this.portTransport.disconnect();
    if (this.scene) {
      this.scene.destroy();
      this.scene = null;
    }
    this.sabControl = null;
    this.sabSensorPool = null;
    this.setStatus("disconnected");
  }

  // -------------------------------------------------------------------------
  // Internal Helpers
  // -------------------------------------------------------------------------

  private setStatus(next: string): void {
    if (this.status !== next) {
      this.status = next;
      this.config.onStatusChange?.(next);
    }
  }

  private applyViewOverrides(
    cameraPose?: PoseTuple | null,
    iblIntensity?: number | null,
    exposureEv?: number | null,
  ): void {
    if (!this.scene) return;
    if (cameraPose) {
      const [px, py, pz, qx, qy, qz, qw] = cameraPose;
      this.scene.setCameraPose(px, py, pz, qx, qy, qz, qw);
    }
    if (iblIntensity !== undefined && iblIntensity !== null) {
      this.scene.setIblIntensity(iblIntensity);
    }
    if (exposureEv !== undefined && exposureEv !== null) {
      this.scene.setExposureEv(exposureEv);
    }
  }

  private createChannel(): { port1: MessagePortLike; port2: MessagePortLike } {
    if (this.config.channelFactory) {
      return this.config.channelFactory();
    }
    if (typeof MessageChannel === "undefined") {
      throw new Error("MessageChannel is not available in this environment.");
    }
    const ch = new MessageChannel();
    return { port1: ch.port1, port2: ch.port2 };
  }

  private spawnWorker(url: string): WorkerLike {
    if (this.config.workerFactory) {
      return this.config.workerFactory(url);
    }
    if (typeof Worker === "undefined") {
      throw new Error("Web Workers are not available in this environment.");
    }
    return new Worker(url);
  }

  private async fetchSdfXml(url?: string): Promise<string | null> {
    if (!url) {
      return null;
    }
    const fetchImpl =
      this.config.fetchFn ?? (typeof fetch === "function" ? fetch : null);
    if (!fetchImpl) {
      return null;
    }
    try {
      const resp = await fetchImpl(url);
      if (!resp.ok) {
        return null;
      }
      return await resp.text();
    } catch {
      return null;
    }
  }

  private clearTopicSubscriptions(): void {
    for (const unsub of this.topicUnsubs) {
      unsub();
    }
    this.topicUnsubs = [];
    this.subscribedTopics.clear();
  }

  private subscribeOnce(topic: string, cb: (data: any) => void): void {
    if (this.subscribedTopics.has(topic)) {
      return;
    }
    this.subscribedTopics.add(topic);
    const unsub = this.portTransport.subscribe(topic, cb);
    this.topicUnsubs.push(unsub);
  }

  private subscribeDefaultWorldTopics(world: string): void {
    const w = world || "default";
    this.subscribeOnce(`/world/${w}/stats`, (data) => this.handleStats(data));
    this.subscribeOnce(`/world/${w}/scene/info`, (data) =>
      this.handleSceneInfo(data),
    );
    this.subscribeOnce("/camera", (data) => this.handleRgb("/camera", data));
    this.subscribeOnce("/rgbd_camera/image", (data) =>
      this.handleRgb("/rgbd_camera/image", data),
    );
    this.subscribeOnce("/rgbd_camera/depth_image", (data) =>
      this.handleDepth("/rgbd_camera/depth_image", data),
    );
    this.subscribeOnce("/lidar", (data) => this.handleLidar("/lidar", data));
    this.subscribeOnce("/lidar/points", (data) =>
      this.handleLidar("/lidar/points", data),
    );
    this.subscribeOnce("/scan", (data) => this.handleLidar("/scan", data));
    this.subscribeOnce("/odom", (data) => this.handleOdom("/odom", data));
    this.subscribeOnce("/cmd_vel", (data) => this.handleCmdVel("/cmd_vel", data));
    this.subscribeOnce("/reached_pose", (data) =>
      this.handleReachedPose("/reached_pose", data),
    );
  }

  private detectNavTopics(
    topics: TopicInfo[],
    plugins: LoadedPluginInfo[],
  ): void {
    const allTopics: string[] = [
      ...topics.map((t) => t.topic),
      ...plugins.reduce<string[]>((acc, p) => acc.concat(p.topics || []), []),
    ];
    const cmdPoseMatch = allTopics.find(
      (t) => t === "/cmd_pose" || t.endsWith("/cmd_pose"),
    );
    if (cmdPoseMatch) {
      this.cmdPoseTopic = cmdPoseMatch;
    }
    const cmdVelMatch = allTopics.find(
      (t) => t === "/cmd_vel" || t.endsWith("/cmd_vel"),
    );
    if (cmdVelMatch) {
      this.cmdVelTopic = cmdVelMatch;
    }
  }

  private subscribeDiscoveredTopics(
    topics: TopicInfo[],
    plugins: LoadedPluginInfo[] = [],
  ): void {
    const pluginTopics: TopicInfo[] = [];
    for (const p of plugins) {
      for (const t of p.topics || []) {
        pluginTopics.push({ topic: t, msg_type: "" });
      }
    }
    for (const entry of [...topics, ...pluginTopics]) {
      const t = entry.topic;
      const mt = (entry.msg_type || "").toLowerCase();
      if (!t || this.subscribedTopics.has(t)) continue;
      if (t.endsWith("/stats") || mt.includes("worldstatistics")) {
        this.subscribeOnce(t, (d) => this.handleStats(d));
      } else if (t.endsWith("/scene/info")) {
        this.subscribeOnce(t, (d) => this.handleSceneInfo(d));
      } else if (
        t === "/odom" ||
        t.endsWith("/odom") ||
        t.endsWith("/odometry") ||
        mt.includes("odometry")
      ) {
        this.subscribeOnce(t, (d) => this.handleOdom(t, d));
      } else if (t === "/cmd_vel" || t.endsWith("/cmd_vel") || mt.includes("twist")) {
        this.subscribeOnce(t, (d) => this.handleCmdVel(t, d));
      } else if (t.endsWith("/reached_pose")) {
        this.subscribeOnce(t, (d) => this.handleReachedPose(t, d));
      } else if (t.includes("depth")) {
        this.subscribeOnce(t, (d) => this.handleDepth(t, d));
      } else if (
        t.includes("camera") ||
        t.includes("image") ||
        mt.includes("image")
      ) {
        this.subscribeOnce(t, (d) => this.handleRgb(t, d));
      } else if (
        t.includes("lidar") ||
        t.includes("scan") ||
        t.includes("points") ||
        mt.includes("laserscan") ||
        mt.includes("pointcloud")
      ) {
        this.subscribeOnce(t, (d) => this.handleLidar(t, d));
      }
    }
  }

  private handleSceneInfo(data: any): void {
    if (!data || typeof data !== "object") return;
    const list = Array.isArray(data.entities)
      ? data.entities
      : Array.isArray(data.scene?.entities)
        ? data.scene.entities
        : null;
    if (list && list.length > 0) {
      this.sceneTreeEntities = list as SceneTreeEntityInfo[];
      this.config.onSceneTree?.(this.sceneTreeEntities);
    }
  }

  private handleOdom(topic: string, data: any): void {
    if (!data || typeof data !== "object") return;
    const pos = data.position ?? data.pose?.position ?? {};
    const ori = data.orientation ?? data.pose?.orientation;
    let yaw = Number(data.yaw);
    if (!Number.isFinite(yaw) && ori) {
      const qx = Number(ori.x ?? 0);
      const qy = Number(ori.y ?? 0);
      const qz = Number(ori.z ?? 0);
      const qw = Number(ori.w ?? 1);
      yaw = Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
    }
    if (!Number.isFinite(yaw)) yaw = 0;

    const linearVel = Number(
      data.linear_vel ?? data.twist?.linear?.x ?? data.linear?.x ?? 0,
    );
    const angularVel = Number(
      data.angular_vel ?? data.twist?.angular?.z ?? data.angular?.z ?? 0,
    );

    const odom: OdometryData = {
      topic,
      x: Number(pos.x ?? data.x ?? 0),
      y: Number(pos.y ?? data.y ?? 0),
      z: Number(pos.z ?? data.z ?? 0),
      yaw,
      linearVel: Number.isFinite(linearVel) ? linearVel : 0,
      angularVel: Number.isFinite(angularVel) ? angularVel : 0,
      timestampMs: Date.now(),
    };
    this.topicCounts.odom++;
    this.latestOdom = odom;
    this.config.onOdom?.(odom);
  }

  private handleCmdVel(topic: string, data: any): void {
    if (!data || typeof data !== "object") return;
    const linearX = Number(data.linear?.x ?? data.linear_vel ?? 0);
    const angularZ = Number(data.angular?.z ?? data.angular_vel ?? 0);
    this.topicCounts.cmdVel++;
    this.latestCmdVel = {
      topic,
      linearX: Number.isFinite(linearX) ? linearX : 0,
      angularZ: Number.isFinite(angularZ) ? angularZ : 0,
      timestampMs: Date.now(),
    };
    this.config.onCmdVel?.(this.latestCmdVel);
  }

  private handleReachedPose(_topic: string, _data: any): void {
    this.topicCounts.reachedPose++;
    if (this.activeGoal && !this.activeGoal.reached) {
      this.activeGoal = {
        ...this.activeGoal,
        reached: true,
        timestampMs: Date.now(),
      };
      this.config.onDriveGoal?.(this.activeGoal);
    }
  }

  private handleStats(data: any): void {
    if (!data || typeof data !== "object") return;
    const stats: WorldStats = {
      simTime: Number(data.sim_time ?? data.simTime ?? 0),
      realTime: Number(data.real_time ?? data.realTime ?? 0),
      iterations: Number(data.iterations ?? 0),
      paused: Boolean(data.paused ?? false),
      rtf: Number(data.real_time_factor ?? data.rtf ?? 0),
      stepSize: Number(data.step_size ?? data.stepSize ?? 0.004),
      sensorsEnabled:
        typeof data.sensors_enabled === "boolean"
          ? data.sensors_enabled
          : typeof data.sensorsEnabled === "boolean"
            ? data.sensorsEnabled
            : undefined,
    };
    if (data.plugin_stats && typeof data.plugin_stats === "object") {
      const ps = data.plugin_stats;
      if (typeof ps.cmd_pose_count === "number") {
        this.topicCounts.cmdPose = Math.max(
          this.topicCounts.cmdPose,
          ps.cmd_pose_count,
        );
      }
      if (typeof ps.cmd_vel_count === "number") {
        this.topicCounts.cmdVel = Math.max(
          this.topicCounts.cmdVel,
          ps.cmd_vel_count,
        );
      }
      if (typeof ps.odom_count === "number") {
        this.topicCounts.odom = Math.max(
          this.topicCounts.odom,
          ps.odom_count,
        );
      }
      if (typeof ps.reached_pose_count === "number") {
        this.topicCounts.reachedPose = Math.max(
          this.topicCounts.reachedPose,
          ps.reached_pose_count,
        );
      }
    }
    this.latestStats = stats;
    this.config.onStats?.(stats);
  }

  private handleRgb(topic: string, data: any): void {
    if (!data || typeof data !== "object") return;
    const bytes = toUint8Array(data.data);
    const width = Number(data.width ?? 0);
    const height = Number(data.height ?? 0);
    if (!bytes || width <= 0 || height <= 0) return;
    const frame: SensorImageFrame = {
      topic,
      width,
      height,
      pixelFormat: String(
        data.pixel_format ?? data.pixelFormat ?? "R8G8B8A8",
      ),
      data: bytes,
      timestampMs: Date.now(),
    };
    this.latestRgb = frame;
    this.config.onRgbFrame?.(frame);
  }

  private handleDepth(topic: string, data: any): void {
    if (!data || typeof data !== "object") return;
    const floats = toFloat32Array(data.data);
    const width = Number(data.width ?? 0);
    const height = Number(data.height ?? 0);
    if (!floats || width <= 0 || height <= 0) return;
    const frame: SensorDepthFrame = {
      topic,
      width,
      height,
      minDepth: Number(data.min_depth ?? data.minDepth ?? 0.1),
      maxDepth: Number(data.max_depth ?? data.maxDepth ?? 10.0),
      data: floats,
      timestampMs: Date.now(),
    };
    this.latestDepth = frame;
    this.config.onDepthFrame?.(frame);
  }

  private handleLidar(topic: string, data: any): void {
    if (!data || typeof data !== "object") return;
    const points = toFloat32Array(data.points);
    const ranges = toFloat32Array(data.ranges);
    if (!points && !ranges) return;
    const rangeMin = Number(data.range_min ?? data.rangeMin ?? 0.1);
    const rangeMax = Number(data.range_max ?? data.rangeMax ?? 30.0);

    let hitCount = 0;
    if (points) {
      for (let i = 0; i + 2 < points.length; i += 3) {
        const x = points[i];
        const y = points[i + 1];
        const z = points[i + 2];
        if (
          Number.isFinite(x) &&
          Number.isFinite(y) &&
          Number.isFinite(z) &&
          (x !== 0 || y !== 0 || z !== 0)
        ) {
          hitCount++;
        }
      }
    } else if (ranges) {
      for (let i = 0; i < ranges.length; i++) {
        const r = ranges[i];
        if (Number.isFinite(r) && r >= rangeMin && r <= rangeMax) {
          hitCount++;
        }
      }
    }

    const frame: SensorLidarFrame = {
      topic,
      width: Number(data.width ?? (ranges ? ranges.length : hitCount)),
      height: Number(data.height ?? 1),
      hMin: Number(data.h_min ?? data.hMin ?? -Math.PI),
      hMax: Number(data.h_max ?? data.hMax ?? Math.PI),
      vMin: Number(data.v_min ?? data.vMin ?? -0.26),
      vMax: Number(data.v_max ?? data.vMax ?? 0.26),
      rangeMin,
      rangeMax,
      ranges: ranges ?? undefined,
      points: points ?? undefined,
      hitCount,
      timestampMs: Date.now(),
    };
    this.latestLidar = frame;
    this.config.onLidarFrame?.(frame);
  }
}
