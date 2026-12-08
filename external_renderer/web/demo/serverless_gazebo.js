import {
  buildSceneHierarchy,
  ConsoleLogStore,
  eulerRpyToQuat,
  filterSceneTree,
  formatLogTimestamp,
  inferLogSource,
  installVirtualAssetFetchInterceptor,
  loadFuelWorld,
  loadZippedWorld,
  parseCameraPoseParam,
  parseFuelUri,
  quatToEulerRpy,
  RENDERER_FEATURE,
  SensorStreamMux,
  SERVERLESS_WORLD_PRESETS,
  ServerlessGazebo,
  TeleopKeyState,
  VIRTUAL_ASSET_PREFIX,
} from "../dist/gzweb-remote.module.js";

// ---------------------------------------------------------------------------
// 0. In-App Console Log Store & Global Console/Error Capture
// ---------------------------------------------------------------------------

const consoleStore = new ConsoleLogStore(500);
let consoleFilter = "all";
let consoleAutoScroll = true;

function stringifyConsoleArgs(args) {
  return args
    .map((a) => {
      if (typeof a === "string") return a;
      if (a instanceof Error) return a.message || String(a);
      try {
        return JSON.stringify(a);
      } catch {
        return String(a);
      }
    })
    .join(" ");
}

function logToConsole(level, source, message) {
  consoleStore.add(level, source, message);
}

let onUncaughtRendererCrash = null;

function isRendererCrashError(msg, filename = "") {
  const combined = `${msg || ""} ${filename || ""}`;
  return /Aborted\(|gz_filament_renderer|gz_bevy_renderer|RuntimeError:\s*(?:unreachable|memory access out of bounds|Aborted)/i.test(
    combined,
  );
}

(function installConsoleCapture() {
  if (typeof window === "undefined" || window.__gzConsoleCaptureInstalled) return;
  window.__gzConsoleCaptureInstalled = true;
  const origLog = console.log.bind(console);
  const origInfo = console.info.bind(console);
  const origWarn = console.warn.bind(console);
  const origError = console.error.bind(console);

  console.log = (...args) => {
    origLog(...args);
    const msg = stringifyConsoleArgs(args);
    if (msg) consoleStore.add("info", inferLogSource(msg), msg);
  };
  console.info = (...args) => {
    origInfo(...args);
    const msg = stringifyConsoleArgs(args);
    if (msg) consoleStore.add("info", inferLogSource(msg), msg);
  };
  console.warn = (...args) => {
    origWarn(...args);
    const msg = stringifyConsoleArgs(args);
    if (msg) consoleStore.add("warn", inferLogSource(msg), msg);
  };
  console.error = (...args) => {
    origError(...args);
    const msg = stringifyConsoleArgs(args);
    if (msg) consoleStore.add("error", inferLogSource(msg), msg);
  };

  window.addEventListener("error", (ev) => {
    const msg = ev?.message || String(ev?.error || "Uncaught window error");
    const filename = ev?.filename || "";
    consoleStore.add("error", inferLogSource(msg), msg);
    if (isRendererCrashError(msg, filename) && typeof onUncaughtRendererCrash === "function") {
      onUncaughtRendererCrash(msg);
    }
  });
  window.addEventListener("unhandledrejection", (ev) => {
    const reason = ev?.reason;
    const msg =
      reason instanceof Error ? reason.message : String(reason || "Unhandled promise rejection");
    consoleStore.add("error", inferLogSource(msg), msg);
    if (isRendererCrashError(msg) && typeof onUncaughtRendererCrash === "function") {
      onUncaughtRendererCrash(msg);
    }
  });
})();

// ---------------------------------------------------------------------------
// 1. Real-Time Streaming Fetch Byte Tracker + Virtual Asset Hook
// ---------------------------------------------------------------------------

const TRACKED_ASSET_RE =
  /\.(?:wasm|glb|gltf|stl|hdr|exr|png|jpg|jpeg|sdf)(?:$|\?)/i;

const progressState = {
  phase: "boot", // "boot" | "world" | "upload" | "ready"
  worldKey: "shapes",
  customStage: "",
  customDetail: "",
  startedAt: Date.now(),
  visible: true,
  maxPct: 4,
  activeCount: 0,
  items: new Map(), // reqId -> { url, isWasm, loaded, total, done }
  nextReqId: 1,
  lastObservedMeshes: 0,
  lastMeshChangeMs: Date.now(),
  baselineReadySeq: 0,
  baselineDeltasReceived: 0,
  worldSwitchDispatched: true,
  fadeTimer: null,
};

function fmtMB(bytes) {
  return `${(bytes / (1024 * 1024)).toFixed(1)} MB`;
}

function installFetchProgressTracker() {
  if (typeof window === "undefined" || typeof window.fetch !== "function") {
    return;
  }
  if (window.__gzFetchTrackerInstalled) return;
  window.__gzFetchTrackerInstalled = true;

  const nativeFetch = window.fetch.bind(window);
  window.fetch = async function trackedFetch(input, init) {
    const urlStr =
      typeof input === "string"
        ? input
        : input instanceof URL
          ? input.href
          : input && typeof input.url === "string"
            ? input.url
            : "";

    // Never double-track or delay in-memory virtual zip assets.
    if (urlStr.includes(VIRTUAL_ASSET_PREFIX)) {
      return nativeFetch(input, init);
    }

    const isTracked = TRACKED_ASSET_RE.test(urlStr);
    if (!isTracked) {
      return nativeFetch(input, init);
    }

    const reqId = progressState.nextReqId++;
    const isWasm = /\.wasm(?:$|\?)/i.test(urlStr);
    const entry = {
      url: urlStr,
      isWasm,
      loaded: 0,
      total: 0,
      done: false,
    };
    progressState.items.set(reqId, entry);
    progressState.activeCount++;
    renderLoadingOverlay();

    let resp;
    try {
      resp = await nativeFetch(input, init);
    } catch (err) {
      entry.done = true;
      progressState.activeCount = Math.max(0, progressState.activeCount - 1);
      renderLoadingOverlay();
      throw err;
    }

    if (!resp.ok || !resp.body || typeof resp.body.getReader !== "function") {
      entry.done = true;
      progressState.activeCount = Math.max(0, progressState.activeCount - 1);
      renderLoadingOverlay();
      return resp;
    }

    const contentLen = Number(resp.headers.get("content-length") || 0);
    if (Number.isFinite(contentLen) && contentLen > 0) {
      entry.total = contentLen;
    }
    renderLoadingOverlay();

    const reader = resp.body.getReader();
    const wrappedStream = new ReadableStream({
      async pull(controller) {
        try {
          const { done, value } = await reader.read();
          if (done) {
            entry.done = true;
            if (entry.loaded > entry.total) entry.total = entry.loaded;
            progressState.activeCount = Math.max(0, progressState.activeCount - 1);
            renderLoadingOverlay();
            controller.close();
            return;
          }
          if (value) {
            entry.loaded += value.byteLength;
            if (entry.total > 0 && entry.loaded > entry.total) {
              entry.total = entry.loaded;
            }
            renderLoadingOverlay();
            controller.enqueue(value);
          }
        } catch (err) {
          entry.done = true;
          progressState.activeCount = Math.max(0, progressState.activeCount - 1);
          renderLoadingOverlay();
          controller.error(err);
        }
      },
      cancel(reason) {
        entry.done = true;
        progressState.activeCount = Math.max(0, progressState.activeCount - 1);
        renderLoadingOverlay();
        return reader.cancel(reason);
      },
    });

    return new Response(wrappedStream, {
      status: resp.status,
      statusText: resp.statusText,
      headers: new Headers(resp.headers),
    });
  };
}

installFetchProgressTracker();
// Install virtual-asset fetch interceptor ON TOP of trackedFetch so `/__gz_virtual/...`
// serves straight from RAM in <0.1ms with zero network requests!
installVirtualAssetFetchInterceptor();

// ---------------------------------------------------------------------------
// 2. Query Config & DOM References
// ---------------------------------------------------------------------------

function parseFiniteFloat(raw) {
  if (raw === null || raw === undefined || raw.trim() === "") return null;
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
}

function parseQueryConfig() {
  const params = new URLSearchParams(window.location.search);
  const rawRenderer = (params.get("renderer") || "bevy").toLowerCase();
  const renderer =
    rawRenderer === "filament" || rawRenderer === "filament-wasm"
      ? "filament"
      : "bevy";

  const fuelUri = (params.get("fuel") || "").trim();
  const hasExplicitWorld = params.has("world");
  const rawWorld = (
    params.get("world") || (fuelUri && !hasExplicitWorld ? "shapes" : "shapes")
  ).toLowerCase();
  const presetKey =
    fuelUri && !hasExplicitWorld
      ? "shapes"
      : rawWorld in SERVERLESS_WORLD_PRESETS
        ? rawWorld
        : rawWorld === "mobile_robot_sensors"
          ? "mobile_robot"
          : rawWorld === "warehouse_intralogistics" ||
              rawWorld === "01_warehouse_intralogistics"
            ? "warehouse"
            : "shapes";
  const preset = SERVERLESS_WORLD_PRESETS[presetKey];

  const rawQuality = (params.get("quality") || "medium").toLowerCase();
  const quality = ["low", "medium", "high", "ultra"].includes(rawQuality)
    ? rawQuality
    : "medium";

  return {
    renderer,
    presetKey,
    preset,
    fuelUri,
    quality,
    workerUrl: params.get("worker") || "/wasm_sim/gz_sim_worker.js",
    wasmPkgUrl: params.get("pkg") || "/pkg",
    filamentPkgUrl: params.get("filament_pkg") || "/filament_pkg",
    assetBaseUrl: params.get("assets") || window.location.origin,
    envMapUrl: params.get("env") ?? preset.envMapUrl ?? "",
    sdfUrl: params.get("sdf") || preset.sdfUrl,
    paused:
      params.get("paused") === "1" ||
      params.get("paused") === "true" ||
      Boolean(fuelUri),
    explicitPaused:
      params.get("paused") === "1" || params.get("paused") === "true",
    camPose:
      parseCameraPoseParam(params.get("cam")) ??
      parseCameraPoseParam(preset.cameraPose),
    iblIntensity:
      parseFiniteFloat(params.get("ibl")) ?? preset.iblIntensity ?? null,
    exposureEv:
      parseFiniteFloat(params.get("ev")) ?? preset.exposureEv ?? null,
  };
}

const el = {
  dropzoneOverlay: document.getElementById("dropzone-overlay"),
  toastContainer: document.getElementById("toast-container"),
  aboutModal: document.getElementById("about-modal"),
  btnGazeboAbout: document.getElementById("btn-gazebo-about"),
  btnCloseAbout: document.getElementById("btn-close-about"),
  fuelModal: document.getElementById("fuel-modal"),
  btnFuelUri: document.getElementById("btn-fuel-uri"),
  btnCloseFuel: document.getElementById("btn-close-fuel"),
  fuelForm: document.getElementById("fuel-form"),
  inputFuelUri: document.getElementById("input-fuel-uri"),
  btnFuelLoad: document.getElementById("btn-fuel-load"),
  fuelChips: Array.from(document.querySelectorAll(".fuel-chip")),
  btnUploadZip: document.getElementById("btn-upload-zip"),
  inputUploadZip: document.getElementById("input-upload-zip"),
  watermarkText: document.getElementById("watermark-text"),
  loadingOverlay: document.getElementById("loading-overlay"),
  loadingStage: document.getElementById("loading-stage"),
  loadingPct: document.getElementById("loading-pct"),
  loadingBarFill: document.getElementById("loading-bar-fill"),
  loadingBytes: document.getElementById("loading-bytes"),
  statusOverlay: document.getElementById("status-overlay"),
  statusCard: document.querySelector(".status-card"),
  statusSpinner: document.getElementById("status-spinner"),
  statusTitle: document.getElementById("status-title"),
  statusDetail: document.getElementById("status-detail"),
  statusActions: document.getElementById("status-actions"),
  btnFallbackFilament: document.getElementById("btn-fallback-filament"),
  btnDismissStatus: document.getElementById("btn-dismiss-status"),
  btnStatusDismiss: document.getElementById("btn-status-dismiss"),
  btnToggleConsole: document.getElementById("btn-toggle-console"),
  consoleBadge: document.getElementById("console-badge"),
  consoleDrawer: document.getElementById("console-drawer"),
  consoleCount: document.getElementById("console-count"),
  consoleLogList: document.getElementById("console-log-list"),
  consoleFilterButtons: Array.from(document.querySelectorAll(".console-filter-btn")),
  btnConsoleCopy: document.getElementById("btn-console-copy"),
  btnConsoleClear: document.getElementById("btn-console-clear"),
  btnConsoleClose: document.getElementById("btn-console-close"),
  poseInspector: document.getElementById("pose-inspector"),
  posePx: document.getElementById("pose-px"),
  posePy: document.getElementById("pose-py"),
  posePz: document.getElementById("pose-pz"),
  poseRoll: document.getElementById("pose-roll"),
  posePitch: document.getElementById("pose-pitch"),
  poseYaw: document.getElementById("pose-yaw"),
  lidarTitle: document.getElementById("lidar-title"),
  driveHintPill: document.getElementById("drive-hint-pill"),
  driveHintText: document.getElementById("drive-hint-text"),
  btnDemoGoal: document.getElementById("btn-demo-goal"),
  btnDemoGoalBanner: document.getElementById("btn-demo-goal-banner"),
  pluginsSection: document.getElementById("plugins-section"),
  pluginBadges: document.getElementById("plugin-badges"),
  pluginCmdPose: document.getElementById("plugin-cmd-pose"),
  pluginCmdVel: document.getElementById("plugin-cmd-vel"),
  pluginOdom: document.getElementById("plugin-odom"),
  rendererButtons: Array.from(
    document.querySelectorAll("#renderer-switcher .seg-btn"),
  ),
  worldSelect: document.getElementById("world-select"),
  valRtf: document.getElementById("val-rtf"),
  valSimTime: document.getElementById("val-sim-time"),
  connPill: document.getElementById("conn-pill"),
  connText: document.getElementById("conn-text"),
  entityPanel: document.getElementById("entity-panel"),
  hudPanel: document.getElementById("hud-panel"),
  sensorDock: document.getElementById("sensor-dock"),
  teleopSection: document.getElementById("teleop-section"),
  teleopVel: document.getElementById("teleop-vel"),
  btnToggleTree: document.getElementById("btn-toggle-tree"),
  btnToggleSensors: document.getElementById("btn-toggle-sensors"),
  btnToggleHud: document.getElementById("btn-toggle-hud"),
  btnExpandAll: document.getElementById("btn-expand-all"),
  btnCollapseAll: document.getElementById("btn-collapse-all"),
  entityCount: document.getElementById("entity-count"),
  entitySearch: document.getElementById("entity-search"),
  entityList: document.getElementById("entity-list"),
  selectionInfo: document.getElementById("selection-info"),
  btnFocusSel: document.getElementById("btn-focus-sel"),
  btnUnselect: document.getElementById("btn-unselect"),
  dragReadout: document.getElementById("drag-readout"),
  dragForceVal: document.getElementById("drag-force-val"),
  tierButtons: Array.from(document.querySelectorAll(".tier-btn")),
  modeButtons: Array.from(
    document.querySelectorAll("#viewport-toolbar .tool-btn[data-mode]"),
  ),
  teleopButtons: Array.from(document.querySelectorAll(".teleop-btn")),
  featIbl: document.getElementById("feat-ibl"),
  featShadows: document.getElementById("feat-shadows"),
  featBloom: document.getElementById("feat-bloom"),
  featAgx: document.getElementById("feat-agx"),
  featSsao: document.getElementById("feat-ssao"),
  featMsaa: document.getElementById("feat-msaa"),
  featGi: document.getElementById("feat-gi"),
  sliderExposure: document.getElementById("slider-exposure"),
  valExposure: document.getElementById("val-exposure"),
  sliderIbl: document.getElementById("slider-ibl"),
  valIbl: document.getElementById("val-ibl"),
  btnResetDefaults: document.getElementById("btn-reset-defaults"),
  btnPlay: document.getElementById("btn-play"),
  btnPause: document.getElementById("btn-pause"),
  btnStep: document.getElementById("btn-step"),
  btnResetWorld: document.getElementById("btn-reset-world"),
  btnResetView: document.getElementById("btn-reset-view"),
  btnSnapshot: document.getElementById("btn-snapshot"),
  statFps: document.getElementById("stat-fps"),
  statMs: document.getElementById("stat-ms"),
  statRtf: document.getElementById("stat-rtf"),
  statVisuals: document.getElementById("stat-visuals"),
  statMeshes: document.getElementById("stat-meshes"),
  statLights: document.getElementById("stat-lights"),
  statSab: document.getElementById("stat-sab"),
  statRes: document.getElementById("stat-res"),
  rgbCanvas: document.getElementById("sensor-rgb-canvas"),
  rgbSelect: document.getElementById("sensor-rgb-select"),
  rgbMeta: document.getElementById("rgb-meta"),
  depthCanvas: document.getElementById("sensor-depth-canvas"),
  depthSelect: document.getElementById("sensor-depth-select"),
  depthMeta: document.getElementById("depth-meta"),
  lidarCanvas: document.getElementById("sensor-lidar-canvas"),
  lidarSelect: document.getElementById("sensor-lidar-select"),
  lidarMeta: document.getElementById("lidar-meta"),
};

const cfg = parseQueryConfig();
el.worldSelect.value = cfg.presetKey;
el.tierButtons.forEach((btn) => {
  btn.classList.toggle("active", btn.dataset.tier === cfg.quality);
});
el.rendererButtons.forEach((btn) => {
  btn.classList.toggle("active", btn.dataset.renderer === cfg.renderer);
});

const isFilament = cfg.renderer === "filament";
document.title = isFilament
  ? "Gazebo Serverless (MuJoCo + Filament WebGL2 Wasm)"
  : "Gazebo Serverless (MuJoCo + Bevy 0.20 WebGPU Wasm)";
if (el.lidarTitle) {
  el.lidarTitle.textContent = isFilament
    ? "Filament BVH 3D Lidar (BEV)"
    : "WebGPU BVH 3D Lidar (BEV)";
}
if (el.watermarkText) {
  el.watermarkText.textContent = isFilament
    ? "Gazebo · MuJoCo + Filament WebGL2"
    : "Gazebo · MuJoCo + Bevy WebGPU";
}

// ---------------------------------------------------------------------------
// 3. Toasts, About Modal & Loading Progress UI State
// ---------------------------------------------------------------------------

let activeWorldKey = cfg.presetKey;
let activeCustomLabel = "";
let activeFuelUri = "";
let activeCustomLoadToken = 0;
let lastUploadResult = null;
let lastFuelResult = null;
const MAX_CACHED_CUSTOM_WORLDS = 4;
// key -> { kind: "fuel" | "uploaded", label: string, fuelUri: string, loaded: LoadedCustomWorld }
const cachedCustomWorlds = new Map();
let isSwitchingRenderer = false;
let cachedEntities = [];
let cachedSceneTree = [];
let lastTreeDigest = "";
let lastSettingsDigest = "";
let selectedEntityId = null;
let selectedEntityName = "";
let selectedTreeKey = null;
let isSliderDragging = false;
let worldHasSensors = false;
let sensorsUserOverride = null; // null = auto world default, true = user ON, false = user OFF
let sensorsVisible = false;
const expandedTreeKeys = new Set();
const initializedExpandWorld = new Set();
const sensorCounts = { rgb: 0, depth: 0, lidar: 0 };
const sensorMux = new SensorStreamMux();
const sensorScopedLabelsByTopic = new Map();

function setTextIfChanged(node, value) {
  if (node && node.textContent !== value) {
    node.textContent = value;
  }
}

function showToast(message, kind = "info", durationMs = 6500) {
  if (!el.toastContainer || !message) return;
  const item = document.createElement("div");
  item.className = `toast-item ${kind}`;
  const textSpan = document.createElement("span");
  textSpan.textContent = message;
  const closeBtn = document.createElement("button");
  closeBtn.type = "button";
  closeBtn.className = "toast-close";
  closeBtn.textContent = "×";
  closeBtn.addEventListener("click", () => item.remove());
  item.appendChild(textSpan);
  item.appendChild(closeBtn);
  el.toastContainer.appendChild(item);

  // Keep toast stack concise
  while (el.toastContainer.children.length > 4) {
    el.toastContainer.firstElementChild?.remove();
  }
  if (durationMs > 0) {
    setTimeout(() => {
      item.remove();
    }, durationMs);
  }
}

function setAboutOpen(open) {
  if (!el.aboutModal) return;
  el.aboutModal.classList.toggle("hidden", !open);
}

function setFuelModalOpen(open) {
  if (!el.fuelModal) return;
  el.fuelModal.classList.toggle("hidden", !open);
  if (open && el.inputFuelUri) {
    if (!el.inputFuelUri.value && activeFuelUri) {
      el.inputFuelUri.value = activeFuelUri;
    }
    setTimeout(() => {
      el.inputFuelUri?.focus();
      el.inputFuelUri?.select();
    }, 20);
  }
}

if (el.btnGazeboAbout) {
  el.btnGazeboAbout.addEventListener("click", () => setAboutOpen(true));
}
if (el.btnCloseAbout) {
  el.btnCloseAbout.addEventListener("click", () => setAboutOpen(false));
}
if (el.aboutModal) {
  el.aboutModal.addEventListener("click", (ev) => {
    if (ev.target === el.aboutModal) setAboutOpen(false);
  });
}
if (el.btnFuelUri) {
  el.btnFuelUri.addEventListener("click", () => setFuelModalOpen(true));
}
if (el.btnCloseFuel) {
  el.btnCloseFuel.addEventListener("click", () => setFuelModalOpen(false));
}
if (el.fuelModal) {
  el.fuelModal.addEventListener("click", (ev) => {
    if (ev.target === el.fuelModal) setFuelModalOpen(false);
  });
}

function resetLoadingOverlay(worldKey, phase = "world") {
  clearAllErrors();
  activeWorldKey = worldKey;
  if (progressState.fadeTimer) {
    clearTimeout(progressState.fadeTimer);
    progressState.fadeTimer = null;
  }
  const curStats =
    typeof app !== "undefined" && app ? app.getScene()?.getLiveStats() ?? null : null;
  progressState.phase = phase;
  progressState.worldKey = worldKey;
  progressState.customStage = "";
  progressState.customDetail = "";
  progressState.startedAt = Date.now();
  progressState.visible = true;
  progressState.maxPct = 5;
  progressState.lastObservedMeshes = 0;
  progressState.lastMeshChangeMs = Date.now();
  progressState.baselineReadySeq =
    typeof app !== "undefined" && app ? app.getWorldReadySeq() : 0;
  progressState.baselineDeltasReceived = curStats
    ? Number(curStats.deltasReceived || 0)
    : 0;
  progressState.worldSwitchDispatched = phase === "boot";
  if (phase === "world" || phase === "upload") {
    progressState.items.clear();
    progressState.activeCount = 0;
  }
  if (el.loadingOverlay) {
    el.loadingOverlay.classList.remove("hidden", "fade-out");
  }
  renderLoadingOverlay();
}

function markWorldLoadDispatched(minPct = 78) {
  const curStats =
    typeof app !== "undefined" && app ? app.getScene()?.getLiveStats() ?? null : null;
  progressState.phase = "world";
  progressState.customStage = "";
  progressState.customDetail = "";
  progressState.startedAt = Date.now();
  progressState.lastObservedMeshes = 0;
  progressState.lastMeshChangeMs = Date.now();
  progressState.baselineReadySeq =
    typeof app !== "undefined" && app ? app.getWorldReadySeq() : 0;
  progressState.baselineDeltasReceived = curStats
    ? Number(curStats.deltasReceived || 0)
    : 0;
  progressState.worldSwitchDispatched = true;
  if (minPct > 0) {
    progressState.maxPct = Math.max(progressState.maxPct, minPct);
  }
  renderLoadingOverlay(curStats);
}

function computeLoadingSnapshot(stats) {
  const items = Array.from(progressState.items.values());
  const wasmItems = items.filter((i) => i.isWasm);
  const assetItems = items.filter((i) => !i.isWasm);
  const activeWasm = wasmItems.filter((i) => !i.done).length;
  const doneAssets = assetItems.filter((i) => i.done).length;

  let loadedBytes = 0;
  let totalBytes = 0;
  for (const it of items) {
    loadedBytes += it.loaded;
    totalBytes += it.total > 0 ? it.total : it.loaded;
  }

  const worldLabel =
    activeWorldKey.startsWith("__fuel__")
      ? activeCustomLabel || "Fuel World"
      : activeWorldKey.startsWith("__uploaded__")
        ? activeCustomLabel || "Uploaded World"
        : activeWorldKey === "warehouse"
          ? "Warehouse"
          : activeWorldKey === "damaged_helmet"
            ? "Damaged Helmet"
            : activeWorldKey === "mobile_robot"
              ? "Mobile Robot"
              : "Shapes";

  const engineLabel = isFilament ? "Filament WebGL2" : "Bevy WebGPU";
  const meshes = stats ? stats.meshCount || 0 : 0;
  const visuals = stats ? stats.visualCount || 0 : 0;

  let stage = `Loading ${engineLabel} & MuJoCo Wasm…`;
  let detail =
    totalBytes > 0
      ? `${fmtMB(loadedBytes)} / ${fmtMB(totalBytes)}`
      : "Allocating SharedArrayBuffer & fetching Wasm…";
  let pct = progressState.maxPct;

  if (progressState.phase === "upload" && progressState.customStage) {
    stage = progressState.customStage;
    detail = progressState.customDetail || "Preparing client-side SDF & meshes…";
    pct = Math.max(progressState.maxPct, 42);
  } else if (progressState.phase === "ready") {
    stage = `${worldLabel} ready`;
    detail =
      totalBytes > 0
        ? `Loaded ${items.length} file(s) · ${fmtMB(loadedBytes)}`
        : `${visuals} visuals · ${meshes} meshes`;
    pct = 100;
  } else if (
    activeWasm > 0 ||
    (progressState.phase === "boot" && assetItems.length === 0 && wasmItems.length > 0)
  ) {
    const wLoaded = wasmItems.reduce((a, b) => a + b.loaded, 0);
    const wTotal = wasmItems.reduce((a, b) => a + Math.max(b.total, b.loaded), 0);
    const ratio = wTotal > 0 ? wLoaded / wTotal : 0.2;
    stage = `Loading ${engineLabel} & MuJoCo Wasm…`;
    detail =
      wTotal > 0
        ? `${fmtMB(wLoaded)} / ${fmtMB(wTotal)} (${wasmItems.filter((i) => i.done).length}/${wasmItems.length} modules)`
        : "Downloading Wasm modules…";
    pct = Math.max(progressState.maxPct, Math.min(48, Math.round(8 + ratio * 38)));
  } else if (assetItems.length > 0 && progressState.activeCount > 0) {
    const aLoaded = assetItems.reduce((a, b) => a + b.loaded, 0);
    const aTotal = assetItems.reduce((a, b) => a + Math.max(b.total, b.loaded), 0);
    const ratio =
      aTotal > 0 ? aLoaded / aTotal : doneAssets / Math.max(1, assetItems.length);
    stage = `Downloading ${worldLabel} assets (${doneAssets}/${assetItems.length})…`;
    detail =
      aTotal > 0
        ? `${fmtMB(aLoaded)} / ${fmtMB(aTotal)} · ${doneAssets}/${assetItems.length} files`
        : `${doneAssets}/${assetItems.length} files`;
    pct = Math.max(progressState.maxPct, Math.min(92, Math.round(35 + ratio * 55)));
  } else {
    stage =
      visuals > 0 || meshes > 0
        ? `Uploading ${worldLabel} scene (${visuals} visuals, ${meshes} meshes)…`
        : `Initializing ${worldLabel} simulation…`;
    detail =
      totalBytes > 0
        ? `Downloaded ${fmtMB(loadedBytes)} (${items.length} files) · compiling shaders…`
        : "Starting MuJoCo worker & shaders…";
    pct = Math.max(progressState.maxPct, visuals > 0 ? 94 : 65);
  }

  progressState.maxPct = Math.max(progressState.maxPct, pct);
  return {
    visible: progressState.visible,
    phase: progressState.phase,
    pct: progressState.maxPct,
    stage,
    detail,
    loadedBytes,
    totalBytes,
    activeCount: progressState.activeCount,
    fileCount: items.length,
  };
}

function renderLoadingOverlay(stats = null) {
  if (!el.loadingOverlay || !progressState.visible) return;
  const snap = computeLoadingSnapshot(stats);
  if (el.loadingStage) el.loadingStage.textContent = snap.stage;
  if (el.loadingPct) el.loadingPct.textContent = `${snap.pct}%`;
  if (el.loadingBarFill) el.loadingBarFill.style.width = `${snap.pct}%`;
  if (el.loadingBytes) el.loadingBytes.textContent = snap.detail;
}

function hideLoadingOverlayNow() {
  if (progressState.fadeTimer) {
    clearTimeout(progressState.fadeTimer);
    progressState.fadeTimer = null;
  }
  progressState.visible = false;
  progressState.activeCount = 0;
  if (el.loadingOverlay) {
    el.loadingOverlay.classList.remove("fade-out");
    el.loadingOverlay.classList.add("hidden");
  }
}

function dismissLoadingOverlay(stats = null) {
  if (!progressState.visible) return;
  progressState.phase = "ready";
  progressState.maxPct = 100;
  renderLoadingOverlay(stats);
  if (progressState.fadeTimer) clearTimeout(progressState.fadeTimer);
  progressState.fadeTimer = setTimeout(() => {
    progressState.visible = false;
    if (el.loadingOverlay) {
      el.loadingOverlay.classList.add("fade-out");
      setTimeout(() => {
        if (!progressState.visible && el.loadingOverlay) {
          el.loadingOverlay.classList.add("hidden");
        }
      }, 360);
    }
  }, 180);
}

function checkLoadingCompletion(stats) {
  if (!progressState.visible || progressState.phase === "upload") return;
  renderLoadingOverlay(stats);

  if (!progressState.worldSwitchDispatched) return;

  const now = Date.now();
  const meshes = stats ? stats.meshCount || 0 : 0;
  const visuals = stats ? stats.visualCount || 0 : 0;
  const deltasReceived = stats ? Number(stats.deltasReceived || 0) : 0;
  if (meshes !== progressState.lastObservedMeshes) {
    progressState.lastObservedMeshes = meshes;
    progressState.lastMeshChangeMs = now;
  }

  const elapsedMs = now - progressState.startedAt;
  const stableMs = now - progressState.lastMeshChangeMs;
  const isReady = app.getStatus() === "ready";
  const hasNewWorldReady = app.getWorldReadySeq() > progressState.baselineReadySeq;
  const hasNewRendererDelta = deltasReceived > progressState.baselineDeltasReceived;
  const isWarehouse = activeWorldKey === "warehouse";
  const isHelmet = activeWorldKey === "damaged_helmet";
  const minMeshes = isWarehouse ? 20 : 1;
  const settleMs = isWarehouse ? 700 : isHelmet ? 450 : 300;
  const minElapsedMs = isWarehouse ? 1000 : isHelmet ? 500 : 350;
  const pendingAssets = stats
    ? Number(stats.pendingAssets ?? stats.pending_assets ?? 0)
    : 0;

  if (
    isReady &&
    hasNewWorldReady &&
    hasNewRendererDelta &&
    progressState.activeCount === 0 &&
    pendingAssets === 0 &&
    elapsedMs >= minElapsedMs &&
    ((meshes >= minMeshes && stableMs >= settleMs) ||
      (!isWarehouse && !isHelmet && visuals > 0))
  ) {
    dismissLoadingOverlay(stats);
  } else if (elapsedMs >= 20000) {
    if (!hasNewWorldReady || !hasNewRendererDelta) {
      hideLoadingOverlayNow();
      const label = activeCustomLabel || activeWorldKey || "world";
      const msg = `Timed out waiting for ${isFilament ? "Filament WebGL2" : "Bevy WebGPU"} to render "${label}".`;
      logToConsole("error", "render", msg);
      showToast(msg, "error", 9500);
    } else {
      dismissLoadingOverlay(stats);
    }
  }
}

function setConnPill(state, label) {
  el.connPill.classList.remove("connected", "error");
  if (state === "connected") el.connPill.classList.add("connected");
  else if (state === "error") el.connPill.classList.add("error");
  el.connText.textContent = label;
}

function showOverlay(title, detail, isError = false, showFilamentFallback = false) {
  hideLoadingOverlayNow();
  el.statusOverlay.classList.remove("hidden");
  el.statusTitle.textContent = title;
  el.statusDetail.textContent = detail;
  el.statusCard.classList.toggle("error", isError);
  el.statusSpinner.classList.toggle("hidden", isError);
  if (el.btnDismissStatus) {
    el.btnDismissStatus.classList.toggle("hidden", !isError);
  }
  if (el.statusActions) {
    el.statusActions.classList.toggle("hidden", !isError && !showFilamentFallback);
  }
  if (el.btnFallbackFilament) {
    el.btnFallbackFilament.classList.toggle("hidden", !showFilamentFallback);
  }
  if (el.btnStatusDismiss) {
    el.btnStatusDismiss.classList.toggle("hidden", !isError);
  }
}

function hideOverlay() {
  el.statusOverlay.classList.add("hidden");
}

function clearAllErrors() {
  hideOverlay();
  if (el.toastContainer) {
    const errToasts = el.toastContainer.querySelectorAll(".toast-item.error");
    errToasts.forEach((n) => n.remove());
  }
  if (typeof app !== "undefined" && app && app.isBooted() && app.getStatus() !== "error") {
    setConnPill("connected", app.getStatus() === "ready" ? "LIVE" : "SAB");
  }
}

onUncaughtRendererCrash = (msg) => {
  hideLoadingOverlayNow();
  setConnPill("error", "ERR");
  const engineLabel = isFilament ? "Filament WebGL2" : "Bevy WebGPU";
  showToast(
    `${engineLabel} renderer error: ${msg}. Open Console or switch renderer.`,
    "error",
    12000,
  );
};

if (el.btnDismissStatus) {
  el.btnDismissStatus.addEventListener("click", () => hideOverlay());
}
if (el.btnStatusDismiss) {
  el.btnStatusDismiss.addEventListener("click", () => hideOverlay());
}

// ---------------------------------------------------------------------------
// 3b. In-App Console Log Drawer Rendering & Wiring
// ---------------------------------------------------------------------------

function renderConsoleDrawer() {
  if (!el.consoleLogList) return;
  const unread = consoleStore.getUnreadBadgeCount();
  const unreadErrs = consoleStore.getUnreadErrorCount();
  if (el.consoleBadge) {
    el.consoleBadge.textContent = unread > 99 ? "99+" : String(unread);
    el.consoleBadge.classList.toggle("hidden", unread === 0);
    el.consoleBadge.classList.toggle("has-errors", unreadErrs > 0);
  }
  const counts = consoleStore.getCounts();
  if (el.consoleCount) {
    setTextIfChanged(el.consoleCount, String(counts.total));
  }
  if (!consoleStore.isDrawerOpen()) {
    return;
  }

  const entries = consoleStore.getEntries(consoleFilter);
  if (entries.length === 0) {
    el.consoleLogList.innerHTML = '<div class="empty-hint">No matching log entries.</div>';
    return;
  }

  const frag = document.createDocumentFragment();
  for (const e of entries) {
    const row = document.createElement("div");
    row.className = `console-row level-${e.level}`;

    const ts = document.createElement("span");
    ts.className = "console-ts";
    ts.textContent = formatLogTimestamp(e.timestampMs);

    const src = document.createElement("span");
    src.className = `console-src src-${e.source}`;
    src.textContent = e.source;

    const msg = document.createElement("span");
    msg.className = "console-msg";
    msg.textContent = e.message;

    row.appendChild(ts);
    row.appendChild(src);
    row.appendChild(msg);
    frag.appendChild(row);
  }
  el.consoleLogList.innerHTML = "";
  el.consoleLogList.appendChild(frag);
  if (consoleAutoScroll) {
    el.consoleLogList.scrollTop = el.consoleLogList.scrollHeight;
  }
}

function setConsoleOpen(open) {
  const next = Boolean(open);
  consoleStore.setDrawerOpen(next);
  el.consoleDrawer?.classList.toggle("hidden", !next);
  el.btnToggleConsole?.classList.toggle("active", next);
  el.btnToggleConsole?.setAttribute("aria-pressed", String(next));
  renderConsoleDrawer();
}

consoleStore.subscribe(() => renderConsoleDrawer());

if (el.btnToggleConsole) {
  el.btnToggleConsole.addEventListener("click", () => {
    setConsoleOpen(!consoleStore.isDrawerOpen());
  });
}
if (el.btnConsoleClose) {
  el.btnConsoleClose.addEventListener("click", () => setConsoleOpen(false));
}
if (el.btnConsoleClear) {
  el.btnConsoleClear.addEventListener("click", () => consoleStore.clear());
}
if (el.btnConsoleCopy) {
  el.btnConsoleCopy.addEventListener("click", () => {
    const text = consoleStore.formatForCopy(consoleFilter);
    if (navigator.clipboard && typeof navigator.clipboard.writeText === "function") {
      navigator.clipboard.writeText(text).then(
        () => showToast("Copied console logs to clipboard.", "info", 2500),
        () => showToast("Unable to copy logs to clipboard.", "warn", 3000),
      );
    }
  });
}
if (el.consoleFilterButtons && el.consoleFilterButtons.length > 0) {
  el.consoleFilterButtons.forEach((btn) => {
    btn.addEventListener("click", () => {
      consoleFilter = btn.dataset.level || "all";
      el.consoleFilterButtons.forEach((b) =>
        b.classList.toggle("active", b === btn),
      );
      renderConsoleDrawer();
    });
  });
}
if (el.consoleLogList) {
  el.consoleLogList.addEventListener("scroll", () => {
    const node = el.consoleLogList;
    consoleAutoScroll =
      node.scrollHeight - node.scrollTop - node.clientHeight < 28;
  });
}
renderConsoleDrawer();

function escapeHtml(str) {
  return String(str)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function formatVec3(v) {
  if (!Array.isArray(v) || v.length < 3) return "—";
  return `${v[0].toFixed(2)}, ${v[1].toFixed(2)}, ${v[2].toFixed(2)}`;
}

function syncSensorsToggleButton() {
  if (!el.btnToggleSensors) return;
  const active = worldHasSensors && sensorsVisible;
  el.btnToggleSensors.disabled = !worldHasSensors;
  el.btnToggleSensors.classList.toggle("active", active);
  el.btnToggleSensors.setAttribute("aria-pressed", String(active));
  el.btnToggleSensors.title = !worldHasSensors
    ? "No sensors in this world (try Mobile Robot or Warehouse)"
    : active
      ? "Hide Sensors & pause sensor rendering"
      : "Show Sensors & resume sensor rendering";
}

function setSensorsVisible(visible, opts = {}) {
  const syncWorker = opts.syncWorker !== false;
  sensorsVisible = Boolean(visible);
  el.sensorDock.classList.toggle("hidden", !sensorsVisible);
  el.sensorDock.setAttribute("aria-hidden", String(!sensorsVisible));
  syncSensorsToggleButton();
  if (syncWorker && typeof app !== "undefined" && app) {
    // When a sensor world is toggled OFF, disable worker SensorBatchTrigger RPCs
    // so GPU/CPU sensor cost drops to 0%; on sensorless/unknown worlds leave enabled
    // so uploaded/Fuel worlds with cameras/lidars auto-discover cleanly.
    app.setSensorsEnabled(worldHasSensors ? sensorsVisible : true);
  }
}

function getSensorSelectEl(kind) {
  if (kind === "rgb") return el.rgbSelect;
  if (kind === "depth") return el.depthSelect;
  return el.lidarSelect;
}

function syncSensorTopicSelector(kind) {
  const selectEl = getSensorSelectEl(kind);
  if (!selectEl) return;
  const choices = sensorMux.getTopics(kind);
  const selected = sensorMux.getSelectedTopic(kind);

  if (choices.length <= 1) {
    selectEl.classList.add("hidden");
    selectEl.innerHTML = "";
    return;
  }

  const digest = choices.map((c) => `${c.topic}=${c.label}`).join("|");
  if (selectEl.dataset.digest !== digest) {
    selectEl.dataset.digest = digest;
    selectEl.innerHTML = "";
    for (const c of choices) {
      const opt = document.createElement("option");
      opt.value = c.topic;
      opt.textContent = c.label;
      opt.title = c.topic;
      selectEl.appendChild(opt);
    }
  }
  if (selected && selectEl.value !== selected) {
    selectEl.value = selected;
  }
  selectEl.classList.remove("hidden");
}

function syncAllSensorTopicSelectors() {
  syncSensorTopicSelector("rgb");
  syncSensorTopicSelector("depth");
  syncSensorTopicSelector("lidar");
}

function collectSensorLabelsFromSceneTree(entities) {
  if (!Array.isArray(entities)) return;
  for (const ent of entities) {
    if (!ent || typeof ent !== "object") continue;
    const topic = typeof ent.topic === "string" ? ent.topic.trim() : "";
    const scoped =
      typeof ent.scoped_name === "string" && ent.scoped_name.trim()
        ? ent.scoped_name.trim()
        : typeof ent.name === "string" && ent.name.trim()
          ? ent.name.trim()
          : "";
    if (topic && scoped) {
      sensorScopedLabelsByTopic.set(topic, scoped);
    }
  }
}

function selectSensorTopic(kind, topic) {
  const res = sensorMux.selectTopic(kind, topic);
  syncSensorTopicSelector(kind);
  if (res.cachedFrame && sensorsVisible) {
    if (kind === "rgb") drawRgbFrame(res.cachedFrame, false, res.frameCount);
    else if (kind === "depth") drawDepthFrame(res.cachedFrame, false, res.frameCount);
    else if (kind === "lidar") drawLidarFrame(res.cachedFrame, false, res.frameCount);
  } else if (!res.cachedFrame) {
    if (kind === "rgb") setTextIfChanged(el.rgbMeta, "waiting…");
    else if (kind === "depth") setTextIfChanged(el.depthMeta, "waiting…");
    else if (kind === "lidar") setTextIfChanged(el.lidarMeta, "waiting…");
  }
  return res.selectedTopic;
}

for (const [kind, selectEl] of [
  ["rgb", el.rgbSelect],
  ["depth", el.depthSelect],
  ["lidar", el.lidarSelect],
]) {
  if (!selectEl) continue;
  selectEl.addEventListener("change", () => {
    selectSensorTopic(kind, selectEl.value);
  });
}

function resetSensorPreviewPlaceholders() {
  sensorCounts.rgb = 0;
  sensorCounts.depth = 0;
  sensorCounts.lidar = 0;
  sensorMux.reset();
  sensorScopedLabelsByTopic.clear();
  for (const canvas of [el.rgbCanvas, el.depthCanvas, el.lidarCanvas]) {
    if (!canvas) continue;
    const ctx = canvas.getContext("2d");
    if (ctx) {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
    }
  }
  for (const kind of ["rgb", "depth", "lidar"]) {
    const sel = getSensorSelectEl(kind);
    if (sel) {
      sel.dataset.digest = "";
      sel.innerHTML = "";
      sel.classList.add("hidden");
    }
  }
  setTextIfChanged(el.rgbMeta, "waiting…");
  setTextIfChanged(el.depthMeta, "waiting…");
  setTextIfChanged(el.lidarMeta, "waiting…");
}

function updateWorldUi(presetKey, syncWorker = true) {
  const preset = SERVERLESS_WORLD_PRESETS[presetKey];
  const hasSensors = Boolean(preset && preset.hasSensors);
  const hasDiffDrive = Boolean(preset && preset.hasDiffDrive);
  worldHasSensors = hasSensors;
  sensorsUserOverride = null;
  resetSensorPreviewPlaceholders();
  el.teleopSection.classList.toggle("hidden", !hasDiffDrive);
  if (el.pluginsSection) {
    el.pluginsSection.classList.toggle("hidden", !hasDiffDrive);
  }
  setSensorsVisible(hasSensors, { syncWorker });
}

function renderPluginsCard(plugins) {
  if (!el.pluginsSection || !el.pluginBadges) return;
  if (!plugins || plugins.length === 0) {
    const preset = SERVERLESS_WORLD_PRESETS[activeWorldKey];
    el.pluginsSection.classList.toggle("hidden", !(preset && preset.hasDiffDrive));
    el.pluginBadges.innerHTML = "";
    return;
  }
  el.pluginsSection.classList.remove("hidden");
  const hasDiffDrive = plugins.some(
    (p) =>
      /diff.?drive/i.test(String(p.name || p.filename || "")) ||
      (Array.isArray(p.topics) && p.topics.some((t) => String(t).includes("cmd_vel"))),
  );
  if (hasDiffDrive && el.teleopSection) {
    el.teleopSection.classList.remove("hidden");
  }
  const hasDriveToPose = plugins.some(
    (p) =>
      /drive.?to.?pose/i.test(String(p.name || p.filename || "")) ||
      (Array.isArray(p.topics) && p.topics.some((t) => String(t).includes("cmd_pose"))),
  );
  if (el.btnDemoGoal) {
    el.btnDemoGoal.classList.toggle("hidden", !hasDriveToPose);
  }
  el.pluginBadges.innerHTML = plugins
    .map((p) => {
      const shortName = String(p.name || p.filename || "plugin").replace(
        /^(?:gz::sim|ignition::gazebo)::systems::/,
        "",
      );
      return `<div class="plugin-pill" title="${escapeHtml(p.name)} (${escapeHtml(p.filename)}) on ${escapeHtml(p.model)}">
        <span class="plugin-pill-name">${escapeHtml(shortName)}</span>
        <span class="plugin-pill-tag mono">C++ Wasm</span>
      </div>`;
    })
    .join("");
}

function renderNavGoal(goal) {
  if (!el.pluginCmdPose) return;
  if (!goal) {
    el.pluginCmdPose.textContent = "—";
    return;
  }
  const counts = app.getTopicCounts();
  const reachedHtml = goal.reached
    ? '<span class="goal-reached-tag">Reached</span>'
    : "";
  el.pluginCmdPose.innerHTML = `${goal.x.toFixed(2)}, ${goal.y.toFixed(2)} (#${counts.cmdPose})${reachedHtml}`;
}

function renderOdom(odom) {
  if (!el.pluginOdom) return;
  if (!odom) {
    el.pluginOdom.textContent = "—";
    return;
  }
  const deg = ((odom.yaw * 180) / Math.PI).toFixed(0);
  el.pluginOdom.textContent = `${odom.x.toFixed(2)}, ${odom.y.toFixed(2)} · ${deg}° · ${odom.linearVel.toFixed(2)} m/s`;
}

function renderCmdVel(cmd) {
  if (!el.pluginCmdVel) return;
  if (!cmd) {
    el.pluginCmdVel.textContent = "0.00 m/s, 0.00 r/s";
    return;
  }
  el.pluginCmdVel.textContent = `${cmd.linearX.toFixed(2)} m/s, ${cmd.angularZ.toFixed(2)} r/s`;
}

function triggerDemoGoal() {
  const preset = SERVERLESS_WORLD_PRESETS[activeWorldKey];
  const g = (preset && preset.demoGoal) || [-0.6, -3.6, 0.0];
  app.sendDriveGoal(g[0], g[1], g[2]);
}

updateWorldUi(cfg.presetKey, false);

// ---------------------------------------------------------------------------
// 4. Sensor Canvas Renderers (RGB, Depth Turbo Colormap, 3D Lidar BEV Radar)
// ---------------------------------------------------------------------------

function turboColor(t) {
  const x = Math.max(0, Math.min(1, t));
  const r = Math.round(
    255 * Math.max(0, Math.min(1, 0.1357 + x * (4.6154 + x * (-42.6603 + x * (132.131 + x * (-152.9424 + x * 59.2864)))))),
  );
  const g = Math.round(
    255 * Math.max(0, Math.min(1, 0.0914 + x * (2.1942 + x * (4.843 + x * (-14.185 + x * (4.2773 + x * 2.8296)))))),
  );
  const b = Math.round(
    255 * Math.max(0, Math.min(1, 0.1067 + x * (12.6419 + x * (-60.582 + x * (110.3628 + x * (-89.9031 + x * 27.3482)))))),
  );
  return [r, g, b];
}

function drawRgbFrame(frame, countFrame = true, displayCount = null) {
  if (countFrame) sensorCounts.rgb++;
  const canvas = el.rgbCanvas;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;

  if (canvas.width !== frame.width || canvas.height !== frame.height) {
    canvas.width = frame.width;
    canvas.height = frame.height;
  }
  const img = ctx.createImageData(frame.width, frame.height);
  const dst = img.data;
  const src = frame.data;
  const pixelCount = frame.width * frame.height;

  if (src.length >= pixelCount * 4) {
    dst.set(src.subarray(0, pixelCount * 4));
  } else if (src.length >= pixelCount * 3) {
    for (let i = 0, j = 0; i < pixelCount * 3; i += 3, j += 4) {
      dst[j] = src[i];
      dst[j + 1] = src[i + 1];
      dst[j + 2] = src[i + 2];
      dst[j + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  const shown = displayCount !== null ? displayCount : sensorMux.getFrameCount("rgb") || sensorCounts.rgb;
  setTextIfChanged(el.rgbMeta, `${frame.width}×${frame.height} #${shown}`);
}

function drawDepthFrame(frame, countFrame = true, displayCount = null) {
  if (countFrame) sensorCounts.depth++;
  const canvas = el.depthCanvas;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;

  if (canvas.width !== frame.width || canvas.height !== frame.height) {
    canvas.width = frame.width;
    canvas.height = frame.height;
  }
  const img = ctx.createImageData(frame.width, frame.height);
  const dst = img.data;
  const src = frame.data;
  const minD = frame.minDepth || 0.1;
  const maxD = Math.max(minD + 0.1, frame.maxDepth || 10.0);
  const invSpan = 1.0 / (maxD - minD);
  let valid = 0;

  const n = Math.min(frame.width * frame.height, src.length);
  for (let i = 0; i < n; i++) {
    const d = src[i];
    const j = i * 4;
    if (Number.isFinite(d) && d >= minD && d <= maxD) {
      valid++;
      const t = 1.0 - (d - minD) * invSpan;
      const [r, g, b] = turboColor(t);
      dst[j] = r;
      dst[j + 1] = g;
      dst[j + 2] = b;
      dst[j + 3] = 255;
    } else {
      dst[j] = 10;
      dst[j + 1] = 16;
      dst[j + 2] = 26;
      dst[j + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  const _unusedDepthCount = displayCount;
  void _unusedDepthCount;
  setTextIfChanged(el.depthMeta, `${frame.width}×${frame.height} (${valid} px)`);
}

function drawLidarFrame(frame, countFrame = true, displayCount = null) {
  if (countFrame) sensorCounts.lidar++;
  const canvas = el.lidarCanvas;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;

  const w = canvas.width;
  const h = canvas.height;
  const cx = w * 0.5;
  const cy = h * 0.5;
  const maxPlotRange = Math.min(frame.rangeMax || 12, 12);
  const scale = (Math.min(w, h) * 0.45) / maxPlotRange;

  ctx.fillStyle = "#060a10";
  ctx.fillRect(0, 0, w, h);

  ctx.strokeStyle = "rgba(148, 163, 184, 0.18)";
  ctx.lineWidth = 1;
  for (let r = 2; r <= maxPlotRange; r += 2) {
    ctx.beginPath();
    ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
    ctx.stroke();
  }

  ctx.strokeStyle = "rgba(56, 189, 248, 0.35)";
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(cx, cy - maxPlotRange * scale);
  ctx.stroke();

  if (frame.points && frame.points.length >= 3) {
    const pts = frame.points;
    for (let i = 0; i + 2 < pts.length; i += 3) {
      const x = pts[i];
      const y = pts[i + 1];
      const z = pts[i + 2];
      if (!Number.isFinite(x) || !Number.isFinite(y) || (x === 0 && y === 0 && z === 0)) {
        continue;
      }
      const px = cx - y * scale;
      const py = cy - x * scale;
      if (px < 0 || px >= w || py < 0 || py >= h) continue;
      const [r, g, b] = turboColor((z + 0.5) / 2.5);
      ctx.fillStyle = `rgb(${r},${g},${b})`;
      ctx.fillRect(px - 1, py - 1, 2, 2);
    }
  } else if (frame.ranges && frame.ranges.length > 0) {
    const ranges = frame.ranges;
    const cols = Math.max(1, frame.width || ranges.length);
    const step = cols > 1 ? (frame.hMax - frame.hMin) / (cols - 1) : 0;
    ctx.fillStyle = "#34d399";
    for (let i = 0; i < ranges.length; i++) {
      const r = ranges[i];
      if (!Number.isFinite(r) || r < frame.rangeMin || r > frame.rangeMax) continue;
      const col = i % cols;
      const angle = frame.hMin + col * step;
      const x = r * Math.cos(angle);
      const y = r * Math.sin(angle);
      const px = cx - y * scale;
      const py = cy - x * scale;
      ctx.fillRect(px - 1, py - 1, 2, 2);
    }
  }

  ctx.fillStyle = "#38bdf8";
  ctx.beginPath();
  ctx.arc(cx, cy, 3, 0, Math.PI * 2);
  ctx.fill();

  const shown = displayCount !== null ? displayCount : sensorMux.getFrameCount("lidar") || sensorCounts.lidar;
  setTextIfChanged(el.lidarMeta, `${frame.hitCount} hits #${shown}`);
}

function repaintLatestSensorFrames() {
  if (!sensorsVisible || typeof app === "undefined" || !app) return;
  const rgb = sensorMux.getSelectedFrame("rgb") || app.getLatestRgbFrame();
  if (rgb) drawRgbFrame(rgb, false, sensorMux.getFrameCount("rgb") || sensorCounts.rgb);
  const depth = sensorMux.getSelectedFrame("depth") || app.getLatestDepthFrame();
  if (depth) drawDepthFrame(depth, false, sensorMux.getFrameCount("depth") || sensorCounts.depth);
  const lidar = sensorMux.getSelectedFrame("lidar") || app.getLatestLidarFrame();
  if (lidar) drawLidarFrame(lidar, false, sensorMux.getFrameCount("lidar") || sensorCounts.lidar);
}

function handleIncomingSensorFrame(kind, frame) {
  // Drop stale sensor frames from the previous world while a world switch is in flight.
  if (
    typeof app !== "undefined" &&
    app &&
    (app.getStatus() !== "ready" ||
      (progressState.visible &&
        progressState.worldSwitchDispatched &&
        app.getWorldReadySeq() <= progressState.baselineReadySeq))
  ) {
    return;
  }
  const topic = frame && frame.topic ? String(frame.topic) : `/${kind}`;
  const scopedLabel = sensorScopedLabelsByTopic.get(topic);
  const res = sensorMux.ingestFrame(kind, topic, frame, scopedLabel);
  if (res.topicListChanged) {
    syncSensorTopicSelector(kind);
  }
  if (!worldHasSensors) {
    worldHasSensors = true;
    syncSensorsToggleButton();
  }
  if (sensorsUserOverride === null && !sensorsVisible) {
    setSensorsVisible(true, { syncWorker: false });
  }
  if (!sensorsVisible) {
    // User explicitly toggled Sensors OFF — never re-open #sensor-dock and
    // skip expensive 2D canvas drawing while hidden.
    sensorCounts[kind]++;
    return;
  }
  // Only paint frames matching the locked topic for this card so multiple
  // sensors of the same kind (e.g. front vs back camera) never alternate!
  if (!res.shouldRender) {
    return;
  }
  if (kind === "rgb") drawRgbFrame(frame, true, res.frameCountForTopic);
  else if (kind === "depth") drawDepthFrame(frame, true, res.frameCountForTopic);
  else if (kind === "lidar") drawLidarFrame(frame, true, res.frameCountForTopic);
}

// ---------------------------------------------------------------------------
// 5. Collapsible Hierarchical Entity Tree & Component Inspector
// ---------------------------------------------------------------------------

const KIND_BADGE = {
  world: { glyph: "W", title: "World" },
  model: { glyph: "M", title: "Model" },
  link: { glyph: "L", title: "Link" },
  visual: { glyph: "V", title: "Visual" },
  sensor: { glyph: "S", title: "Sensor" },
  light: { glyph: "☀", title: "Light" },
};

const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;

function getPoseInputElements() {
  return [
    el.posePx,
    el.posePy,
    el.posePz,
    el.poseRoll,
    el.posePitch,
    el.poseYaw,
  ];
}

function isEditingPoseInspector() {
  const active = document.activeElement;
  return Boolean(active && getPoseInputElements().includes(active));
}

function syncPoseInspector(force = false, explicitPose = null) {
  if (!el.poseInspector) return;
  if (selectedEntityId === null) {
    el.poseInspector.classList.add("hidden");
    return;
  }
  const scene = app.getScene();
  const pose = explicitPose || scene?.getEntityPose(selectedEntityId);
  if (!pose || (!pose.found && !explicitPose)) {
    el.poseInspector.classList.add("hidden");
    return;
  }
  el.poseInspector.classList.remove("hidden");
  if (!force && isEditingPoseInspector()) {
    return;
  }
  const pos = pose.pos || pose.position;
  const quat = pose.quat || pose.orientation;
  if (!pos || !quat) return;
  const [roll, pitch, yaw] = quatToEulerRpy(quat);
  if (el.posePx) el.posePx.value = pos[0].toFixed(3);
  if (el.posePy) el.posePy.value = pos[1].toFixed(3);
  if (el.posePz) el.posePz.value = pos[2].toFixed(3);
  if (el.poseRoll) el.poseRoll.value = (roll * RAD_TO_DEG).toFixed(1);
  if (el.posePitch) el.posePitch.value = (pitch * RAD_TO_DEG).toFixed(1);
  if (el.poseYaw) el.poseYaw.value = (yaw * RAD_TO_DEG).toFixed(1);
}

function applyPoseInspectorEdit() {
  if (selectedEntityId === null) return;
  const px = Number(el.posePx?.value);
  const py = Number(el.posePy?.value);
  const pz = Number(el.posePz?.value);
  const rollDeg = Number(el.poseRoll?.value);
  const pitchDeg = Number(el.posePitch?.value);
  const yawDeg = Number(el.poseYaw?.value);
  if (
    !Number.isFinite(px) ||
    !Number.isFinite(py) ||
    !Number.isFinite(pz) ||
    !Number.isFinite(rollDeg) ||
    !Number.isFinite(pitchDeg) ||
    !Number.isFinite(yawDeg)
  ) {
    return;
  }
  const quat = eulerRpyToQuat(
    rollDeg * DEG_TO_RAD,
    pitchDeg * DEG_TO_RAD,
    yawDeg * DEG_TO_RAD,
  );
  const livePose = app.getScene()?.getEntityPose(selectedEntityId);
  const name = livePose?.name || selectedEntityName || "";
  app.setEntityPose(selectedEntityId, name, [px, py, pz], quat);
}

for (const inp of getPoseInputElements()) {
  if (!inp) continue;
  inp.addEventListener("change", () => applyPoseInspectorEdit());
  inp.addEventListener("keydown", (ev) => {
    if (ev.key === "Enter") {
      applyPoseInspectorEdit();
      inp.blur();
    }
  });
}

function renderSelection(pick, nodeKey = null) {
  selectedEntityId = pick && pick.hit ? pick.entityId || pick.visualId : null;
  selectedEntityName = pick && pick.hit ? String(pick.name || "") : "";
  if (nodeKey !== null) {
    selectedTreeKey = nodeKey;
  } else if (!pick || !pick.hit) {
    selectedTreeKey = null;
  }
  el.btnFocusSel.disabled = selectedEntityId === null;
  el.btnUnselect.disabled = selectedEntityId === null;

  if (!pick || !pick.hit) {
    el.selectionInfo.innerHTML =
      '<div class="empty-hint" style="grid-column:1/-1">Click an object or Alt+Drag to apply force</div>';
    el.poseInspector?.classList.add("hidden");
  } else {
    el.selectionInfo.innerHTML = `
      <span class="kv-key">Name</span>
      <span class="kv-val" title="${escapeHtml(pick.name)}">${escapeHtml(pick.name || "(unnamed)")}</span>
      <span class="kv-key">Entity ID</span>
      <span class="kv-val mono">${pick.entityId}</span>
      <span class="kv-key">Hit Pos</span>
      <span class="kv-val mono">${formatVec3(pick.hitPos)}</span>
      <span class="kv-key">Distance</span>
      <span class="kv-val mono">${pick.distance > 0 ? pick.distance.toFixed(2) + " m" : "—"}</span>
    `;
    syncPoseInspector(true);
  }
  const rows = el.entityList.querySelectorAll(".tree-row");
  rows.forEach((row) => {
    const id = Number(row.dataset.entityId);
    const key = row.dataset.nodeKey;
    const isSel =
      (selectedTreeKey && key === selectedTreeKey) ||
      (!selectedTreeKey && selectedEntityId !== null && id === selectedEntityId);
    row.classList.toggle("selected", Boolean(isSel));
  });
}

function seedDefaultExpansion(roots, worldKey) {
  if (initializedExpandWorld.has(worldKey) || roots.length === 0) return;
  initializedExpandWorld.add(worldKey);
  for (const root of roots) {
    expandedTreeKeys.add(root.key);
    for (const child of root.children) {
      if (
        child.kind === "model" &&
        (/dingo|robot|vehicle/i.test(child.name) || root.children.length <= 4)
      ) {
        expandedTreeKeys.add(child.key);
        for (const grand of child.children) {
          if (grand.kind === "link" && /base|chassis/i.test(grand.name)) {
            expandedTreeKeys.add(grand.key);
          }
        }
      }
    }
  }
}

function collectAllParentKeys(nodes, out = []) {
  for (const n of nodes) {
    if (n.children.length > 0) {
      out.push(n.key);
      collectAllParentKeys(n.children, out);
    }
  }
  return out;
}

function buildTreeDigest(nodes, query, expandedSet) {
  const parts = [`q=${query}`, `exp=${Array.from(expandedSet).sort().join(",")}`];
  const walk = (arr) => {
    for (const n of arr) {
      parts.push(`${n.key}:${n.name}:${n.selectableId}`);
      if (n.children.length > 0) walk(n.children);
    }
  };
  walk(nodes);
  return parts.join("|");
}

let lastBuiltRoots = [];

function renderEntityTree(force = false) {
  const roots = buildSceneHierarchy(
    cachedSceneTree,
    cachedEntities,
    app.getWorldName(),
  );
  lastBuiltRoots = roots;
  seedDefaultExpansion(roots, `${activeWorldKey}:${app.getWorldName()}`);

  const query = (el.entitySearch.value || "").trim();
  const filtered = filterSceneTree(roots, query);
  el.entityCount.textContent = String(filtered.selectableCount);

  const effectiveExpanded = query
    ? new Set([...expandedTreeKeys, ...filtered.autoExpandedKeys])
    : expandedTreeKeys;

  const digest = buildTreeDigest(filtered.roots, query, effectiveExpanded);
  if (!force && digest === lastTreeDigest) return;
  lastTreeDigest = digest;

  if (filtered.roots.length === 0) {
    el.entityList.innerHTML = query
      ? '<div class="empty-hint">No matching entities</div>'
      : '<div class="empty-hint">Waiting for MuJoCo scene tree…</div>';
    return;
  }

  const frag = document.createDocumentFragment();
  const renderNode = (node, depth) => {
    const hasChildren = node.children.length > 0;
    const isExpanded = hasChildren && effectiveExpanded.has(node.key);
    const badge = KIND_BADGE[node.kind] || KIND_BADGE.visual;

    const row = document.createElement("div");
    row.className = "tree-row";
    row.setAttribute("role", "treeitem");
    if (hasChildren) {
      row.setAttribute("aria-expanded", String(isExpanded));
    }
    row.style.paddingLeft = `${6 + depth * 13}px`;
    row.dataset.nodeKey = node.key;
    row.dataset.nodeKind = node.kind;
    row.dataset.entityId = String(node.selectableId || node.id);

    const isSelected =
      (selectedTreeKey && selectedTreeKey === node.key) ||
      (!selectedTreeKey &&
        selectedEntityId !== null &&
        node.selectableId === selectedEntityId);
    if (isSelected) row.classList.add("selected");
    if (filtered.matchedKeys.has(node.key)) row.classList.add("search-hit");

    const chevron = document.createElement("button");
    chevron.type = "button";
    chevron.className = `tree-chevron${hasChildren ? "" : " leaf"}`;
    chevron.textContent = isExpanded ? "▾" : "▸";
    chevron.title = isExpanded ? "Collapse" : "Expand";
    if (hasChildren) {
      chevron.addEventListener("click", (ev) => {
        ev.stopPropagation();
        if (expandedTreeKeys.has(node.key)) {
          expandedTreeKeys.delete(node.key);
        } else {
          expandedTreeKeys.add(node.key);
        }
        renderEntityTree(true);
      });
    }

    const kindEl = document.createElement("span");
    kindEl.className = `tree-kind-badge kind-${node.kind}`;
    kindEl.textContent = badge.glyph;
    kindEl.title = node.sensorType
      ? `${badge.title} (${node.sensorType})`
      : node.lightType
        ? `${badge.title} (${node.lightType})`
        : badge.title;

    const labelEl = document.createElement("span");
    labelEl.className = "tree-label";
    labelEl.textContent = node.name;
    labelEl.title = node.scopedName;

    const metaEl = document.createElement("span");
    metaEl.className = "tree-meta mono";
    metaEl.textContent = hasChildren
      ? `(${node.children.length})`
      : `#${node.selectableId || node.id}`;

    row.appendChild(chevron);
    row.appendChild(kindEl);
    row.appendChild(labelEl);
    row.appendChild(metaEl);

    row.addEventListener("click", () => {
      const selId = node.selectableId || node.id;
      if (node.kind !== "world" && selId > 0) {
        app.getScene()?.setSelectedEntity(selId);
        renderSelection(
          {
            hit: true,
            entityId: selId,
            visualId: node.visualId || selId,
            name: node.scopedName,
            hitPos: [...node.worldPose],
            hitNormal: [0, 0, 1],
            distance: 0,
          },
          node.key,
        );
      } else if (hasChildren) {
        if (expandedTreeKeys.has(node.key)) expandedTreeKeys.delete(node.key);
        else expandedTreeKeys.add(node.key);
        renderEntityTree(true);
      }
    });

    row.addEventListener("dblclick", () => {
      const selId = node.selectableId || node.id;
      if (node.kind !== "world" && selId > 0) {
        app.getScene()?.focusEntity(selId);
      }
    });

    frag.appendChild(row);
    if (isExpanded) {
      for (const child of node.children) {
        renderNode(child, depth + 1);
      }
    }
  };

  for (const root of filtered.roots) {
    renderNode(root, 0);
  }
  el.entityList.innerHTML = "";
  el.entityList.appendChild(frag);
}

// ---------------------------------------------------------------------------
// 6. Instantiate ServerlessGazebo
// ---------------------------------------------------------------------------

const app = new ServerlessGazebo({
  renderer: cfg.renderer,
  elementId: "gz-scene",
  workerUrl: cfg.workerUrl,
  wasmPkgUrl: cfg.wasmPkgUrl,
  filamentPkgUrl: cfg.filamentPkgUrl,
  assetBaseUrl: cfg.assetBaseUrl,
  envMapUrl: cfg.envMapUrl,
  quality: cfg.quality,
  worldName: cfg.preset.worldName,
  sdfUrl: cfg.sdfUrl,
  paused: cfg.paused,
  cameraPose: cfg.camPose,
  iblIntensity: cfg.iblIntensity,
  exposureEv: cfg.exposureEv,
  onStatusChange: (status) => {
    if (status === "ready" || status === "running") {
      hideOverlay();
      setConnPill("connected", status === "ready" ? "LIVE" : "SAB");
      renderLoadingOverlay(app.getScene()?.getLiveStats() ?? null);
    } else if (status === "error") {
      hideLoadingOverlayNow();
      setConnPill("error", "ERR");
    } else {
      setConnPill("connecting", "BOOT");
    }
  },
  onError: (err) => {
    hideLoadingOverlayNow();
    const msg = err && err.message ? err.message : String(err);
    logToConsole("error", app.isBooted() ? "sim" : "render", msg);
    if (app.isBooted()) {
      // Non-fatal simulation/world error on an already running renderer:
      // surface as dismissible error toast instead of locking the viewport.
      showToast(`Simulation error: ${msg}`, "error", 9500);
    } else {
      showOverlay(
        isFilament ? "Filament WebGL2 Error" : "Bevy WebGPU Error",
        msg,
        true,
        !isFilament,
      );
    }
  },
  onLog: (entry) => {
    const src =
      entry.source === "sim" ||
      entry.source === "fuel" ||
      entry.source === "zip" ||
      entry.source === "render" ||
      entry.source === "ui"
        ? entry.source
        : "sim";
    logToConsole(entry.level || "info", src, entry.message || "");
  },
  onPoseChange: (update) => {
    if (selectedEntityId !== null && update.entityId === selectedEntityId) {
      syncPoseInspector(false, {
        found: true,
        pos: update.position,
        quat: update.orientation,
      });
    }
  },
  onSelect: (pick) => renderSelection(pick, null),
  onDragUpdate: (state) => {
    if (!state.active || !state.force) {
      el.dragReadout.classList.add("hidden");
      return;
    }
    const mag = Math.hypot(state.force[0], state.force[1], state.force[2]);
    el.dragForceVal.textContent = `${mag.toFixed(1)} N [${formatVec3(state.force)}]`;
    el.dragReadout.classList.remove("hidden");
  },
  onTopics: (topics) => {
    const hasCmdVel = topics.some((t) => t.topic && t.topic.includes("cmd_vel"));
    if (hasCmdVel) {
      el.teleopSection.classList.remove("hidden");
    }
    const enriched = topics.map((t) => ({
      topic: t.topic,
      msg_type: t.msg_type,
      label: sensorScopedLabelsByTopic.get(t.topic) || undefined,
    }));
    sensorMux.registerTopics(enriched);
    syncAllSensorTopicSelectors();
    const hasRegisteredSensors =
      sensorMux.getTopics("rgb").length > 0 ||
      sensorMux.getTopics("depth").length > 0 ||
      sensorMux.getTopics("lidar").length > 0;
    if (!hasRegisteredSensors) {
      worldHasSensors = false;
      setSensorsVisible(false, { syncWorker: false });
    }
  },
  onPlugins: (plugins) => renderPluginsCard(plugins),
  onSceneTree: (entities) => {
    cachedSceneTree = entities;
    collectSensorLabelsFromSceneTree(entities);
    for (const kind of ["rgb", "depth", "lidar"]) {
      for (const ch of sensorMux.getTopics(kind)) {
        const lbl = sensorScopedLabelsByTopic.get(ch.topic);
        if (lbl) sensorMux.registerTopic(kind, ch.topic, lbl);
      }
    }
    syncAllSensorTopicSelectors();
    renderEntityTree(true);
  },
  onWarnings: (warnings) => {
    for (const w of warnings) {
      logToConsole("warn", "sim", w);
    }
    for (const w of warnings.slice(0, 3)) {
      showToast(w, "warn", 7500);
    }
    if (warnings.length > 3) {
      showToast(`+${warnings.length - 3} more SDF warning(s) — see Console.`, "warn", 5500);
    }
  },
  onOdom: (odom) => renderOdom(odom),
  onCmdVel: (cmd) => renderCmdVel(cmd),
  onDriveGoal: (goal) => renderNavGoal(goal),
  onStats: (st) => {
    const rtfPct = `${(st.rtf * 100).toFixed(1)}%`;
    setTextIfChanged(el.valRtf, rtfPct);
    setTextIfChanged(el.valSimTime, `${st.simTime.toFixed(2)}s`);
    setTextIfChanged(el.statRtf, rtfPct);
  },
  onRgbFrame: (frame) => handleIncomingSensorFrame("rgb", frame),
  onDepthFrame: (frame) => handleIncomingSensorFrame("depth", frame),
  onLidarFrame: (frame) => handleIncomingSensorFrame("lidar", frame),
});

// ---------------------------------------------------------------------------
// 7. Client-Side Zipped .sdf + Assets Upload (Button + Drag-and-Drop)
// ---------------------------------------------------------------------------

function upsertCustomWorldOption(value, label) {
  let opt =
    Array.from(el.worldSelect.options).find((o) => o.value === value) || null;
  if (!opt) {
    opt = document.createElement("option");
    opt.value = value;
    el.worldSelect.appendChild(opt);
  }
  opt.textContent = label;
  el.worldSelect.value = value;
}

function registerCachedCustomWorld(optionKey, entry) {
  if (cachedCustomWorlds.has(optionKey)) {
    cachedCustomWorlds.delete(optionKey);
  }
  cachedCustomWorlds.set(optionKey, entry);
  while (cachedCustomWorlds.size > MAX_CACHED_CUSTOM_WORLDS) {
    const oldestKey = cachedCustomWorlds.keys().next().value;
    if (!oldestKey) break;
    cachedCustomWorlds.delete(oldestKey);
    const staleOpt = Array.from(el.worldSelect.options).find(
      (o) => o.value === oldestKey,
    );
    if (staleOpt) staleOpt.remove();
  }
}

async function reloadCachedCustomWorld(optionKey) {
  const entry = cachedCustomWorlds.get(optionKey);
  if (!entry || !entry.loaded) {
    logToConsole("warn", "ui", `Cached custom world "${optionKey}" is no longer available.`);
    return null;
  }
  const loadToken = ++activeCustomLoadToken;
  const { loaded, kind, label, fuelUri } = entry;
  clearAllErrors();
  activeFuelUri = kind === "fuel" ? fuelUri : "";
  activeCustomLabel = label;
  if (kind === "fuel") {
    lastFuelResult = loaded;
  } else {
    lastUploadResult = loaded;
  }
  // Refresh LRU recency in cachedCustomWorlds
  cachedCustomWorlds.delete(optionKey);
  cachedCustomWorlds.set(optionKey, entry);

  el.worldSelect.value = optionKey;
  resetLoadingOverlay(optionKey, "world");
  resetUiForCustomWorldLoad();

  let succeeded = false;
  try {
    await waitForWorkerReady();
    if (loadToken !== activeCustomLoadToken) {
      succeeded = true;
      return loaded;
    }

    resetSensorPreviewPlaceholders();
    markWorldLoadDispatched(40);

    await app.loadCustomWorld({
      worldName: loaded.worldName,
      sdfXml: loaded.sdfXml,
      envMapUrl: loaded.envMapUrl,
      cameraPose: loaded.cameraPose,
      virtualFiles: loaded.virtualFiles,
      virtualAssets: loaded.virtualAssets,
      virtualAliasMap: loaded.virtualAliasMap,
      warnings: loaded.warnings,
      paused: cfg.explicitPaused,
    });

    logToConsole(
      "info",
      kind === "fuel" ? "fuel" : "zip",
      `Reloaded cached ${kind === "fuel" ? "Fuel" : "uploaded"} world "${label}" (${loaded.assetCount} asset(s)).`,
    );
    succeeded = true;
    return loaded;
  } catch (err) {
    const msg = err && err.message ? err.message : String(err);
    logToConsole("error", kind === "fuel" ? "fuel" : "zip", `Failed to reload "${label}": ${msg}`);
    showToast(`Failed to reload "${label}": ${msg}`, "error", 9000);
    throw err;
  } finally {
    if (!succeeded) {
      hideLoadingOverlayNow();
    }
  }
}

function resetUiForCustomWorldLoad() {
  worldHasSensors = false;
  sensorsUserOverride = null;
  resetSensorPreviewPlaceholders();
  el.teleopSection.classList.add("hidden");
  if (el.pluginsSection) el.pluginsSection.classList.add("hidden");
  setSensorsVisible(false, { syncWorker: false });
  app.setSensorsEnabled(true);
  renderPluginsCard([]);
  renderNavGoal(null);
  renderOdom(null);
  renderCmdVel(null);
  cachedSceneTree = [];
  cachedEntities = [];
  lastTreeDigest = "";
  renderSelection(null, null);
  renderEntityTree(true);
}

async function handleZipBufferUpload(arrayBuffer, fileName = "uploaded.zip") {
  const loadToken = ++activeCustomLoadToken;
  clearAllErrors();
  activeFuelUri = "";
  activeCustomLabel = fileName.replace(/\.zip$/i, "");
  logToConsole("info", "zip", `Loading archive "${fileName}" (${(arrayBuffer.byteLength / (1024 * 1024)).toFixed(2)} MB)…`);
  resetLoadingOverlay("__uploaded__", "upload");
  progressState.customStage = `Extracting ${fileName}…`;
  progressState.customDetail = "Reading SDF & embedded assets locally…";
  renderLoadingOverlay();

  let succeeded = false;
  try {
    const loaded = await loadZippedWorld(arrayBuffer, {
      fileName,
      converterModuleUrl: "/dist/gzweb-mesh-converter.module.js",
      onProgress: (stage, detail) => {
        if (loadToken !== activeCustomLoadToken) return;
        progressState.customStage = stage;
        progressState.customDetail = detail || "";
        progressState.maxPct = Math.min(72, progressState.maxPct + 8);
        renderLoadingOverlay();
      },
    });
    if (loadToken !== activeCustomLoadToken) {
      succeeded = true;
      return loaded;
    }

    const optionKey = `__uploaded__:${loaded.worldName}`;
    lastUploadResult = loaded;
    activeCustomLabel = loaded.worldName;
    activeWorldKey = optionKey;
    registerCachedCustomWorld(optionKey, {
      kind: "uploaded",
      label: loaded.worldName,
      fuelUri: "",
      loaded,
    });
    upsertCustomWorldOption(optionKey, `Uploaded: ${loaded.worldName}`);
    resetUiForCustomWorldLoad();

    await waitForWorkerReady();
    if (loadToken !== activeCustomLoadToken) {
      succeeded = true;
      return loaded;
    }

    resetSensorPreviewPlaceholders();
    markWorldLoadDispatched(75);

    await app.loadCustomWorld({
      worldName: loaded.worldName,
      sdfXml: loaded.sdfXml,
      envMapUrl: loaded.envMapUrl,
      cameraPose: loaded.cameraPose,
      virtualFiles: loaded.virtualFiles,
      virtualAssets: loaded.virtualAssets,
      virtualAliasMap: loaded.virtualAliasMap,
      warnings: loaded.warnings,
      paused: cfg.explicitPaused,
    });

    const parts = [];
    if (loaded.fetchedFuelModels && loaded.fetchedFuelModels.length > 0) {
      parts.push(`${loaded.fetchedFuelModels.length} Fuel include(s)`);
    }
    if (loaded.convertedMeshes.length > 0) {
      parts.push(`${loaded.convertedMeshes.length} converted to GLB`);
    }
    const extra = parts.length > 0 ? ` (${parts.join(", ")})` : "";
    const okMsg = `Loaded "${loaded.worldName}" locally${extra} — ${loaded.assetCount} asset(s).`;
    logToConsole("info", "zip", okMsg);
    showToast(okMsg, "info", 5500);
    succeeded = true;
    return loaded;
  } catch (err) {
    const msg = err && err.message ? err.message : String(err);
    logToConsole("error", "zip", `Upload failed for "${fileName}": ${msg}`);
    showToast(`Upload failed: ${msg}`, "error", 9000);
    throw err;
  } finally {
    if (!succeeded) {
      hideLoadingOverlayNow();
    }
  }
}

function waitForWorkerReady(timeoutMs = 10000) {
  if (app.getStatus() === "ready") {
    return Promise.resolve();
  }
  return new Promise((resolve) => {
    let settled = false;
    const done = () => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      unsub();
      resolve();
    };
    const timer = setTimeout(done, timeoutMs);
    const unsub = app.getTransport().onReady(done);
    if (app.getStatus() === "ready") done();
  });
}

async function handleFuelUriLoad(rawUri) {
  const loadToken = ++activeCustomLoadToken;
  clearAllErrors();
  const trimmed = String(rawUri || "").trim();
  const parsed = parseFuelUri(trimmed);
  if (!parsed) {
    const msg =
      "Invalid Gazebo Fuel URI. Use https://fuel.gazebosim.org/1.0/<owner>/<models|worlds>/<name> or https://app.gazebosim.org/<owner>/fuel/<models|worlds>/<name>.";
    hideLoadingOverlayNow();
    logToConsole("error", "fuel", `${msg} (got "${trimmed}")`);
    showToast(msg, "error", 7500);
    throw new Error(msg);
  }

  setFuelModalOpen(false);
  activeFuelUri = parsed.canonicalUri;
  activeCustomLabel = parsed.name;
  logToConsole("info", "fuel", `Fetching Fuel ${parsed.type === "worlds" ? "world" : "model"} "${parsed.owner}/${parsed.name}"…`);
  resetLoadingOverlay("__fuel__", "upload");
  progressState.customStage = `Fetching Fuel ${parsed.type === "worlds" ? "world" : "model"} "${parsed.name}"…`;
  progressState.customDetail = `${parsed.owner}/${parsed.name}`;
  renderLoadingOverlay();

  let succeeded = false;
  try {
    const loaded = await loadFuelWorld(trimmed, {
      converterModuleUrl: "/dist/gzweb-mesh-converter.module.js",
      onProgress: (stage, detail) => {
        if (loadToken !== activeCustomLoadToken) return;
        progressState.customStage = stage;
        progressState.customDetail = detail || "";
        progressState.maxPct = Math.min(76, progressState.maxPct + 5);
        renderLoadingOverlay();
      },
    });
    if (loadToken !== activeCustomLoadToken) {
      succeeded = true;
      return loaded;
    }

    const optionKey = `__fuel__:${parsed.canonicalUri}`;
    lastFuelResult = loaded;
    activeCustomLabel = parsed.name;
    activeWorldKey = optionKey;
    registerCachedCustomWorld(optionKey, {
      kind: "fuel",
      label: parsed.name,
      fuelUri: parsed.canonicalUri,
      loaded,
    });
    upsertCustomWorldOption(optionKey, `Fuel: ${parsed.name}`);
    resetUiForCustomWorldLoad();

    await waitForWorkerReady();
    if (loadToken !== activeCustomLoadToken) {
      succeeded = true;
      return loaded;
    }

    resetSensorPreviewPlaceholders();
    markWorldLoadDispatched(78);

    await app.loadCustomWorld({
      worldName: loaded.worldName,
      sdfXml: loaded.sdfXml,
      envMapUrl: loaded.envMapUrl,
      cameraPose: loaded.cameraPose,
      virtualFiles: loaded.virtualFiles,
      virtualAssets: loaded.virtualAssets,
      virtualAliasMap: loaded.virtualAliasMap,
      warnings: loaded.warnings,
      paused: cfg.explicitPaused,
    });

    const parts = [];
    if (loaded.fetchedModels.length > 0) {
      parts.push(`${loaded.fetchedModels.length} Fuel model(s)`);
    }
    if (loaded.deduplicatedIncludes > 0) {
      parts.push(`${loaded.deduplicatedIncludes} deduped`);
    }
    if (loaded.convertedMeshes.length > 0) {
      parts.push(`${loaded.convertedMeshes.length} GLB`);
    }
    const extra = parts.length > 0 ? ` (${parts.join(", ")})` : "";
    const okMsg = `Loaded Fuel "${parsed.name}"${extra} — ${loaded.assetCount} asset(s).`;
    logToConsole("info", "fuel", okMsg);
    showToast(okMsg, "info", 6000);
    succeeded = true;
    return loaded;
  } catch (err) {
    const msg = err && err.message ? err.message : String(err);
    logToConsole("error", "fuel", `Fuel load failed for "${parsed.owner}/${parsed.name}": ${msg}`);
    showToast(`Fuel load failed: ${msg}`, "error", 9500);
    throw err;
  } finally {
    if (!succeeded) {
      hideLoadingOverlayNow();
    }
  }
}

if (el.fuelForm && el.inputFuelUri) {
  el.fuelForm.addEventListener("submit", (ev) => {
    ev.preventDefault();
    const uri = (el.inputFuelUri.value || "").trim();
    if (!uri) return;
    void handleFuelUriLoad(uri).catch(() => {});
  });
}

if (el.fuelChips && el.fuelChips.length > 0) {
  el.fuelChips.forEach((chip) => {
    chip.addEventListener("click", () => {
      const uri = chip.dataset.fuelUri;
      if (!uri) return;
      if (el.inputFuelUri) el.inputFuelUri.value = uri;
      void handleFuelUriLoad(uri).catch(() => {});
    });
  });
}

async function handleZipFileUpload(file) {
  if (!file) return null;
  if (!/\.zip$/i.test(file.name)) {
    showToast("Please upload a .zip archive containing an .sdf world or model.", "error", 6000);
    return null;
  }
  const ab = await file.arrayBuffer();
  return handleZipBufferUpload(ab, file.name);
}

if (el.btnUploadZip && el.inputUploadZip) {
  el.btnUploadZip.addEventListener("click", () => {
    el.inputUploadZip.value = "";
    el.inputUploadZip.click();
  });
  el.inputUploadZip.addEventListener("change", () => {
    const file = el.inputUploadZip.files && el.inputUploadZip.files[0];
    if (file) {
      void handleZipFileUpload(file).catch(() => {});
    }
  });
}

let dragEnterDepth = 0;
window.addEventListener("dragenter", (ev) => {
  if (!ev.dataTransfer || !Array.from(ev.dataTransfer.types || []).includes("Files")) {
    return;
  }
  ev.preventDefault();
  dragEnterDepth++;
  el.dropzoneOverlay?.classList.remove("hidden");
});
window.addEventListener("dragover", (ev) => {
  if (dragEnterDepth > 0) {
    ev.preventDefault();
    if (ev.dataTransfer) ev.dataTransfer.dropEffect = "copy";
  }
});
window.addEventListener("dragleave", () => {
  if (dragEnterDepth > 0) {
    dragEnterDepth--;
    if (dragEnterDepth === 0) {
      el.dropzoneOverlay?.classList.add("hidden");
    }
  }
});
window.addEventListener("drop", (ev) => {
  dragEnterDepth = 0;
  el.dropzoneOverlay?.classList.add("hidden");
  const file = ev.dataTransfer && ev.dataTransfer.files && ev.dataTransfer.files[0];
  if (file) {
    ev.preventDefault();
    void handleZipFileUpload(file).catch(() => {});
  }
});

// ---------------------------------------------------------------------------
// 8. HUD Sync, Renderer Switching & Event Wiring
// ---------------------------------------------------------------------------

function syncSettingsHud(force = false) {
  const scene = app.getScene();
  if (!scene) return;
  const s = scene.getRendererSettings();
  if (!s) return;

  const digest = `${s.tier}|${s.ibl}|${s.shadows}|${s.bloom}|${s.agx}|${s.ssao}|${s.msaa}|${s.gi}|${s.supportedFeatures}|${s.exposureEv.toFixed(1)}|${Math.round(s.iblIntensity)}|${isSliderDragging}`;
  if (!force && digest === lastSettingsDigest) return;
  lastSettingsDigest = digest;

  el.tierButtons.forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.tier === s.tier);
  });

  el.featIbl.checked = s.ibl;
  el.featShadows.checked = s.shadows;
  el.featBloom.checked = s.bloom;
  el.featAgx.checked = s.agx;
  el.featSsao.checked = s.ssao;
  el.featMsaa.checked = s.msaa;
  el.featGi.checked = s.gi;

  const toggleSupport = [
    [el.featIbl, "wrap-ibl", RENDERER_FEATURE.IBL],
    [el.featShadows, "wrap-shadows", RENDERER_FEATURE.SHADOWS],
    [el.featBloom, "wrap-bloom", RENDERER_FEATURE.BLOOM],
    [el.featAgx, "wrap-agx", RENDERER_FEATURE.AGX],
    [el.featSsao, "wrap-ssao", RENDERER_FEATURE.SSAO],
    [el.featMsaa, "wrap-msaa", RENDERER_FEATURE.MSAA],
    [el.featGi, "wrap-gi", RENDERER_FEATURE.GI],
  ];
  for (const [checkbox, wrapId, bit] of toggleSupport) {
    const supported =
      s.supportedFeatures === 0 || (s.supportedFeatures & bit) !== 0;
    checkbox.disabled = !supported;
    const wrap = document.getElementById(wrapId);
    if (wrap) {
      wrap.classList.toggle("disabled", !supported);
    }
  }

  if (!isSliderDragging) {
    const expStr = s.exposureEv.toFixed(1);
    const iblStr = String(Math.round(s.iblIntensity));
    if (el.sliderExposure.value !== expStr) el.sliderExposure.value = expStr;
    setTextIfChanged(el.valExposure, expStr);
    if (el.sliderIbl.value !== iblStr) el.sliderIbl.value = iblStr;
    setTextIfChanged(el.valIbl, iblStr);
  }
}

function syncStatsHud() {
  const scene = app.getScene();
  if (!scene) return;
  const st = scene.getLiveStats();
  if (st) {
    setTextIfChanged(el.statFps, st.fps > 0 ? st.fps.toFixed(1) : "—");
    setTextIfChanged(el.statMs, st.frameMs > 0 ? `${st.frameMs.toFixed(1)} ms` : "—");
    setTextIfChanged(el.statVisuals, String(st.visualCount));
    setTextIfChanged(el.statMeshes, String(st.meshCount));
    setTextIfChanged(el.statLights, String(st.lightCount));
    if (st.width > 0 && st.height > 0) {
      setTextIfChanged(el.statRes, `${st.width}×${st.height}`);
    }
    checkLoadingCompletion(st);
  }
  const hdr = app.getSabHeader();
  if (hdr) {
    setTextIfChanged(
      el.statSab,
      `SAB tx:${hdr.simToRenNotifySeq} rx:${hdr.renToSimNotifySeq}`,
    );
  }
}

function setActiveMode(mode) {
  app.getScene()?.setInteractionMode(mode);
  el.modeButtons.forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.mode === mode);
  });
  if (el.driveHintPill) {
    el.driveHintPill.classList.toggle("hidden", mode !== "drive");
  }
}

el.modeButtons.forEach((btn) => {
  btn.addEventListener("click", () => setActiveMode(btn.dataset.mode));
});

if (el.btnDemoGoal) {
  el.btnDemoGoal.addEventListener("click", () => triggerDemoGoal());
}
if (el.btnDemoGoalBanner) {
  el.btnDemoGoalBanner.addEventListener("click", () => triggerDemoGoal());
}

function buildRendererSwitchUrl(nextRenderer) {
  const target = nextRenderer === "filament" ? "filament" : "bevy";
  const nextUrl = new URL(window.location.href);
  if (!nextUrl.pathname || nextUrl.pathname === "/") {
    nextUrl.pathname = "/demo/serverless_gazebo.html";
  }
  const rawSel = el.worldSelect.value || cfg.presetKey;
  const selectedWorld =
    rawSel in SERVERLESS_WORLD_PRESETS ? rawSel : cfg.presetKey;
  nextUrl.searchParams.set("renderer", target);
  const activeTier = el.tierButtons.find((b) => b.classList.contains("active"));
  if (activeTier && activeTier.dataset.tier) {
    nextUrl.searchParams.set("quality", activeTier.dataset.tier);
  }
  if (activeWorldKey.startsWith("__fuel__") && activeFuelUri) {
    nextUrl.searchParams.set("fuel", activeFuelUri);
    nextUrl.searchParams.delete("world");
    nextUrl.searchParams.delete("env");
    nextUrl.searchParams.delete("sdf");
    nextUrl.searchParams.delete("cam");
  } else {
    nextUrl.searchParams.delete("fuel");
    nextUrl.searchParams.set("world", selectedWorld);
    if (selectedWorld !== cfg.presetKey) {
      nextUrl.searchParams.delete("env");
      nextUrl.searchParams.delete("sdf");
      nextUrl.searchParams.delete("cam");
    }
  }
  return nextUrl.toString();
}

function switchRenderer(nextRenderer) {
  const target = nextRenderer === "filament" ? "filament" : "bevy";
  if (target === cfg.renderer || isSwitchingRenderer) return;
  isSwitchingRenderer = true;

  const nextUrl = buildRendererSwitchUrl(target);
  setConnPill("connecting", "SW");
  if (el.loadingOverlay && el.loadingStage) {
    el.loadingOverlay.classList.remove("hidden", "fade-out");
    el.loadingStage.textContent =
      target === "filament"
        ? "Switching to Filament WebGL2…"
        : "Switching to Bevy WebGPU…";
    if (el.loadingPct) el.loadingPct.textContent = "…";
    if (el.loadingBytes) el.loadingBytes.textContent = "Reinitializing WebGL/WebGPU context…";
  }

  try {
    app.terminateWorkerFast();
  } catch (err) {
    console.warn("Worker teardown warning during renderer switch:", err);
  }

  window.location.assign(nextUrl);
}

el.rendererButtons.forEach((btn) => {
  btn.addEventListener("click", () => switchRenderer(btn.dataset.renderer));
});

if (el.btnFallbackFilament) {
  el.btnFallbackFilament.addEventListener("click", () => switchRenderer("filament"));
}

el.worldSelect.addEventListener("change", () => {
  const key = el.worldSelect.value;
  if (key.startsWith("__uploaded__") || key.startsWith("__fuel__")) {
    void reloadCachedCustomWorld(key).catch(() => {});
    return;
  }
  activeCustomLoadToken++;
  activeFuelUri = "";
  updateWorldUi(key, true);
  resetLoadingOverlay(key, "world");
  renderPluginsCard([]);
  renderNavGoal(null);
  renderOdom(null);
  renderCmdVel(null);
  cachedSceneTree = [];
  cachedEntities = [];
  lastTreeDigest = "";
  renderEntityTree(true);
  markWorldLoadDispatched(10);
  void app.loadWorld(key);
});

el.tierButtons.forEach((btn) => {
  btn.addEventListener("click", () => {
    app.getScene()?.setQualityTier(btn.dataset.tier);
    el.tierButtons.forEach((b) => b.classList.toggle("active", b === btn));
    setTimeout(syncSettingsHud, 60);
  });
});

for (const [checkbox, bit] of [
  [el.featIbl, RENDERER_FEATURE.IBL],
  [el.featShadows, RENDERER_FEATURE.SHADOWS],
  [el.featBloom, RENDERER_FEATURE.BLOOM],
  [el.featAgx, RENDERER_FEATURE.AGX],
  [el.featSsao, RENDERER_FEATURE.SSAO],
  [el.featMsaa, RENDERER_FEATURE.MSAA],
  [el.featGi, RENDERER_FEATURE.GI],
]) {
  checkbox.addEventListener("change", () => {
    app.getScene()?.setFeatureEnabled(bit, checkbox.checked);
    setTimeout(syncSettingsHud, 60);
  });
}

el.sliderExposure.addEventListener("pointerdown", () => {
  isSliderDragging = true;
});
el.sliderExposure.addEventListener("input", () => {
  const v = parseFloat(el.sliderExposure.value);
  el.valExposure.textContent = v.toFixed(1);
  app.getScene()?.setExposureEv(v);
});

el.sliderIbl.addEventListener("pointerdown", () => {
  isSliderDragging = true;
});
el.sliderIbl.addEventListener("input", () => {
  const v = parseFloat(el.sliderIbl.value);
  el.valIbl.textContent = String(Math.round(v));
  app.getScene()?.setIblIntensity(v);
});

window.addEventListener("pointerup", () => {
  isSliderDragging = false;
});
window.addEventListener("pointercancel", () => {
  isSliderDragging = false;
});

el.btnResetDefaults.addEventListener("click", () => {
  app.getScene()?.resetDefaults();
  setTimeout(syncSettingsHud, 60);
});

el.btnPlay.addEventListener("click", () => app.play());
el.btnPause.addEventListener("click", () => app.pause());
el.btnStep.addEventListener("click", () => app.step(1));
el.btnResetWorld.addEventListener("click", () => app.resetWorld());
if (el.btnResetView) {
  el.btnResetView.addEventListener("click", () => app.getScene()?.resetCamera());
}
if (el.btnSnapshot) {
  el.btnSnapshot.addEventListener("click", () => app.getScene()?.saveScreenshot());
}
el.btnUnselect.addEventListener("click", () => {
  app.getScene()?.clearSelection();
  renderSelection(null, null);
});
el.btnFocusSel.addEventListener("click", () => {
  if (selectedEntityId !== null) app.getScene()?.focusEntity(selectedEntityId);
});

el.btnToggleTree.addEventListener("click", () => {
  const hidden = el.entityPanel.classList.toggle("hidden");
  el.btnToggleTree.classList.toggle("active", !hidden);
  document.body.classList.toggle("tree-collapsed", hidden);
});
el.btnToggleSensors.addEventListener("click", () => {
  if (!worldHasSensors) return;
  const next = !sensorsVisible;
  sensorsUserOverride = next;
  setSensorsVisible(next, { syncWorker: true });
  if (next) {
    repaintLatestSensorFrames();
  }
});
el.btnToggleHud.addEventListener("click", () => {
  const hidden = el.hudPanel.classList.toggle("hidden");
  el.btnToggleHud.classList.toggle("active", !hidden);
  document.body.classList.toggle("hud-collapsed", hidden);
});
if (el.btnExpandAll) {
  el.btnExpandAll.addEventListener("click", () => {
    for (const k of collectAllParentKeys(lastBuiltRoots)) {
      expandedTreeKeys.add(k);
    }
    renderEntityTree(true);
  });
}
if (el.btnCollapseAll) {
  el.btnCollapseAll.addEventListener("click", () => {
    expandedTreeKeys.clear();
    for (const r of lastBuiltRoots) {
      expandedTreeKeys.add(r.key);
    }
    renderEntityTree(true);
  });
}
el.entitySearch.addEventListener("input", () => {
  renderEntityTree(true);
});

// ---------------------------------------------------------------------------
// 9. Simultaneous Multi-Key WASD + Arrow Teleop Controller
// ---------------------------------------------------------------------------

const teleopKeys = new TeleopKeyState({
  maxLinear: 0.8,
  maxReverse: 0.6,
  maxAngular: 1.2,
});
let teleopKeepaliveTimer = null;

function publishTeleop(lin, ang) {
  app.sendCmdVel(lin, ang);
  el.teleopVel.textContent = `${lin.toFixed(1)} m/s, ${ang.toFixed(1)} r/s`;
}

function updateTeleopButtonLights(directions) {
  for (const btn of el.teleopButtons) {
    const dir = btn.dataset.dir;
    if (!dir || dir === "stop") continue;
    btn.classList.toggle("active", Boolean(directions && directions[dir]));
  }
}

function stopTeleopKeepalive() {
  if (teleopKeepaliveTimer !== null) {
    clearInterval(teleopKeepaliveTimer);
    teleopKeepaliveTimer = null;
  }
}

function syncTeleopKeepalive() {
  if (teleopKeys.isActive()) {
    if (teleopKeepaliveTimer === null) {
      teleopKeepaliveTimer = setInterval(() => {
        if (!teleopKeys.isActive() || el.teleopSection.classList.contains("hidden")) {
          stopTeleopKeepalive();
          return;
        }
        const cur = teleopKeys.compute();
        publishTeleop(cur.linearX, cur.angularZ);
      }, 120);
    }
  } else {
    stopTeleopKeepalive();
  }
}

function resetAllTeleopKeys() {
  const res = teleopKeys.clear();
  stopTeleopKeepalive();
  updateTeleopButtonLights(res.directions);
  if (res.hadHeld) {
    publishTeleop(0, 0);
  }
}

el.teleopButtons.forEach((btn) => {
  const lin = Number(btn.dataset.lin || 0);
  const ang = Number(btn.dataset.ang || 0);
  const dir = btn.dataset.dir;
  btn.addEventListener("pointerdown", () => {
    if (dir === "stop") {
      resetAllTeleopKeys();
      publishTeleop(0, 0);
      return;
    }
    btn.classList.add("active");
    publishTeleop(lin, ang);
  });
  if (dir !== "stop") {
    const release = () => {
      btn.classList.remove("active");
      const cur = teleopKeys.compute();
      publishTeleop(cur.linearX, cur.angularZ);
    };
    btn.addEventListener("pointerup", release);
    btn.addEventListener("pointerleave", release);
  }
});

function isTypingInField() {
  const a = document.activeElement;
  if (!a) return false;
  const tag = a.tagName;
  return (
    tag === "INPUT" ||
    tag === "TEXTAREA" ||
    tag === "SELECT" ||
    Boolean(a.isContentEditable)
  );
}

window.addEventListener("keydown", (ev) => {
  if (ev.key === "Escape") {
    if (el.statusOverlay && !el.statusOverlay.classList.contains("hidden")) {
      hideOverlay();
      return;
    }
    if (el.fuelModal && !el.fuelModal.classList.contains("hidden")) {
      setFuelModalOpen(false);
      return;
    }
    if (el.aboutModal && !el.aboutModal.classList.contains("hidden")) {
      setAboutOpen(false);
      return;
    }
  }
  if (isTypingInField()) return;
  if (ev.metaKey || ev.ctrlKey || ev.altKey) return;

  // Global viewport transform tool shortcuts (T = Translate, R = Rotate)
  if (ev.key === "t" || ev.key === "T") {
    ev.preventDefault();
    setActiveMode("translate");
    return;
  }
  if (ev.key === "r" || ev.key === "R") {
    ev.preventDefault();
    setActiveMode("rotate");
    return;
  }

  if (el.teleopSection.classList.contains("hidden")) return;

  if (ev.key === " ") {
    ev.preventDefault();
    resetAllTeleopKeys();
    publishTeleop(0, 0);
    return;
  }

  const res = teleopKeys.keyDown(ev.key);
  if (!res) return;
  ev.preventDefault();
  updateTeleopButtonLights(res.directions);
  if (res.changed) {
    publishTeleop(res.linearX, res.angularZ);
  }
  syncTeleopKeepalive();
});

window.addEventListener("keyup", (ev) => {
  if (el.teleopSection.classList.contains("hidden")) return;
  const res = teleopKeys.keyUp(ev.key);
  if (!res) return;
  updateTeleopButtonLights(res.directions);
  publishTeleop(res.linearX, res.angularZ);
  syncTeleopKeepalive();
});

window.addEventListener("blur", () => {
  resetAllTeleopKeys();
});

document.addEventListener("visibilitychange", () => {
  if (document.hidden) {
    resetAllTeleopKeys();
  }
});

// ---------------------------------------------------------------------------
// 10. Boot Sequence (with WebGPU preflight + one-click Filament fallback)
// ---------------------------------------------------------------------------

async function checkWebGpuAvailable() {
  if (typeof navigator === "undefined" || !navigator.gpu) {
    return {
      ok: false,
      reason:
        "This browser does not expose WebGPU (navigator.gpu is unavailable). Use Chrome/Edge with WebGPU enabled, or switch to Filament WebGL2.",
    };
  }
  try {
    const adapter = await navigator.gpu.requestAdapter();
    if (!adapter) {
      return {
        ok: false,
        reason:
          "WebGPU could not acquire a GPU adapter on this device. Switch to Filament WebGL2 for full hardware-accelerated rendering.",
      };
    }
    return { ok: true };
  } catch (err) {
    return {
      ok: false,
      reason: `WebGPU adapter check failed: ${err && err.message ? err.message : String(err)}`,
    };
  }
}

async function boot() {
  if (!window.crossOriginIsolated || typeof SharedArrayBuffer === "undefined") {
    showOverlay(
      "Cross-Origin Isolation Required",
      "SharedArrayBuffer requires COOP (same-origin) and COEP (require-corp). Serve with: npm run serve:serverless",
      true,
      false,
    );
    return;
  }

  if (!isFilament) {
    const gpuCheck = await checkWebGpuAvailable();
    if (!gpuCheck.ok) {
      setConnPill("error", "NO GPU");
      showOverlay("WebGPU Unavailable", gpuCheck.reason, true, true);
      return;
    }
  }

  try {
    resetLoadingOverlay(cfg.presetKey, "boot");
    await app.boot();
    syncSettingsHud(true);
    syncStatsHud();
  } catch (err) {
    console.error("ServerlessGazebo boot failed:", err);
    showOverlay(
      isFilament ? "Filament WebGL2 Boot Failed" : "Bevy WebGPU Boot Failed",
      err && err.message ? err.message : String(err),
      true,
      !isFilament,
    );
    return;
  }

  setInterval(() => {
    if (!app.isBooted() || document.hidden) return;
    syncStatsHud();
    syncSettingsHud();
    if (selectedEntityId !== null) {
      app.getScene()?.syncTransformGizmo();
      syncPoseInspector(false);
    }
  }, 250);

  setInterval(() => {
    if (document.hidden) return;
    const scene = app.getScene();
    if (!scene || !scene.isMounted()) return;
    cachedEntities = scene.getSceneEntities();
    renderEntityTree();
  }, 1000);

  if (cfg.fuelUri) {
    if (el.inputFuelUri) el.inputFuelUri.value = cfg.fuelUri;
    // Surface Fuel fetch/parse errors via Fuel toast without blaming WebGPU/WebGL2 boot.
    void handleFuelUriLoad(cfg.fuelUri).catch(() => {});
  }
}

window.__gzServerlessDemo = {
  renderer: cfg.renderer,
  config: cfg,
  app,
  switchRenderer,
  buildRendererSwitchUrl,
  uploadZipBuffer: handleZipBufferUpload,
  uploadZipFile: handleZipFileUpload,
  loadFuelUri: handleFuelUriLoad,
  openFuelModal: () => setFuelModalOpen(true),
  getLastUploadResult: () => lastUploadResult,
  getLastFuelResult: () => lastFuelResult,
  getCachedCustomWorlds: () => Array.from(cachedCustomWorlds.keys()),
  isSensorsVisible: () => sensorsVisible,
  isSensorsEnabled: () => app.isSensorsEnabled(),
  setSensorsVisible: (v) => {
    sensorsUserOverride = Boolean(v);
    setSensorsVisible(Boolean(v), { syncWorker: true });
    if (v) repaintLatestSensorFrames();
  },
  getScene: () => app.getScene(),
  getTransport: () => app.getTransport(),
  loadWorld: (w) => {
    if (cachedCustomWorlds.has(w)) {
      return reloadCachedCustomWorld(w);
    }
    if (w in SERVERLESS_WORLD_PRESETS) {
      activeCustomLoadToken++;
      activeFuelUri = "";
      el.worldSelect.value = w;
      updateWorldUi(w, true);
      resetLoadingOverlay(w, "world");
      cachedSceneTree = [];
      cachedEntities = [];
      lastTreeDigest = "";
      renderEntityTree(true);
      markWorldLoadDispatched(10);
    }
    return app.loadWorld(w);
  },
  setMode: setActiveMode,
  getStats: () => app.getScene()?.getLiveStats() ?? null,
  getSensorStats: () => app.getSensorStats(),
  getWorldStats: () => app.getLatestStats(),
  getSettings: () => app.getScene()?.getRendererSettings() ?? null,
  getEntities: () => app.getScene()?.getSceneEntities() ?? [],
  getSceneTree: () => lastBuiltRoots,
  getLoadingProgress: () => computeLoadingSnapshot(app.getScene()?.getLiveStats() ?? null),
  getSabHeader: () => app.getSabHeader(),
  getSensorCounts: () => ({ ...sensorCounts }),
  getSelectedSensorTopics: () => ({
    rgb: sensorMux.getSelectedTopic("rgb"),
    depth: sensorMux.getSelectedTopic("depth"),
    lidar: sensorMux.getSelectedTopic("lidar"),
  }),
  getSensorTopics: () => ({
    rgb: sensorMux.getTopics("rgb"),
    depth: sensorMux.getTopics("depth"),
    lidar: sensorMux.getTopics("lidar"),
  }),
  selectSensorTopic,
  getLatestRgb: () => sensorMux.getSelectedFrame("rgb") ?? app.getLatestRgbFrame(),
  getLatestDepth: () => sensorMux.getSelectedFrame("depth") ?? app.getLatestDepthFrame(),
  getLatestLidar: () => sensorMux.getSelectedFrame("lidar") ?? app.getLatestLidarFrame(),
  sendCmdVel: (lin, ang) => publishTeleop(lin, ang),
  getHeldTeleopKeys: () => teleopKeys.getHeldKeys(),
  sendDriveGoal: (x, y, z = 0, yaw) => app.sendDriveGoal(x, y, z, yaw),
  triggerDemoGoal,
  getLoadedPlugins: () => app.getLoadedPlugins(),
  getLatestOdom: () => app.getLatestOdom(),
  getLatestCmdVel: () => app.getLatestCmdVel(),
  getActiveGoal: () => app.getActiveGoal(),
  getTopicCounts: () => app.getTopicCounts(),
  getNavTopics: () => app.getNavTopics(),
  getWarnings: () => app.getLatestWarnings(),
  getEntityPose: (id) => app.getScene()?.getEntityPose(id) ?? null,
  setEntityPose: (id, name, pos, quat) => app.setEntityPose(id, name, pos, quat),
  getConsoleLogs: (filter = "all") => consoleStore.getEntries(filter),
  getConsoleUnreadCount: () => consoleStore.getUnreadBadgeCount(),
  toggleConsole: (open) =>
    setConsoleOpen(open === undefined ? !consoleStore.isDrawerOpen() : Boolean(open)),
  clearConsole: () => consoleStore.clear(),
  clearAllErrors,
  dismissOverlay: hideOverlay,
};

void boot();
