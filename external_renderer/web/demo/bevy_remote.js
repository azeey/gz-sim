import {
  BevyWasmScene,
  parseCameraPoseParam,
  RENDERER_FEATURE,
} from "../dist/gzweb-remote.module.js";

function parseFiniteFloat(raw) {
  if (raw === null || raw === undefined || raw.trim() === "") {
    return null;
  }
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
}

function parseQueryConfig() {
  const params = new URLSearchParams(window.location.search);
  const wsProto = window.location.protocol === "https:" ? "wss:" : "ws:";
  const session = params.get("session") || "default";
  const defaultWs = `${wsProto}//${window.location.host}/ws/render/v2/${encodeURIComponent(session)}`;
  const rawQuality = (params.get("quality") || "medium").toLowerCase();
  const quality = ["low", "medium", "high", "ultra"].includes(rawQuality)
    ? rawQuality
    : "medium";

  return {
    session,
    wsUrl: params.get("ws") || defaultWs,
    assetBaseUrl: params.get("assets") || window.location.origin,
    envMapUrl: params.get("env") || "",
    wasmPkgUrl: params.get("pkg") || "/pkg",
    worldName: params.get("world") || "",
    quality,
    camPose: parseCameraPoseParam(params.get("cam")),
    iblIntensity: parseFiniteFloat(params.get("ibl")),
    exposureEv: parseFiniteFloat(params.get("ev")),
  };
}

const el = {
  statusOverlay: document.getElementById("status-overlay"),
  statusCard: document.querySelector(".status-card"),
  statusSpinner: document.getElementById("status-spinner"),
  statusTitle: document.getElementById("status-title"),
  statusDetail: document.getElementById("status-detail"),
  worldName: document.getElementById("world-name"),
  connPill: document.getElementById("conn-pill"),
  connText: document.getElementById("conn-text"),
  entityPanel: document.getElementById("entity-panel"),
  hudPanel: document.getElementById("hud-panel"),
  btnToggleTree: document.getElementById("btn-toggle-tree"),
  btnToggleHud: document.getElementById("btn-toggle-hud"),
  entityCount: document.getElementById("entity-count"),
  entitySearch: document.getElementById("entity-search"),
  entityList: document.getElementById("entity-list"),
  selectionInfo: document.getElementById("selection-info"),
  btnFocusSel: document.getElementById("btn-focus-sel"),
  btnUnselect: document.getElementById("btn-unselect"),
  dragReadout: document.getElementById("drag-readout"),
  dragForceVal: document.getElementById("drag-force-val"),
  tierButtons: Array.from(document.querySelectorAll(".tier-btn")),
  modeButtons: Array.from(document.querySelectorAll(".seg-btn")),
  featIbl: document.getElementById("feat-ibl"),
  featShadows: document.getElementById("feat-shadows"),
  featBloom: document.getElementById("feat-bloom"),
  featAgx: document.getElementById("feat-agx"),
  featSsao: document.getElementById("feat-ssao"),
  featMsaa: document.getElementById("feat-msaa"),
  featGi: document.getElementById("feat-gi"),
  wrapGi: document.getElementById("wrap-gi"),
  sliderExposure: document.getElementById("slider-exposure"),
  valExposure: document.getElementById("val-exposure"),
  sliderIbl: document.getElementById("slider-ibl"),
  valIbl: document.getElementById("val-ibl"),
  btnResetDefaults: document.getElementById("btn-reset-defaults"),
  btnPlay: document.getElementById("btn-play"),
  btnPause: document.getElementById("btn-pause"),
  btnStep: document.getElementById("btn-step"),
  btnResetCam: document.getElementById("btn-reset-cam"),
  btnClearSel: document.getElementById("btn-clear-sel"),
  btnScreenshot: document.getElementById("btn-screenshot"),
  statFps: document.getElementById("stat-fps"),
  statMs: document.getElementById("stat-ms"),
  statVisuals: document.getElementById("stat-visuals"),
  statMeshes: document.getElementById("stat-meshes"),
  statLights: document.getElementById("stat-lights"),
  statDeltas: document.getElementById("stat-deltas"),
  statBackend: document.getElementById("stat-backend"),
  statRes: document.getElementById("stat-res"),
};

const cfg = parseQueryConfig();
if (cfg.worldName) {
  el.worldName.textContent = cfg.worldName;
}
el.tierButtons.forEach((btn) => {
  btn.classList.toggle("active", btn.dataset.tier === cfg.quality);
});

let cachedEntities = [];
let lastEntityDigest = "";
let selectedEntityId = null;
let isSliderDragging = false;

function setConnPill(state, label) {
  el.connPill.classList.remove("connected", "error");
  if (state === "connected") {
    el.connPill.classList.add("connected");
  } else if (state === "error") {
    el.connPill.classList.add("error");
  }
  el.connText.textContent = label;
}

function showOverlay(title, detail, isError = false) {
  el.statusOverlay.classList.remove("hidden");
  el.statusTitle.textContent = title;
  el.statusDetail.textContent = detail;
  el.statusCard.classList.toggle("error", isError);
  el.statusSpinner.classList.toggle("hidden", isError);
}

function hideOverlay() {
  el.statusOverlay.classList.add("hidden");
}

function formatVec3(v) {
  if (!Array.isArray(v) || v.length < 3) return "—";
  return `${v[0].toFixed(2)}, ${v[1].toFixed(2)}, ${v[2].toFixed(2)}`;
}

function renderSelection(pick) {
  selectedEntityId = pick && pick.hit ? pick.entityId || pick.visualId : null;
  el.btnFocusSel.disabled = selectedEntityId === null;
  el.btnUnselect.disabled = selectedEntityId === null;

  if (!pick || !pick.hit) {
    el.selectionInfo.innerHTML =
      '<div class="empty-hint" style="grid-column:1/-1">Click an object in the viewport</div>';
  } else {
    el.selectionInfo.innerHTML = `
      <span class="kv-key">Name</span>
      <span class="kv-val" title="${escapeHtml(pick.name)}">${escapeHtml(pick.name || "(unnamed)")}</span>
      <span class="kv-key">Entity ID</span>
      <span class="kv-val mono">${pick.entityId}</span>
      <span class="kv-key">Visual ID</span>
      <span class="kv-val mono">${pick.visualId}</span>
      <span class="kv-key">Hit Pos</span>
      <span class="kv-val mono">${formatVec3(pick.hitPos)}</span>
      <span class="kv-key">Distance</span>
      <span class="kv-val mono">${pick.distance > 0 ? pick.distance.toFixed(2) + " m" : "—"}</span>
    `;
  }
  highlightSelectedRow();
}

function escapeHtml(str) {
  return String(str)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function highlightSelectedRow() {
  const rows = el.entityList.querySelectorAll(".entity-row");
  rows.forEach((row) => {
    const id = Number(row.dataset.entityId);
    row.classList.toggle("selected", selectedEntityId !== null && id === selectedEntityId);
  });
}

function renderEntityTree(entities, force = false) {
  const filter = (el.entitySearch.value || "").trim().toLowerCase();
  const visible = entities.filter((e) => {
    if (!e.name && !e.entityId) return false;
    if (!filter) return true;
    return (
      e.name.toLowerCase().includes(filter) ||
      String(e.entityId).includes(filter)
    );
  });

  // Deduplicate visuals/nodes with same entityId, preferring named visuals
  const byId = new Map();
  for (const item of visible) {
    const key = item.entityId || item.visualId || item.nodeId;
    const prev = byId.get(key);
    if (!prev || (!prev.isVisual && item.isVisual)) {
      byId.set(key, item);
    }
  }
  const deduped = Array.from(byId.values()).sort((a, b) =>
    a.name.localeCompare(b.name),
  );

  el.entityCount.textContent = String(deduped.length);
  const digest = deduped.map((e) => `${e.entityId}:${e.name}`).join("|");
  if (!force && digest === lastEntityDigest) {
    return;
  }
  lastEntityDigest = digest;

  if (deduped.length === 0) {
    el.entityList.innerHTML =
      '<div class="empty-hint">No matching entities yet</div>';
    return;
  }

  const frag = document.createDocumentFragment();
  for (const item of deduped) {
    const id = item.entityId || item.visualId;
    const row = document.createElement("div");
    row.className = "entity-row";
    if (selectedEntityId !== null && id === selectedEntityId) {
      row.classList.add("selected");
    }
    row.dataset.entityId = String(id);
    row.title = `${item.name} (entity=${item.entityId}, visual=${item.visualId})\nClick to select, double-click to focus`;
    row.innerHTML = `
      <span class="entity-name">${escapeHtml(item.name || `entity_${id}`)}</span>
      <span class="entity-id mono">#${id}</span>
    `;
    row.addEventListener("click", () => {
      scene.setSelectedEntity(id);
      renderSelection({
        hit: true,
        entityId: item.entityId,
        visualId: item.visualId,
        name: item.name,
        hitPos: [item.worldPose[0], item.worldPose[1], item.worldPose[2]],
        hitNormal: [0, 0, 1],
        distance: 0,
      });
    });
    row.addEventListener("dblclick", () => {
      scene.focusEntity(id);
    });
    frag.appendChild(row);
  }
  el.entityList.innerHTML = "";
  el.entityList.appendChild(frag);
}

function syncSettingsHud() {
  const s = scene.getRendererSettings();
  if (!s) return;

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
      if (!supported) {
        wrap.title = "Feature not supported on this backend";
      } else {
        wrap.removeAttribute("title");
      }
    }
  }

  if (!isSliderDragging) {
    el.sliderExposure.value = s.exposureEv.toFixed(1);
    el.valExposure.textContent = s.exposureEv.toFixed(1);
    el.sliderIbl.value = String(Math.round(s.iblIntensity));
    el.valIbl.textContent = String(Math.round(s.iblIntensity));
  }
}

function syncStatsHud() {
  const st = scene.getLiveStats();
  if (!st) return;

  el.statFps.textContent = st.fps > 0 ? st.fps.toFixed(1) : "—";
  el.statMs.textContent = st.frameMs > 0 ? `${st.frameMs.toFixed(1)} ms` : "—";
  el.statVisuals.textContent = String(st.visualCount);
  el.statMeshes.textContent = String(st.meshCount);
  el.statLights.textContent = String(st.lightCount);
  el.statDeltas.textContent = String(st.deltasReceived);
  el.statBackend.textContent = st.backend || "Bevy 0.20 WebGPU";
  if (st.width > 0 && st.height > 0) {
    el.statRes.textContent = `${st.width}×${st.height}`;
  }

  if (st.wsConnected) {
    setConnPill("connected", "ws live");
  } else if (scene.isMounted()) {
    setConnPill("connecting", "ws waiting");
  }
}

// Create the BevyWasmScene instance
const scene = new BevyWasmScene({
  elementId: "gz-scene",
  remoteRenderUrl: cfg.wsUrl,
  assetBaseUrl: cfg.assetBaseUrl,
  envMapUrl: cfg.envMapUrl,
  wasmPkgUrl: cfg.wasmPkgUrl,
  quality: cfg.quality,
  worldName: cfg.worldName,
  onSelect: (pick) => renderSelection(pick),
  onStatusChange: (status) => {
    if (status === "ready") {
      hideOverlay();
      setConnPill("connected", "ready");
    } else if (status === "error") {
      setConnPill("error", "error");
    } else {
      setConnPill("connecting", status);
    }
  },
  onError: (err) => {
    const gpuMissing = !("gpu" in navigator);
    const hint = gpuMissing
      ? "WebGPU (navigator.gpu) is not available in this browser. Launch Chrome with WebGPU enabled."
      : err.message;
    showOverlay("Bevy WebGPU Renderer Error", hint, true);
  },
  onDragUpdate: (state) => {
    if (!state.active || !state.force) {
      el.dragReadout.classList.add("hidden");
      return;
    }
    const mag = Math.hypot(state.force[0], state.force[1], state.force[2]);
    el.dragForceVal.textContent = `${mag.toFixed(1)} N [${formatVec3(state.force)}]`;
    el.dragReadout.classList.remove("hidden");
  },
});

// Wire Tool Mode buttons
function setActiveMode(mode) {
  scene.setInteractionMode(mode);
  el.modeButtons.forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.mode === mode);
  });
}

el.modeButtons.forEach((btn) => {
  btn.addEventListener("click", () => setActiveMode(btn.dataset.mode));
});

// Wire Quality Tier buttons
el.tierButtons.forEach((btn) => {
  btn.addEventListener("click", () => {
    const tier = btn.dataset.tier;
    scene.setQualityTier(tier);
    el.tierButtons.forEach((b) => b.classList.toggle("active", b === btn));
    setTimeout(syncSettingsHud, 60);
  });
});

// Wire Feature toggles
const featureBindings = [
  [el.featIbl, RENDERER_FEATURE.IBL],
  [el.featShadows, RENDERER_FEATURE.SHADOWS],
  [el.featBloom, RENDERER_FEATURE.BLOOM],
  [el.featAgx, RENDERER_FEATURE.AGX],
  [el.featSsao, RENDERER_FEATURE.SSAO],
  [el.featMsaa, RENDERER_FEATURE.MSAA],
  [el.featGi, RENDERER_FEATURE.GI],
];

for (const [checkbox, bit] of featureBindings) {
  checkbox.addEventListener("change", () => {
    scene.setFeatureEnabled(bit, checkbox.checked);
    setTimeout(syncSettingsHud, 60);
  });
}

// Wire Exposure & IBL Intensity sliders
el.sliderExposure.addEventListener("pointerdown", () => {
  isSliderDragging = true;
});
el.sliderExposure.addEventListener("input", () => {
  const v = parseFloat(el.sliderExposure.value);
  el.valExposure.textContent = v.toFixed(1);
  scene.setExposureEv(v);
});

el.sliderIbl.addEventListener("pointerdown", () => {
  isSliderDragging = true;
});
el.sliderIbl.addEventListener("input", () => {
  const v = parseFloat(el.sliderIbl.value);
  el.valIbl.textContent = String(Math.round(v));
  scene.setIblIntensity(v);
});

window.addEventListener("pointerup", () => {
  isSliderDragging = false;
});
window.addEventListener("pointercancel", () => {
  isSliderDragging = false;
});

el.btnResetDefaults.addEventListener("click", () => {
  scene.resetDefaults();
  setTimeout(syncSettingsHud, 60);
});

// Simulation & Camera buttons
el.btnPlay.addEventListener("click", () => {
  void scene.sendWorldControl({ pause: false });
});
el.btnPause.addEventListener("click", () => {
  void scene.sendWorldControl({ pause: true });
});
el.btnStep.addEventListener("click", () => {
  void scene.sendWorldControl({ step: true });
});
el.btnResetCam.addEventListener("click", () => scene.resetCamera());
el.btnClearSel.addEventListener("click", () => scene.clearSelection());
el.btnUnselect.addEventListener("click", () => scene.clearSelection());
el.btnFocusSel.addEventListener("click", () => {
  if (selectedEntityId !== null) {
    scene.focusEntity(selectedEntityId);
  }
});
el.btnScreenshot.addEventListener("click", () => scene.saveScreenshot());

// Panel collapse toggles
el.btnToggleTree.addEventListener("click", () => {
  const hidden = el.entityPanel.classList.toggle("hidden");
  el.btnToggleTree.classList.toggle("active", !hidden);
});
el.btnToggleHud.addEventListener("click", () => {
  const hidden = el.hudPanel.classList.toggle("hidden");
  el.btnToggleHud.classList.toggle("active", !hidden);
});

el.entitySearch.addEventListener("input", () => {
  renderEntityTree(cachedEntities, true);
});

// Boot sequence
async function boot() {
  if (!("gpu" in navigator)) {
    showOverlay(
      "WebGPU Not Detected",
      "navigator.gpu is unavailable in this browser. Continuing initialization in case fallback is enabled…",
      false,
    );
  } else {
    showOverlay(
      "Initializing Bevy 0.20 WebGPU Wasm…",
      `Loading ${cfg.wasmPkgUrl}/gz_bevy_renderer.js → ${cfg.wsUrl}`,
      false,
    );
  }

  // Fetch bridge metadata in parallel (non-blocking)
  void scene.fetchBridgeInfo().then((info) => {
    if (info && info.world) {
      el.worldName.textContent = info.world;
    }
  });

  try {
    await scene.mount();
    if (cfg.camPose) {
      const [px, py, pz, qx, qy, qz, qw] = cfg.camPose;
      scene.setCameraPose(px, py, pz, qx, qy, qz, qw);
    }
    if (cfg.iblIntensity !== null) {
      scene.setIblIntensity(cfg.iblIntensity);
      el.sliderIbl.value = String(Math.round(cfg.iblIntensity));
      el.valIbl.textContent = String(Math.round(cfg.iblIntensity));
    }
    if (cfg.exposureEv !== null) {
      scene.setExposureEv(cfg.exposureEv);
      el.sliderExposure.value = cfg.exposureEv.toFixed(1);
      el.valExposure.textContent = cfg.exposureEv.toFixed(1);
    }
    syncSettingsHud();
    syncStatsHud();
  } catch (err) {
    console.error("Failed to mount BevyWasmScene:", err);
  }

  // Poll telemetry at 4 Hz and entity tree at 1 Hz
  setInterval(() => {
    if (!scene.isMounted()) return;
    syncStatsHud();
    syncSettingsHud();
  }, 250);

  setInterval(() => {
    if (!scene.isMounted()) return;
    cachedEntities = scene.getSceneEntities();
    renderEntityTree(cachedEntities);
  }, 1000);
}

// Expose handle for verification & DevTools inspection
window.__gzBevyDemo = {
  config: cfg,
  scene,
  setMode: setActiveMode,
  getStats: () => scene.getLiveStats(),
  getSettings: () => scene.getRendererSettings(),
  getEntities: () => scene.getSceneEntities(),
};

void boot();
