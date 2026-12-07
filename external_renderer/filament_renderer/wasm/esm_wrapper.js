
// ============================================================================
// Gazebo Serverless Filament WebGL2 Wasm ES Module Wrapper
// Matches BevyWasmExports + Filament extensions 1:1 (default() + named exports)
// ============================================================================

let _filamentMod = null;
let _filamentInitPromise = null;

function _ensureMod() {
  if (!_filamentMod) {
    throw new Error(
      'gz_filament_renderer Wasm module is not initialized; await default() first.'
    );
  }
  return _filamentMod;
}

function _withCString(mod, str, fn) {
  const s = str == null ? '' : String(str);
  const len = mod.lengthBytesUTF8(s) + 1;
  const ptr = mod._malloc(len);
  mod.stringToUTF8(s, ptr, len);
  try {
    return fn(ptr);
  } finally {
    mod._free(ptr);
  }
}

function _takeCString(mod, ptr) {
  if (!ptr) return '';
  try {
    return mod.UTF8ToString(ptr);
  } finally {
    mod._free(ptr);
  }
}

function _installSabControl(sab) {
  if (!sab || typeof sab.byteLength !== 'number' || sab.byteLength < 1024) {
    throw new Error('Invalid sab_control SharedArrayBuffer');
  }
  const byteLen = sab.byteLength >>> 0;
  const alignedTotal = (byteLen & ~3) >>> 0;
  const half = ((alignedTotal >>> 1) & ~3) >>> 0;
  const defS2rOff = 512;
  const defS2rCap = (half - 512) >>> 0;
  const defR2sOff = half;
  const defR2sCap = (alignedTotal - half) >>> 0;

  const i32 = new Int32Array(sab);
  const u8 = new Uint8Array(sab);
  const magic = Atomics.load(i32, 0) >>> 0;

  let s2rOff = defS2rOff;
  let s2rCap = defS2rCap;
  let r2sOff = defR2sOff;
  let r2sCap = defR2sCap;

  const initHeader = () => {
    Atomics.store(i32, 1, 1);
    Atomics.store(i32, 2, defS2rOff | 0);
    Atomics.store(i32, 3, defS2rCap | 0);
    Atomics.store(i32, 4, defR2sOff | 0);
    Atomics.store(i32, 5, defR2sCap | 0);
    Atomics.store(i32, 6, 0);
    Atomics.store(i32, 7, 0);
    Atomics.store(i32, 16, 0);
    Atomics.store(i32, 32, 0);
    Atomics.store(i32, 33, 0);
    Atomics.store(i32, 48, 0);
    Atomics.store(i32, 64, 0);
    Atomics.store(i32, 65, 0);
    Atomics.store(i32, 0, 0x475A5342 | 0);
  };

  if (magic === 0x475A5342) {
    const so = Atomics.load(i32, 2) >>> 0;
    const sc = Atomics.load(i32, 3) >>> 0;
    const ro = Atomics.load(i32, 4) >>> 0;
    const rc = Atomics.load(i32, 5) >>> 0;
    if (so >= 512 && sc >= 64 && ro >= 512 && rc >= 64 &&
        so + sc <= byteLen && ro + rc <= byteLen) {
      s2rOff = so; s2rCap = sc; r2sOff = ro; r2sCap = rc;
    } else {
      initHeader();
    }
  } else {
    initHeader();
  }

  if (!globalThis.__gzFilamentSab) globalThis.__gzFilamentSab = {};
  globalThis.__gzFilamentSab.ctrl = { sab, i32, u8, s2rOff, s2rCap, r2sOff, r2sCap };
}

function _installSabSensorPool(sab) {
  if (!sab || typeof sab.byteLength !== 'number' || sab.byteLength < 512) {
    return;
  }
  if (!globalThis.__gzFilamentSab) globalThis.__gzFilamentSab = {};
  globalThis.__gzFilamentSab.pool = {
    sab,
    i32: new Int32Array(sab),
    u8: new Uint8Array(sab),
  };
}

export function start_filament_v2_sab(
  canvas_selector,
  sab_control,
  sab_sensor_pool,
  asset_base_url,
  env_map_url,
  quality
) {
  const mod = _ensureMod();
  _installSabControl(sab_control);
  _installSabSensorPool(sab_sensor_pool);

  const ok = _withCString(mod, canvas_selector || '#canvas', (pCanvas) =>
    _withCString(mod, asset_base_url || '', (pAsset) =>
      _withCString(mod, env_map_url || '', (pEnv) =>
        _withCString(mod, quality || 'medium', (pQual) =>
          mod._gz_filament_start_sab(pCanvas, pAsset, pEnv, pQual)
        )
      )
    )
  );
  if (!ok) {
    throw new Error('Failed to start Filament WebGL2 SAB renderer');
  }
}

export function set_env_map(url) {
  const mod = _ensureMod();
  _withCString(mod, url || '', (p) => mod._gz_filament_set_env_map(p));
}

export function set_quality_tier(tier) {
  const mod = _ensureMod();
  _withCString(mod, tier || 'medium', (p) => mod._gz_filament_set_quality_tier(p));
}

export function set_feature(mask, values) {
  _ensureMod()._gz_filament_set_feature(mask >>> 0, values >>> 0);
}

export function set_exposure_ev(ev) {
  _ensureMod()._gz_filament_set_exposure_ev(Number(ev));
}

export function set_ibl_intensity(lux) {
  _ensureMod()._gz_filament_set_ibl_intensity(Number(lux));
}

export function reset_defaults() {
  _ensureMod()._gz_filament_reset_defaults();
}

export function set_camera_pose(px, py, pz, qx, qy, qz, qw) {
  _ensureMod()._gz_filament_set_camera_pose(
    Number(px), Number(py), Number(pz),
    Number(qx), Number(qy), Number(qz), Number(qw)
  );
}

export function orbit_pan_zoom(mode, dx, dy) {
  _ensureMod()._gz_filament_orbit_pan_zoom(mode >>> 0, Number(dx), Number(dy));
}

export function reset_camera() {
  _ensureMod()._gz_filament_reset_camera();
}

export function set_viewport_size(width, height) {
  _ensureMod()._gz_filament_set_viewport_size(width >>> 0, height >>> 0);
}

export function set_selected_entity(entity_id) {
  _ensureMod()._gz_filament_set_selected_entity(Number(entity_id) || 0);
}

export function clear_selection() {
  _ensureMod()._gz_filament_clear_selection();
}

export function set_force_arrow(visible, sx, sy, sz, ex, ey, ez) {
  _ensureMod()._gz_filament_set_force_arrow(
    visible ? 1 : 0,
    Number(sx), Number(sy), Number(sz),
    Number(ex), Number(ey), Number(ez)
  );
}

export function set_transform_gizmo(
  mode, visible,
  px, py, pz,
  qx, qy, qz, qw,
  scale, active_axis
) {
  _ensureMod()._gz_filament_set_transform_gizmo(
    mode >>> 0,
    visible ? 1 : 0,
    Number(px), Number(py), Number(pz),
    Number(qx), Number(qy), Number(qz), Number(qw),
    Number(scale),
    active_axis >>> 0
  );
}

export function get_entity_pose_json(entity_id) {
  const mod = _ensureMod();
  return _takeCString(
    mod,
    mod._gz_filament_get_entity_pose_json(Number(entity_id) || 0)
  );
}

export function ray_pick(u, v) {
  const mod = _ensureMod();
  return _takeCString(mod, mod._gz_filament_ray_pick(Number(u), Number(v)));
}

export function unproject_drag_point(u, v, ax, ay, az) {
  const mod = _ensureMod();
  return _takeCString(
    mod,
    mod._gz_filament_unproject_drag_point(
      Number(u), Number(v), Number(ax), Number(ay), Number(az)
    )
  );
}

export function get_renderer_settings_json() {
  const mod = _ensureMod();
  return _takeCString(mod, mod._gz_filament_get_renderer_settings_json());
}

export function get_live_stats_json() {
  const mod = _ensureMod();
  return _takeCString(mod, mod._gz_filament_get_live_stats_json());
}

export function get_sensor_stats_json() {
  const mod = _ensureMod();
  return _takeCString(mod, mod._gz_filament_get_sensor_stats_json());
}

export function get_scene_entities_json() {
  const mod = _ensureMod();
  return _takeCString(mod, mod._gz_filament_get_scene_entities_json());
}

export function get_camera_pose_json() {
  const mod = _ensureMod();
  return _takeCString(mod, mod._gz_filament_get_camera_pose_json());
}

const _namedApi = {
  start_filament_v2_sab,
  set_env_map,
  set_quality_tier,
  set_feature,
  set_exposure_ev,
  set_ibl_intensity,
  reset_defaults,
  set_camera_pose,
  orbit_pan_zoom,
  reset_camera,
  set_viewport_size,
  set_selected_entity,
  clear_selection,
  set_force_arrow,
  set_transform_gizmo,
  get_entity_pose_json,
  ray_pick,
  unproject_drag_point,
  get_renderer_settings_json,
  get_live_stats_json,
  get_sensor_stats_json,
  get_scene_entities_json,
  get_camera_pose_json,
};

export default async function initFilamentWasm(moduleOpts = {}) {
  if (_filamentMod) {
    return Object.assign(_filamentMod, _namedApi);
  }
  if (!_filamentInitPromise) {
    const opts = Object.assign(
      {
        locateFile: (path) => new URL(path, import.meta.url).href,
      },
      moduleOpts && typeof moduleOpts === 'object' ? moduleOpts : {}
    );
    _filamentInitPromise = createFilamentCore(opts).then((mod) => {
      _filamentMod = Object.assign(mod, _namedApi);
      return _filamentMod;
    });
  }
  return _filamentInitPromise;
}
