// ============================================================================
// Phase W3: Serverless gz-sim + MuJoCo Emscripten Web Worker Bootstrap
// Appended via --post-js to dist/gz_sim_worker.js.
// Supports both classic browser Web Workers (`new Worker('/wasm_sim/gz_sim_worker.js')`)
// and Node.js CommonJS/ESM imports (`createGzSimWasm`).
// ============================================================================
(function initGzSimWasmWorker() {
  var isBrowserWorker =
    typeof WorkerGlobalScope !== 'undefined' &&
    typeof self !== 'undefined' &&
    (self instanceof WorkerGlobalScope || typeof importScripts === 'function');

  if (!isBrowserWorker) {
    return;
  }

  var wasmModule = null;
  var wasmPromise = null;
  var msgPort = null;
  var loopTimer = null;
  var lastTickMs = 0;
  var simAccumulator = 0;
  var assetBaseUrl = '';
  var pendingMessages = [];

  function postPortMessage(msg, transfer) {
    if (!msgPort) return;
    try {
      if (transfer && transfer.length > 0) {
        msgPort.postMessage(msg, transfer);
      } else {
        msgPort.postMessage(msg);
      }
    } catch (e) {
      // Fallback without transfer list if needed
      try { msgPort.postMessage(msg); } catch (_) {}
    }
  }

  globalThis.__gzPostPortJson = function (jsonStr) {
    try {
      postPortMessage(JSON.parse(jsonStr));
    } catch (e) {
      postPortMessage({ type: 'error', message: 'Invalid JSON from Wasm: ' + String(e) });
    }
  };

  globalThis.__gzPostRgbFrame = function (topic, msgType, width, height, pixelFmt, bytes) {
    postPortMessage(
      {
        type: 'pub',
        topic: topic,
        msg_type: msgType,
        data: {
          width: width,
          height: height,
          pixel_format: pixelFmt,
          data: bytes,
        },
      },
      [bytes.buffer]
    );
  };

  globalThis.__gzPostDepthFrame = function (topic, msgType, width, height, minDepth, maxDepth, floats) {
    postPortMessage(
      {
        type: 'pub',
        topic: topic,
        msg_type: msgType,
        data: {
          width: width,
          height: height,
          min_depth: minDepth,
          max_depth: maxDepth,
          data: floats,
        },
      },
      [floats.buffer]
    );
  };

  globalThis.__gzPostLidarFrame = function (
    topic, msgType, width, height, hMin, hMax, vMin, vMax, rangeMin, rangeMax, ranges, points
  ) {
    var transfer = [];
    if (ranges && ranges.buffer) transfer.push(ranges.buffer);
    if (points && points.buffer) transfer.push(points.buffer);
    postPortMessage(
      {
        type: 'pub',
        topic: topic,
        msg_type: msgType,
        data: {
          width: width,
          height: height,
          h_min: hMin,
          h_max: hMax,
          v_min: vMin,
          v_max: vMax,
          range_min: rangeMin,
          range_max: rangeMax,
          ranges: ranges || undefined,
          points: points || undefined,
        },
      },
      transfer
    );
  };

  function ensureWasm() {
    if (wasmModule) return Promise.resolve(wasmModule);
    if (!wasmPromise) {
      wasmPromise = createGzSimWasm({
        locateFile: function (path) {
          if (typeof self !== 'undefined' && self.location && self.location.href) {
            return new URL(path, self.location.href).href;
          }
          return path;
        },
      }).then(function (mod) {
        wasmModule = mod;
        return mod;
      });
    }
    return wasmPromise;
  }

  function stopLoop() {
    if (loopTimer !== null) {
      clearTimeout(loopTimer);
      loopTimer = null;
    }
  }

  function scheduleTick(delayOverrideMs) {
    stopLoop();
    var delayMs = typeof delayOverrideMs === 'number'
      ? delayOverrideMs
      : (wasmModule && typeof wasmModule._gz_wasm_is_paused === 'function' && wasmModule._gz_wasm_is_paused() ? 120 : 16);
    loopTimer = setTimeout(runTick, delayMs);
  }

  function runTick() {
    loopTimer = null;
    if (!wasmModule) return;

    var now = performance.now();
    var isPaused = typeof wasmModule._gz_wasm_is_paused === 'function' && wasmModule._gz_wasm_is_paused() !== 0;
    var realDt = lastTickMs > 0 ? Math.min(0.05, Math.max(0.001, (now - lastTickMs) / 1000)) : 0.016;
    lastTickMs = now;

    if (isPaused) {
      simAccumulator = 0;
      // Still process any pending single-step / stats heartbeat cleanly at ~8 Hz idle (~0% CPU)
      wasmModule._gz_wasm_step(0, realDt, 0);
      scheduleTick();
      return;
    }

    var stepSize = wasmModule._gz_wasm_get_step_size();
    if (!(stepSize > 0.00001 && stepSize <= 0.1)) stepSize = 0.002;

    simAccumulator = Math.min(simAccumulator + realDt, 0.05);
    var steps = Math.floor(simAccumulator / stepSize);
    if (steps > 25) steps = 25;
    if (steps > 0) simAccumulator -= steps * stepSize;

    wasmModule._gz_wasm_step(steps >>> 0, realDt, 0);
    scheduleTick();
  }

  function resolveUrl(url) {
    if (!url) return '';
    if (/^https?:\/\//.test(url)) return url;
    if (assetBaseUrl) {
      return assetBaseUrl.replace(/\/$/, '') + (url.startsWith('/') ? url : '/' + url);
    }
    if (typeof self !== 'undefined' && self.location && self.location.origin) {
      return self.location.origin + (url.startsWith('/') ? url : '/' + url);
    }
    return url;
  }

  function loadWorldPayload(msg) {
    if (msg.assetBaseUrl) assetBaseUrl = msg.assetBaseUrl;
    var sdfPromise = msg.sdfXml
      ? Promise.resolve(msg.sdfXml)
      : msg.sdfUrl
      ? fetch(resolveUrl(msg.sdfUrl)).then(function (r) {
          if (!r.ok) throw new Error('Failed to fetch SDF: ' + r.status + ' ' + msg.sdfUrl);
          return r.text();
        })
      : Promise.reject(new Error('Missing sdfXml and sdfUrl'));

    return Promise.all([ensureWasm(), sdfPromise]).then(function (pair) {
      var mod = pair[0];
      var xml = pair[1];
      stopLoop();
      simAccumulator = 0;
      lastTickMs = performance.now();

      // Always clear prior virtual MEMFS files on world load, then mount collision/SDF virtualFiles.
      // Skip large pure-visual/media files (.glb/.dae/.png/etc.) that MuJoCo physics never reads.
      if (typeof mod._gz_wasm_clear_virtual_files === 'function') {
        mod._gz_wasm_clear_virtual_files();
      }
      var skipVisualOnlyRe = /\.(glb|gltf|dae|png|jpe?g|webp|tga|bmp|ktx2|dds|mp4|ogg|wav)$/i;
      if (Array.isArray(msg.virtualFiles) && typeof mod._gz_wasm_add_virtual_file === 'function') {
        for (var vi = 0; vi < msg.virtualFiles.length; vi++) {
          var vf = msg.virtualFiles[vi];
          if (!vf || !vf.path || !vf.bytes) continue;
          var vfPath = String(vf.path);
          if (skipVisualOnlyRe.test(vfPath)) continue;
          var u8 =
            vf.bytes instanceof Uint8Array
              ? vf.bytes
              : vf.bytes instanceof ArrayBuffer
              ? new Uint8Array(vf.bytes)
              : ArrayBuffer.isView(vf.bytes)
              ? new Uint8Array(vf.bytes.buffer, vf.bytes.byteOffset, vf.bytes.byteLength)
              : null;
          if (!u8) continue;
          var allocLen = u8.byteLength > 0 ? u8.byteLength : 1;
          var ptr = mod._malloc(allocLen);
          if (ptr) {
            if (u8.byteLength > 0) {
              mod.HEAPU8.set(u8, ptr);
            }
            mod.ccall(
              'gz_wasm_add_virtual_file',
              'number',
              ['string', 'number', 'number'],
              [vfPath, ptr, u8.byteLength >>> 0]
            );
            mod._free(ptr);
          }
        }
      }

      if (typeof msg.sensorsEnabled === 'boolean' && typeof mod._gz_wasm_set_sensors_enabled === 'function') {
        mod._gz_wasm_set_sensors_enabled(msg.sensorsEnabled ? 1 : 0);
      }

      // Heap-allocate XML & assetBaseUrl so multi-MB expanded Fuel SDFs never touch the Wasm C stack
      var xmlBytes = mod.lengthBytesUTF8(xml) + 1;
      var baseBytes = mod.lengthBytesUTF8(assetBaseUrl) + 1;
      var xmlPtr = mod._malloc(xmlBytes);
      var basePtr = mod._malloc(baseBytes);
      var ok = 0;
      if (xmlPtr && basePtr) {
        mod.stringToUTF8(xml, xmlPtr, xmlBytes);
        mod.stringToUTF8(assetBaseUrl, basePtr, baseBytes);
        ok = mod._gz_wasm_load_sdf(xmlPtr, basePtr, msg.paused ? 1 : 0);
      }
      if (xmlPtr) mod._free(xmlPtr);
      if (basePtr) mod._free(basePtr);
      if (!ok) {
        postPortMessage({ type: 'log', level: 'error', source: 'sim', message: 'Failed to load SDF world in MuJoCo Wasm.' });
        postPortMessage({ type: 'error', message: 'Failed to load SDF world in MuJoCo Wasm.' });
        return;
      }
      // Flush queued subscriptions / commands received during async boot
      while (pendingMessages.length > 0) {
        var queued = pendingMessages.shift();
        dispatchPortMessage(queued);
      }
      scheduleTick();
    }).catch(function (err) {
      var errMsg = String(err && err.message ? err.message : err);
      postPortMessage({ type: 'log', level: 'error', source: 'sim', message: errMsg });
      postPortMessage({ type: 'error', message: errMsg });
    });
  }

  function dispatchPortMessage(msg) {
    if (!msg || typeof msg !== 'object') return;
    if (msg.type === 'load_world') {
      loadWorldPayload(msg);
      return;
    }
    if (!wasmModule) {
      pendingMessages.push(msg);
      return;
    }
    wasmModule.ccall(
      'gz_wasm_handle_port_message',
      null,
      ['string'],
      [JSON.stringify(msg)]
    );
    // Wake immediately if sleeping on paused timer so play/step/reset/sensors have 0ms latency
    if (loopTimer !== null && (msg.type === 'req' || msg.type === 'set_sensors_enabled' || msg.type === 'pub')) {
      scheduleTick(0);
    }
  }

  self.onmessage = function (ev) {
    var msg = ev && ev.data;
    if (!msg || typeof msg !== 'object') return;

    if (msg.type === 'init') {
      if (msg.sabControl) {
        globalThis.__gzSabControl = msg.sabControl;
      }
      if (msg.sabSensorPool) {
        globalThis.__gzSabSensorPool = msg.sabSensorPool;
      }
      if (msg.assetBaseUrl) {
        assetBaseUrl = msg.assetBaseUrl;
      }
      if (msg.port) {
        msgPort = msg.port;
        msgPort.onmessage = function (pev) {
          dispatchPortMessage(pev && pev.data);
        };
        if (typeof msgPort.start === 'function') {
          msgPort.start();
        }
      }
      loadWorldPayload(msg);
    } else if (msg.type === 'load_world') {
      loadWorldPayload(msg);
    } else {
      dispatchPortMessage(msg);
    }
  };
})();
