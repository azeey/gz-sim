import {
  BevyWasmExports,
  BevyWasmScene,
  buildSceneHierarchy,
  computeTeleopTwist,
  createSabControl,
  createSabSensorPool,
  filterSceneTree,
  installGlobalAssetResolver,
  isGuiOverlayEntity,
  loadStaticAssetMap,
  lookupVirtualAsset,
  MessagePortLike,
  MessagePortTransport,
  readSabControlHeader,
  readSabRingRecord,
  readSensorPoolHeader,
  resolveAssetFromMap,
  resolveEnvMapUrl,
  SAB_BUFFER_KIND,
  SAB_HEADER_BYTES,
  SAB_MAGIC,
  SAB_MSG_TYPE,
  SAB_RPC_KIND,
  SAB_VERSION,
  SceneTreeEntityInfo,
  ServerlessGazebo,
  TeleopKeyState,
  WorkerLike,
  writeSabRingRecord,
} from "../../src/remote/index";

class FakeMessagePort implements MessagePortLike {
  public peer: FakeMessagePort | null = null;
  public onmessage: ((ev: { data: any }) => void) | null = null;
  public sent: any[] = [];
  public closed = false;

  public postMessage(msg: any): void {
    this.sent.push(msg);
    if (this.peer && this.peer.onmessage && !this.peer.closed) {
      this.peer.onmessage({ data: msg });
    }
  }

  public start(): void {}
  public close(): void {
    this.closed = true;
  }
}

function createFakeChannel(): {
  port1: FakeMessagePort;
  port2: FakeMessagePort;
} {
  const port1 = new FakeMessagePort();
  const port2 = new FakeMessagePort();
  port1.peer = port2;
  port2.peer = port1;
  return { port1, port2 };
}

class FakeElement {
  public id = "gz-scene";
  public tabIndex = 0;
  public style: Record<string, string> = {};
  public clientWidth = 800;
  public clientHeight = 600;
  public children: FakeElement[] = [];
  public parentElement: FakeElement | null = null;
  public listeners: Record<string, Array<(ev: any) => void>> = {};
  public appendChild(c: FakeElement) {
    c.parentElement = this;
    this.children.push(c);
    return c;
  }
  public removeChild(c: FakeElement) {
    const i = this.children.indexOf(c);
    if (i >= 0) this.children.splice(i, 1);
    c.parentElement = null;
    return c;
  }
  public addEventListener(type: string, fn: any) {
    if (!this.listeners[type]) this.listeners[type] = [];
    this.listeners[type].push(fn);
  }
  public removeEventListener(type: string, fn: any) {
    const arr = this.listeners[type];
    if (!arr) return;
    const i = arr.indexOf(fn);
    if (i >= 0) arr.splice(i, 1);
  }
  public emit(type: string, ev: any) {
    for (const fn of this.listeners[type] || []) {
      fn(ev);
    }
  }
  public getBoundingClientRect() {
    return { left: 0, top: 0, width: 800, height: 600 };
  }
}

function createMockSabWasm(): BevyWasmExports {
  return {
    default: jest.fn(async () => {}),
    start_bevy_v2: jest.fn(),
    start_bevy_v2_sab: jest.fn(),
    set_quality_tier: jest.fn(),
    set_feature: jest.fn(),
    set_exposure_ev: jest.fn(),
    set_ibl_intensity: jest.fn(),
    reset_defaults: jest.fn(),
    set_camera_pose: jest.fn(),
    orbit_pan_zoom: jest.fn(),
    reset_camera: jest.fn(),
    set_selected_entity: jest.fn(),
    clear_selection: jest.fn(),
    set_force_arrow: jest.fn(),
    ray_pick: jest.fn(() => JSON.stringify({ hit: false })),
    get_renderer_settings_json: jest.fn(() =>
      JSON.stringify({
        backend: "Bevy 0.20 WebGPU",
        tier: "medium",
        tier_code: 1,
        feature_flags: 25,
        supported_features: 957,
        exposure_ev: 9.7,
        ibl_intensity: 450,
        env_map_url: "",
        gi_enabled: false,
      }),
    ),
    get_live_stats_json: jest.fn(() =>
      JSON.stringify({
        fps: 60,
        frame_ms: 16.6,
        visual_count: 6,
        mesh_count: 6,
        light_count: 1,
        node_count: 8,
        ws_connected: true,
        backend: "Bevy 0.20 WebGPU (SAB)",
        tier: "medium",
        width: 800,
        height: 600,
        deltas_received: 12,
      }),
    ),
    get_scene_entities_json: jest.fn(() => JSON.stringify([])),
  };
}

describe("SharedArrayBuffer control & sensor ring contract", () => {
  test("initializes locked 512-byte GZSB v1 header and handles wrap-around zero-tear writes/reads", () => {
    // Small 4 KiB SAB forces frequent wrap-around across 200 records.
    const sab = createSabControl(4096);
    const hdr = readSabControlHeader(sab);
    expect(hdr.magic).toBe(SAB_MAGIC);
    expect(hdr.version).toBe(SAB_VERSION);
    expect(hdr.simToRenOff).toBe(SAB_HEADER_BYTES);
    expect(hdr.simToRenCap).toBe(2048 - SAB_HEADER_BYTES);
    expect(hdr.renToSimOff).toBe(2048);
    expect(hdr.renToSimCap).toBe(2048);
    expect(hdr.simToRenWriteHead).toBe(0);
    expect(hdr.renToSimWriteHead).toBe(0);

    for (let i = 0; i < 200; i++) {
      const payloadLen = 17 + (i % 97); // deliberate non-4-byte-aligned sizes
      const payload = new Uint8Array(payloadLen);
      for (let b = 0; b < payloadLen; b++) {
        payload[b] = (i * 31 + b) & 0xff;
      }

      const dir = i % 2 === 0 ? "sim_to_ren" : "ren_to_sim";
      const ok = writeSabRingRecord(
        sab,
        dir,
        SAB_MSG_TYPE.SCENE_DELTA,
        SAB_RPC_KIND.SENSOR_BATCH,
        i + 1,
        payload,
      );
      expect(ok).toBe(true);

      const rec = readSabRingRecord(sab, dir);
      expect(rec).not.toBeNull();
      expect(rec!.msgType).toBe(SAB_MSG_TYPE.SCENE_DELTA);
      expect(rec!.rpcKind).toBe(SAB_RPC_KIND.SENSOR_BATCH);
      expect(rec!.reqId).toBe(i + 1);
      expect(Array.from(rec!.payload)).toEqual(Array.from(payload));
    }

    const finalHdr = readSabControlHeader(sab);
    expect(finalHdr.simToRenNotifySeq).toBe(100);
    expect(finalHdr.renToSimNotifySeq).toBe(100);
    expect(readSabRingRecord(sab, "sim_to_ren")).toBeNull();
    expect(readSabRingRecord(sab, "ren_to_sim")).toBeNull();
  });

  test("reads 256-byte SensorBufferPoolHeader with BufferKind::SharedArrayBuffer = 5", () => {
    const pool = createSabSensorPool(65536);
    const dv = new DataView(pool, 256, 256);
    dv.setUint32(0, SAB_MAGIC, true);
    dv.setUint32(4, SAB_VERSION, true);
    dv.setUint32(8, 7, true); // pool_id
    dv.setUint32(12, 2, true); // generation
    dv.setUint32(16, SAB_BUFFER_KIND, true); // 5
    dv.setUint32(20, 4, true); // slot_count
    dv.setUint32(24, 4096, true); // slot_size_bytes lo
    dv.setUint32(32, 16640, true); // total_bytes lo
    dv.setUint32(40, 2, true); // latest_slot
    dv.setUint32(44, 0, true); // overwrite_count
    dv.setUint32(128, 256, true);
    dv.setUint32(136, 4352, true);
    dv.setUint32(144, 8448, true);
    dv.setUint32(152, 12544, true);

    const parsed = readSensorPoolHeader(pool, 256);
    expect(parsed).not.toBeNull();
    expect(parsed!.bufferKind).toBe(5);
    expect(parsed!.poolId).toBe(7);
    expect(parsed!.latestSlot).toBe(2);
    expect(parsed!.slotOffsets).toEqual([256, 4352, 8448, 12544]);
  });
});

describe("MessagePortTransport mode", () => {
  test("connects via MessagePort, dispatches topics/services/publishers, and preserves clean disconnect", () => {
    const transport = new MessagePortTransport();
    const { port1, port2 } = createFakeChannel();
    const statuses: string[] = [];
    const unsubStatus = transport.onStatus((s) => statuses.push(s));

    transport.connect(port1);
    expect(transport.isMessagePortMode()).toBe(true);

    const receivedStats: any[] = [];
    transport.subscribe("/world/shapes/stats", (m) => receivedStats.push(m));

    // Worker announces ready
    port2.postMessage({
      type: "ready",
      world: "shapes",
      topics: [
        { topic: "/world/shapes/stats", msg_type: "gz.msgs.WorldStatistics" },
      ],
    });

    expect(transport.getWorld()).toBe("shapes");
    expect(transport.getAvailableTopics()).toHaveLength(1);
    expect(statuses).toEqual(["disconnected", "connected", "ready"]);

    // Worker publishes stats
    port2.postMessage({
      type: "pub",
      topic: "/world/shapes/stats",
      msg_type: "gz.msgs.WorldStatistics",
      data: { sim_time: 1.5, real_time_factor: 0.98 },
    });
    expect(receivedStats).toHaveLength(1);
    expect(receivedStats[0].real_time_factor).toBeCloseTo(0.98);

    // Publish & requestService go over port1 -> port2
    transport.publishObject("/cmd_vel", "gz.msgs.Twist", {
      linear: { x: 0.5 },
    });
    transport.requestService("/world/shapes/control", "gz.msgs.WorldControl", {
      pause: true,
    });

    expect(
      port1.sent.some(
        (m) => m.type === "pub" && m.topic === "/cmd_vel" && m.data.linear.x === 0.5,
      ),
    ).toBe(true);
    expect(
      port1.sent.some(
        (m) =>
          m.type === "req" &&
          m.service === "/world/shapes/control" &&
          m.data.pause === true,
      ),
    ).toBe(true);

    transport.disconnect();
    expect(transport.isMessagePortMode()).toBe(false);
    expect(transport.getWorld()).toBe("");
    unsubStatus();
  });
});

describe("ServerlessGazebo orchestrator", () => {
  let container: FakeElement;

  beforeEach(() => {
    container = new FakeElement();
    (global as any).document = {
      getElementById: (id: string) => (id === "gz-scene" ? container : null),
      createElement: () => new FakeElement(),
    };
  });

  afterEach(() => {
    delete (global as any).document;
  });

  test("boots Bevy SAB mode + Worker, streams stats/RGB/Depth/Lidar, routes wrenches with zero HTTP calls", async () => {
    const mockWasm = createMockSabWasm();
    const { port1, port2 } = createFakeChannel();
    const workerMessages: any[] = [];
    let workerTerminated = false;

    const fakeWorker: WorkerLike = {
      onmessage: null,
      onerror: null,
      postMessage: (msg: any) => workerMessages.push(msg),
      terminate: () => {
        workerTerminated = true;
      },
    };

    const fetchSpy = jest.fn(async (url: any) => ({
      ok: true,
      text: async () => `<sdf version="1.9"><world name="shapes"/></sdf>`,
    }));

    const statsList: any[] = [];
    const rgbFrames: any[] = [];
    const depthFrames: any[] = [];
    const lidarFrames: any[] = [];

    const app = new ServerlessGazebo({
      elementId: "gz-scene",
      workerUrl: "/wasm_sim/gz_sim_worker.js",
      wasmPkgUrl: "/pkg",
      assetBaseUrl: "http://127.0.0.1:8080",
      worldName: "shapes",
      sdfUrl: "/worlds/shapes.sdf",
      sabControlBytes: 65536,
      sabSensorPoolBytes: 65536,
      wasmModuleLoader: async () => mockWasm,
      workerFactory: () => fakeWorker,
      channelFactory: () => ({ port1, port2 }),
      fetchFn: fetchSpy as any,
      onStats: (s) => statsList.push(s),
      onRgbFrame: (f) => rgbFrames.push(f),
      onDepthFrame: (f) => depthFrames.push(f),
      onLidarFrame: (f) => lidarFrames.push(f),
    });

    await app.boot();

    // 1. Bevy mounted via start_bevy_v2_sab (NOT start_bevy_v2)
    expect(mockWasm.start_bevy_v2_sab).toHaveBeenCalledTimes(1);
    expect(mockWasm.start_bevy_v2).not.toHaveBeenCalled();

    // 2. Worker received init with both SharedArrayBuffers + port2 + SDF XML
    expect(workerMessages).toHaveLength(1);
    expect(workerMessages[0].type).toBe("init");
    expect(workerMessages[0].sabControl).toBe(app.getSabControl());
    expect(workerMessages[0].sabSensorPool).toBe(app.getSabSensorPool());
    expect(workerMessages[0].port).toBe(port2);
    expect(workerMessages[0].sdfXml).toContain('<world name="shapes"');

    // 3. Worker sends ready + stats + RGB + Depth + 3D Lidar frames over MessagePort
    port2.postMessage({
      type: "ready",
      world: "mobile_robot_sensors",
      topics: [
        { topic: "/world/mobile_robot_sensors/stats", msg_type: "gz.msgs.WorldStatistics" },
        { topic: "/rgbd_camera/image", msg_type: "gz.msgs.Image" },
        { topic: "/rgbd_camera/depth_image", msg_type: "gz.msgs.Image" },
        { topic: "/lidar/points", msg_type: "gz.msgs.PointCloudPacked" },
      ],
    });
    expect(app.getStatus()).toBe("ready");

    port2.postMessage({
      type: "pub",
      topic: "/world/mobile_robot_sensors/stats",
      msg_type: "gz.msgs.WorldStatistics",
      data: { sim_time: 2.0, real_time: 2.1, iterations: 500, paused: false, real_time_factor: 0.95 },
    });
    port2.postMessage({
      type: "pub",
      topic: "/rgbd_camera/image",
      msg_type: "gz.msgs.Image",
      data: { width: 2, height: 2, pixel_format: "R8G8B8A8", data: new Uint8Array(16).fill(128) },
    });
    port2.postMessage({
      type: "pub",
      topic: "/rgbd_camera/depth_image",
      msg_type: "gz.msgs.Image",
      data: { width: 2, height: 2, min_depth: 0.1, max_depth: 10, data: new Float32Array([1.2, 2.5, 3.0, 4.0]) },
    });
    port2.postMessage({
      type: "pub",
      topic: "/lidar/points",
      msg_type: "gz.msgs.PointCloudPacked",
      data: { width: 2, height: 1, points: new Float32Array([1, 0, 0.2, 2, 1, 0.3]) },
    });

    expect(statsList).toHaveLength(1);
    expect(statsList[0].rtf).toBeCloseTo(0.95);
    expect(rgbFrames).toHaveLength(1);
    expect(rgbFrames[0].data[0]).toBe(128);
    expect(depthFrames).toHaveLength(1);
    expect(depthFrames[0].data[0]).toBeCloseTo(1.2);
    expect(lidarFrames).toHaveLength(1);
    expect(lidarFrames[0].hitCount).toBe(2);

    // 4. Wrenches & world control route over MessagePort (NO HTTP fetch!)
    const fetchCountBefore = fetchSpy.mock.calls.length;
    await app.getScene()!.publishWrench({
      entityId: 9,
      entityName: "box_link",
      force: [10, 0, 0],
    });
    app.pause();
    app.sendCmdVel(0.5, -0.2);

    expect(fetchSpy.mock.calls.length).toBe(fetchCountBefore);
    expect(
      port1.sent.some(
        (m) =>
          m.type === "pub" &&
          m.topic === "/world/mobile_robot_sensors/wrench" &&
          m.data.entity_id === 9,
      ),
    ).toBe(true);
    expect(
      port1.sent.some(
        (m) =>
          m.type === "req" &&
          m.service === "/world/mobile_robot_sensors/control" &&
          m.data.pause === true,
      ),
    ).toBe(true);
    expect(
      port1.sent.some(
        (m) => m.type === "pub" && m.topic === "/cmd_vel" && m.data.linear.x === 0.5,
      ),
    ).toBe(true);

    // 5. World switching posts load_world over port1
    await app.loadWorld("damaged_helmet");
    expect(
      port1.sent.some(
        (m) => m.type === "load_world" && m.worldName === "damaged_helmet",
      ),
    ).toBe(true);

    // 6. Clean teardown
    app.destroy();
    expect(workerTerminated).toBe(true);
    expect(app.getStatus()).toBe("disconnected");
    expect(app.getScene()).toBeNull();
  });

  test("loadWorld and loadCustomWorld transition ready -> running -> ready and increment getWorldReadySeq", async () => {
    const mockWasm = createMockSabWasm();
    const { port1, port2 } = createFakeChannel();
    const fakeWorker: WorkerLike = {
      onmessage: null,
      onerror: null,
      postMessage: jest.fn(),
      terminate: jest.fn(),
    };
    const fetchSpy = jest.fn(async () => ({
      ok: true,
      text: async () => `<sdf version="1.9"><world name="shapes"/></sdf>`,
    }));
    const statusHistory: string[] = [];

    const app = new ServerlessGazebo({
      elementId: "gz-scene",
      sabControlBytes: 65536,
      sabSensorPoolBytes: 65536,
      wasmModuleLoader: async () => mockWasm,
      workerFactory: () => fakeWorker,
      channelFactory: () => ({ port1, port2 }),
      fetchFn: fetchSpy as any,
      onStatusChange: (s) => statusHistory.push(s),
    });

    await app.boot();
    expect(app.getWorldReadySeq()).toBe(0);

    // 1. Initial boot world ready
    port2.postMessage({ type: "ready", world: "shapes", topics: [] });
    expect(app.getStatus()).toBe("ready");
    expect(app.getWorldReadySeq()).toBe(1);

    // 2. Switch to custom Fuel world #1 (Tugbot) -> must drop to "running" until worker ready arrives
    await app.loadCustomWorld({
      worldName: "world_demo",
      sdfXml: `<sdf version="1.9"><world name="world_demo"/></sdf>`,
    });
    expect(app.getStatus()).toBe("running");
    expect(app.getWorldReadySeq()).toBe(1);

    port2.postMessage({ type: "ready", world: "world_demo", topics: [] });
    expect(app.getStatus()).toBe("ready");
    expect(app.getWorldReadySeq()).toBe(2);

    // 3. Switch to custom Fuel world #2 (Forklift) -> ready -> running -> ready again
    await app.loadCustomWorld({
      worldName: "Forklift_world",
      sdfXml: `<sdf version="1.9"><world name="Forklift_world"/></sdf>`,
    });
    expect(app.getStatus()).toBe("running");
    expect(app.getWorldReadySeq()).toBe(2);

    port2.postMessage({ type: "ready", world: "Forklift_world", topics: [] });
    expect(app.getStatus()).toBe("ready");
    expect(app.getWorldReadySeq()).toBe(3);

    // 4. Switch to preset world -> ready -> running -> ready
    await app.loadWorld("shapes");
    expect(app.getStatus()).toBe("running");
    port2.postMessage({ type: "ready", world: "shapes", topics: [] });
    expect(app.getStatus()).toBe("ready");
    expect(app.getWorldReadySeq()).toBe(4);

    // Every world switch must re-emit onStatusChange("ready")
    expect(statusHistory.filter((s) => s === "ready")).toHaveLength(4);

    app.destroy();
  });

  test("loadCustomWorld restores cached virtualAssets after switching to a preset world and back", async () => {
    const mockWasm = createMockSabWasm();
    const { port1, port2 } = createFakeChannel();
    const fakeWorker: WorkerLike = {
      onmessage: null,
      onerror: null,
      postMessage: jest.fn(),
      terminate: jest.fn(),
    };
    const fetchSpy = jest.fn(async () => ({
      ok: true,
      text: async () => `<sdf version="1.9"><world name="shapes"/></sdf>`,
    }));

    const app = new ServerlessGazebo({
      elementId: "gz-scene",
      sabControlBytes: 65536,
      sabSensorPoolBytes: 65536,
      wasmModuleLoader: async () => mockWasm,
      workerFactory: () => fakeWorker,
      channelFactory: () => ({ port1, port2 }),
      fetchFn: fetchSpy as any,
    });

    await app.boot();
    port2.postMessage({ type: "ready", world: "shapes", topics: [] });

    const glbBytes = new Uint8Array([0x67, 0x6c, 0x54, 0x46]);
    const virtualPath = "/__gz_virtual/99/Forklift/meshes/forklift.glb";
    const virtualAssets = new Map([[virtualPath, { bytes: glbBytes, mime: "model/gltf-binary" }]]);
    const virtualAliasMap = { "model://Forklift/meshes/forklift.glb": virtualPath };

    // 1. Load custom Fuel world with virtual assets
    await app.loadCustomWorld({
      worldName: "Forklift_world",
      sdfXml: `<sdf version="1.9"><world name="Forklift_world"/></sdf>`,
      virtualAssets,
      virtualAliasMap,
    });
    expect(lookupVirtualAsset(virtualPath)?.bytes).toEqual(glbBytes);
    expect((globalThis as any).__gzResolveAssetUrl("model://Forklift/meshes/forklift.glb")).toBe(
      virtualPath,
    );

    // 2. Switch to preset world ("shapes") -> clears virtual assets
    await app.loadWorld("shapes");
    expect(lookupVirtualAsset(virtualPath)).toBeNull();

    // 3. Re-select cached custom world -> virtual assets & aliases are cleanly restored
    await app.loadCustomWorld({
      worldName: "Forklift_world",
      sdfXml: `<sdf version="1.9"><world name="Forklift_world"/></sdf>`,
      virtualAssets,
      virtualAliasMap,
    });
    expect(lookupVirtualAsset(virtualPath)?.bytes).toEqual(glbBytes);
    expect((globalThis as any).__gzResolveAssetUrl("model://Forklift/meshes/forklift.glb")).toBe(
      virtualPath,
    );

    app.destroy();
  });

  test("BevyWasmScene errors clearly if start_bevy_v2_sab is missing in SAB mode", async () => {
    const wasmWithoutSab = createMockSabWasm();
    delete wasmWithoutSab.start_bevy_v2_sab;
    const sabControl = createSabControl(4096);
    const sabSensorPool = createSabSensorPool(4096);

    const scene = new BevyWasmScene({
      elementId: "gz-scene",
      sabControl,
      sabSensorPool,
      wasmModuleLoader: async () => wasmWithoutSab,
    });

    await expect(scene.mount()).rejects.toThrow("start_bevy_v2_sab");
  });

  test("BevyWasmScene drive mode dispatches onDriveGoal on ray pick hit and z=0 ground fallback", async () => {
    const mockWasm = createMockSabWasm();
    mockWasm.ray_pick = jest
      .fn()
      .mockReturnValueOnce(
        JSON.stringify({
          hit: true,
          entity_id: 42,
          visual_id: 42,
          name: "warehouse::floor",
          hit_pos: [-0.6, -3.6, 0.01],
          hit_normal: [0, 0, 1],
          distance: 5.2,
        }),
      )
      .mockReturnValueOnce(JSON.stringify({ hit: false }));

    // Camera at (0, 0, 4) pitched down 45° (+X forward rotated around +Y by +45° -> dir (+0.707, 0, -0.707))
    const sinHalf = Math.sin(Math.PI / 8);
    const cosHalf = Math.cos(Math.PI / 8);
    mockWasm.get_camera_pose_json = jest.fn(() =>
      JSON.stringify({
        pos: [0, 0, 4],
        quat: [0, sinHalf, 0, cosHalf],
        hfov_rad: 1.0472,
        aspect: 800 / 600,
        width: 800,
        height: 600,
      }),
    );

    const goals: any[] = [];
    const scene = new BevyWasmScene({
      elementId: "gz-scene",
      sabControl: createSabControl(4096),
      sabSensorPool: createSabSensorPool(4096),
      wasmModuleLoader: async () => mockWasm,
      onDriveGoal: (pick) => goals.push(pick),
    });
    await scene.mount();

    scene.setInteractionMode("drive");
    const canvas = container.children[0];
    expect(canvas.style.cursor).toBe("crosshair");

    // 1. Direct ray_pick hit
    canvas.emit("pointerdown", { pointerId: 1, button: 0, clientX: 400, clientY: 300 });
    canvas.emit("pointerup", { pointerId: 1, button: 0, clientX: 400, clientY: 300 });
    expect(goals).toHaveLength(1);
    expect(goals[0].hitPos[0]).toBeCloseTo(-0.6, 4);
    expect(goals[0].hitPos[1]).toBeCloseTo(-3.6, 4);

    // 2. Fallback to analytical z=0 ground plane when ray_pick misses
    canvas.emit("pointerdown", { pointerId: 2, button: 0, clientX: 400, clientY: 300 });
    canvas.emit("pointerup", { pointerId: 2, button: 0, clientX: 400, clientY: 300 });
    expect(goals).toHaveLength(2);
    expect(goals[1].name).toBe("ground_plane");
    expect(goals[1].hitPos[0]).toBeCloseTo(4.0, 3);
    expect(goals[1].hitPos[1]).toBeCloseTo(0.0, 3);
    expect(goals[1].hitPos[2]).toBe(0);

    // 3. Dragging (>4px) does NOT fire onDriveGoal
    canvas.emit("pointerdown", { pointerId: 3, button: 0, clientX: 100, clientY: 100 });
    canvas.emit("pointermove", { pointerId: 3, button: 0, clientX: 140, clientY: 100 });
    canvas.emit("pointerup", { pointerId: 3, button: 0, clientX: 140, clientY: 100 });
    expect(goals).toHaveLength(2);

    scene.destroy();
  });

  test("ServerlessGazebo parses ready.plugins, routes sendDriveGoal & telemetry, and cancels goal on WASD", async () => {
    const mockWasm = createMockSabWasm();
    const { port1, port2 } = createFakeChannel();
    const fakeWorker: WorkerLike = {
      onmessage: null,
      onerror: null,
      postMessage: jest.fn(),
      terminate: jest.fn(),
    };
    const fetchSpy = jest.fn(async () => ({
      ok: true,
      text: async () => `<sdf version="1.9"><world name="warehouse_intralogistics"/></sdf>`,
    }));

    const app = new ServerlessGazebo({
      elementId: "gz-scene",
      worldName: "warehouse_intralogistics",
      sdfUrl: "/worlds/warehouse_intralogistics.sdf",
      sabControlBytes: 65536,
      sabSensorPoolBytes: 65536,
      wasmModuleLoader: async () => mockWasm,
      workerFactory: () => fakeWorker,
      channelFactory: () => ({ port1, port2 }),
      fetchFn: fetchSpy as any,
    });
    await app.boot();

    port2.postMessage({
      type: "ready",
      world: "warehouse_intralogistics",
      topics: [
        { topic: "/world/warehouse_intralogistics/stats", msg_type: "gz.msgs.WorldStatistics" },
        { topic: "/model/dingo_d/cmd_pose", msg_type: "gz.msgs.Pose" },
        { topic: "/model/dingo_d/cmd_vel", msg_type: "gz.msgs.Twist" },
        { topic: "/model/dingo_d/odometry", msg_type: "gz.msgs.Odometry" },
        { topic: "/model/dingo_d/reached_pose", msg_type: "gz.msgs.Boolean" },
      ],
      plugins: [
        {
          name: "gz::sim::systems::DiffDrive",
          filename: "gz-sim-diff-drive-system",
          model: "dingo_d",
          topics: ["/model/dingo_d/cmd_vel", "/model/dingo_d/odometry"],
        },
        {
          name: "gz::sim::systems::DriveToPoseController",
          filename: "gz-sim-drive-to-pose-controller-system",
          model: "dingo_d",
          topics: ["/model/dingo_d/cmd_pose", "/model/dingo_d/cmd_vel", "/model/dingo_d/reached_pose"],
        },
      ],
    });

    expect(app.getLoadedPlugins()).toHaveLength(2);
    expect(app.getNavTopics()).toEqual({
      cmdPose: "/model/dingo_d/cmd_pose",
      cmdVel: "/model/dingo_d/cmd_vel",
    });

    // Omitted yaw omits orientation so worker auto-computes arrival heading
    app.sendDriveGoal(-0.6, -3.6, 0);
    const posePub1 = port1.sent.find(
      (m) => m.type === "pub" && m.topic === "/model/dingo_d/cmd_pose",
    );
    expect(posePub1).toBeDefined();
    expect(posePub1.data.position).toEqual({ x: -0.6, y: -3.6, z: 0 });
    expect(posePub1.data.orientation).toBeUndefined();
    expect(app.getActiveGoal()).toMatchObject({ x: -0.6, y: -3.6, z: 0, reached: false });

    // Explicit yaw encodes Z-axis quaternion
    app.sendDriveGoal(1.8, 1.8, 0, Math.PI / 2);
    const posePubs = port1.sent.filter(
      (m) => m.type === "pub" && m.topic === "/model/dingo_d/cmd_pose",
    );
    expect(posePubs).toHaveLength(2);
    expect(posePubs[1].data.orientation.z).toBeCloseTo(Math.SQRT1_2, 5);
    expect(posePubs[1].data.orientation.w).toBeCloseTo(Math.SQRT1_2, 5);

    // Odometry + cmd_vel + reached_pose + authoritative plugin_stats
    port2.postMessage({
      type: "pub",
      topic: "/model/dingo_d/odometry",
      msg_type: "gz.msgs.Odometry",
      data: {
        pose: {
          position: { x: 1.75, y: 1.79, z: 0 },
          orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 },
        },
        twist: { linear: { x: 0.42 }, angular: { z: -0.15 } },
      },
    });
    port2.postMessage({
      type: "pub",
      topic: "/model/dingo_d/cmd_vel",
      msg_type: "gz.msgs.Twist",
      data: { linear: { x: 0.42 }, angular: { z: -0.15 } },
    });
    port2.postMessage({
      type: "pub",
      topic: "/model/dingo_d/reached_pose",
      msg_type: "gz.msgs.Boolean",
      data: { data: true },
    });
    port2.postMessage({
      type: "pub",
      topic: "/world/warehouse_intralogistics/stats",
      msg_type: "gz.msgs.WorldStatistics",
      data: {
        sim_time: 4.0,
        real_time: 4.1,
        iterations: 1000,
        paused: false,
        real_time_factor: 0.98,
        plugin_stats: {
          cmd_pose_count: 2,
          cmd_vel_count: 45,
          odom_count: 120,
          reached_pose_count: 1,
        },
      },
    });

    expect(app.getLatestOdom()).toMatchObject({
      x: 1.75,
      y: 1.79,
      linearVel: 0.42,
      angularVel: -0.15,
    });
    expect(app.getLatestOdom()!.yaw).toBeCloseTo(Math.PI / 2, 4);
    expect(app.getLatestCmdVel()).toMatchObject({ linearX: 0.42, angularZ: -0.15 });
    expect(app.getActiveGoal()!.reached).toBe(true);
    expect(app.getTopicCounts()).toEqual({
      cmdPose: 2,
      cmdVel: 45,
      odom: 120,
      reachedPose: 1,
    });

    // Manual WASD cancels active nav goal & publishes on canonical cmdVelTopic
    app.sendCmdVel(0.5, 0);
    expect(app.getActiveGoal()).toBeNull();
    expect(
      port1.sent.some(
        (m) =>
          m.type === "pub" &&
          m.topic === "/model/dingo_d/cmd_vel" &&
          m.data.linear.x === 0.5,
      ),
    ).toBe(true);

    app.destroy();
  });

  test("ServerlessGazebo loads static asset-map.json before boot, resolves envMapUrl directly, and stores ready.entities", async () => {
    const mockWasm = createMockSabWasm();
    const { port1, port2 } = createFakeChannel();
    const fakeWorker: WorkerLike = {
      onmessage: null,
      onerror: null,
      postMessage: jest.fn(),
      terminate: jest.fn(),
    };
    const fetchSpy = jest.fn(async (url: any) => {
      if (String(url).includes("asset-map.json")) {
        return {
          ok: true,
          json: async () => ({
            "warehouse_probe.hdr": "/assets/warehouse_probe.hdr",
            "model://warehouse/simple_warehouse.glb":
              "/assets/warehouse/simple_warehouse.glb",
          }),
        };
      }
      return {
        ok: true,
        text: async () => `<sdf version="1.9"><world name="warehouse_intralogistics"/></sdf>`,
      };
    });

    const receivedTrees: SceneTreeEntityInfo[][] = [];
    const app = new ServerlessGazebo({
      elementId: "gz-scene",
      worldName: "warehouse_intralogistics",
      sdfUrl: "/worlds/warehouse_intralogistics.sdf",
      envMapUrl: "/assets/resolve?uri=warehouse_probe.hdr",
      sabControlBytes: 65536,
      sabSensorPoolBytes: 65536,
      wasmModuleLoader: async () => mockWasm,
      workerFactory: () => fakeWorker,
      channelFactory: () => ({ port1, port2 }),
      fetchFn: fetchSpy as any,
      onSceneTree: (t) => receivedTrees.push(t),
    });
    await app.boot();

    // globalThis.__gzResolveAssetUrl is installed and envMapUrl was resolved directly
    expect((globalThis as any).__gzResolveAssetUrl("model://warehouse/simple_warehouse.glb")).toBe(
      "/assets/warehouse/simple_warehouse.glb",
    );
    expect((mockWasm.start_bevy_v2_sab as jest.Mock).mock.calls[0][4]).toBe(
      "/assets/warehouse_probe.hdr",
    );

    // ready.entities populates getSceneTreeEntities() & triggers onSceneTree
    port2.postMessage({
      type: "ready",
      world: "warehouse_intralogistics",
      topics: [],
      entities: [
        { id: 1, name: "warehouse_intralogistics", parent_id: 0, kind: "world" },
        { id: 10, name: "dingo_d", parent_id: 1, kind: "model" },
        { id: 11, name: "base_link", parent_id: 10, kind: "link" },
        { id: 12, name: "chassis_visual", parent_id: 11, kind: "visual", visual_id: 101 },
      ],
    });
    expect(app.getSceneTreeEntities()).toHaveLength(4);
    expect(receivedTrees).toHaveLength(1);

    // setSensorsEnabled sends { type: "set_sensors_enabled", enabled } over MessagePort
    const workerMsgs: any[] = [];
    port2.onmessage = (ev: any) => workerMsgs.push(ev.data);
    expect(app.isSensorsEnabled()).toBe(true);
    app.setSensorsEnabled(false);
    expect(app.isSensorsEnabled()).toBe(false);
    app.setSensorsEnabled(true);
    expect(app.isSensorsEnabled()).toBe(true);
    expect(workerMsgs).toEqual([
      { type: "set_sensors_enabled", enabled: false },
      { type: "set_sensors_enabled", enabled: true },
    ]);

    // loadCustomWorld with cameraPose: null resets to clean 3/4 overview pose (never leaks prior close-up pose)
    (mockWasm.set_camera_pose as jest.Mock).mockClear();
    await app.loadCustomWorld({
      worldName: "test_shapes",
      sdfXml: "<sdf><world name='test_shapes'/></sdf>",
      cameraPose: null,
    });
    expect(mockWasm.set_camera_pose).toHaveBeenCalledTimes(1);
    const [cx, cy, cz] = (mockWasm.set_camera_pose as jest.Mock).mock.calls[0];
    expect(cx).toBeCloseTo(5.0, 2);
    expect(cy).toBeCloseTo(-5.0, 2);
    expect(cz).toBeCloseTo(3.2, 2);

    app.terminateWorkerFast();
    expect(fakeWorker.terminate).toHaveBeenCalledTimes(1);
    app.destroy();
  });
});

describe("Static AssetResolver (zero-Edge-Function asset-map.json)", () => {
  const sampleMap = {
    "model://warehouse/simple_warehouse.glb":
      "/assets/warehouse/simple_warehouse.glb",
    "warehouse/simple_warehouse.glb": "/assets/warehouse/simple_warehouse.glb",
    "simple_warehouse.glb": "/assets/warehouse/simple_warehouse.glb",
    "warehouse_probe.hdr": "/assets/warehouse_probe.hdr",
    "ur10/meshes/base.glb": "/assets/ur10/meshes/base.glb",
    "DamagedHelmet.glb": "/assets/DamagedHelmet/DamagedHelmet.glb",
  };

  afterEach(() => {
    installGlobalAssetResolver(null);
  });

  test("resolves model://, package://, file://, suffix, basename, and /assets/resolve?uri=... directly", () => {
    expect(
      resolveAssetFromMap("model://warehouse/simple_warehouse.glb", sampleMap),
    ).toBe("/assets/warehouse/simple_warehouse.glb");
    expect(
      resolveAssetFromMap("package://ur10/meshes/base.glb", sampleMap),
    ).toBe("/assets/ur10/meshes/base.glb");
    expect(
      resolveAssetFromMap(
        "file:///Users/dev/ws/upgraded_models/ur10/meshes/base.glb",
        sampleMap,
      ),
    ).toBe("/assets/ur10/meshes/base.glb");
    expect(resolveAssetFromMap("DamagedHelmet.glb", sampleMap)).toBe(
      "/assets/DamagedHelmet/DamagedHelmet.glb",
    );
    expect(
      resolveAssetFromMap("/assets/resolve?uri=warehouse_probe.hdr", sampleMap),
    ).toBe("/assets/warehouse_probe.hdr");
    expect(
      resolveAssetFromMap(
        "https://example.netlify.app/assets/resolve?uri=model%3A%2F%2Fwarehouse%2Fsimple_warehouse.glb",
        sampleMap,
      ),
    ).toBe("/assets/warehouse/simple_warehouse.glb");
    expect(resolveAssetFromMap("/assets/warehouse_probe.hdr", sampleMap)).toBe(
      "/assets/warehouse_probe.hdr",
    );
  });

  test("rejects traversal URIs and gracefully falls back on missing asset-map.json", async () => {
    expect(resolveAssetFromMap("../../etc/passwd", sampleMap)).toBeNull();
    expect(resolveAssetFromMap("%2e%2e/secret.glb", sampleMap)).toBeNull();
    expect(resolveAssetFromMap("model://unknown.glb", sampleMap)).toBeNull();

    const missing = await loadStaticAssetMap("/assets/asset-map.json", (async () => ({
      ok: false,
      status: 404,
    })) as any);
    expect(missing).toBeNull();

    installGlobalAssetResolver(sampleMap);
    expect(resolveEnvMapUrl("/assets/resolve?uri=warehouse_probe.hdr")).toBe(
      "/assets/warehouse_probe.hdr",
    );
  });
});

describe("Simultaneous Multi-Key WASD TeleopKeyState", () => {
  test("combines W+A, W+D, S+A, S+D simultaneously and preserves held keys on partial release", () => {
    const ks = new TeleopKeyState({ maxLinear: 0.8, maxReverse: 0.6, maxAngular: 1.2 });

    const r1 = ks.keyDown("w")!;
    expect(r1).toMatchObject({ linearX: 0.8, angularZ: 0, active: true, changed: true });

    const r2 = ks.keyDown("a")!;
    expect(r2).toMatchObject({
      linearX: 0.8,
      angularZ: 1.2,
      active: true,
      changed: true,
      directions: { forward: true, backward: false, left: true, right: false },
    });

    // Releasing A while holding W continues straight forward
    const r3 = ks.keyUp("a")!;
    expect(r3).toMatchObject({ linearX: 0.8, angularZ: 0, active: true });

    // Switching to W+D curves right
    const r4 = ks.keyDown("D")!;
    expect(r4).toMatchObject({ linearX: 0.8, angularZ: -1.2, active: true });

    // Releasing W leaves pure right turn
    const r5 = ks.keyUp("w")!;
    expect(r5).toMatchObject({ linearX: 0, angularZ: -1.2, active: true });

    // S+D reverses while turning right
    const r6 = ks.keyDown("ArrowDown")!;
    expect(r6).toMatchObject({ linearX: -0.6, angularZ: -1.2, active: true });

    // Opposing W+S cancels linear velocity
    const r7 = ks.keyDown("ArrowUp")!;
    expect(r7.linearX).toBe(0);
    expect(r7.angularZ).toBe(-1.2);

    // Clear (blur / Space) resets everything to (0, 0)
    const cleared = ks.clear();
    expect(cleared).toMatchObject({ linearX: 0, angularZ: 0, active: false, hadHeld: true });
    expect(computeTeleopTwist(new Set(["s", "a"]))).toMatchObject({
      linearX: -0.6,
      angularZ: 1.2,
    });
  });
});

describe("Hierarchical Entity Tree builder (SceneTree)", () => {
  test("builds World -> Model -> Link -> Visual/Sensor hierarchy, filters nav_goal overlays, and auto-expands search hits", () => {
    const structured: SceneTreeEntityInfo[] = [
      { id: 1, name: "warehouse_intralogistics", parent_id: 0, kind: "world" },
      { id: 2, name: "sun", parent_id: 1, kind: "light", light_type: "directional" },
      { id: 10, name: "dingo_d", parent_id: 1, kind: "model" },
      { id: 11, name: "base_link", parent_id: 10, kind: "link", model_id: 10 },
      { id: 12, name: "chassis_visual", parent_id: 11, kind: "visual", visual_id: 201 },
      { id: 13, name: "hokuyo_lidar", parent_id: 11, kind: "sensor", sensor_type: "gpu_lidar" },
      // GUI overlays that must be strictly excluded
      { id: 900, name: "nav_goal_beacon", parent_id: 1, kind: "model" },
      { id: 901, name: "nav_goal_orb", parent_id: 900, kind: "visual", visibility_flags: 1 },
    ];

    const roots = buildSceneHierarchy(structured, [
      {
        entityId: 10,
        visualId: 201,
        nodeId: 201,
        parentId: 0,
        name: "dingo_d::base_link::chassis_visual",
        isVisual: true,
        worldPose: [1.5, -2.0, 0.1, 0, 0, 0, 1],
      },
    ]);

    expect(roots).toHaveLength(1);
    const world = roots[0];
    expect(world.kind).toBe("world");
    expect(world.children.map((c) => c.name)).toEqual(["dingo_d", "sun"]);
    expect(JSON.stringify(roots)).not.toContain("nav_goal");

    const dingo = world.children[0];
    expect(dingo.selectableId).toBe(10);
    expect(dingo.worldPose).toEqual([1.5, -2.0, 0.1]);
    expect(dingo.children[0].name).toBe("base_link");
    expect(dingo.children[0].selectableId).toBe(201);
    expect(dingo.children[0].children.map((c) => c.name)).toEqual([
      "hokuyo_lidar",
      "chassis_visual",
    ]);

    const filtered = filterSceneTree(roots, "hokuyo");
    expect(filtered.matchedKeys.has("sensor:13")).toBe(true);
    expect(filtered.autoExpandedKeys.has("world:1")).toBe(true);
    expect(filtered.autoExpandedKeys.has("model:10")).toBe(true);
    expect(filtered.autoExpandedKeys.has("link:11")).toBe(true);
  });

  test("falls back to ::-scoped parsing and filters GUI overlays when structured entities are absent", () => {
    expect(isGuiOverlayEntity({ name: "nav_goal_outer_disc" })).toBe(true);
    expect(isGuiOverlayEntity({ name: "box", visibility_flags: 1 })).toBe(true);
    expect(isGuiOverlayEntity({ name: "dingo_d" })).toBe(false);

    const roots = buildSceneHierarchy(
      [],
      [
        {
          entityId: 5,
          visualId: 50,
          nodeId: 50,
          parentId: 0,
          name: "dingo_d::base_link::chassis",
          isVisual: true,
          worldPose: [0, 0, 0, 0, 0, 0, 1],
        },
        {
          entityId: 99,
          visualId: 99,
          nodeId: 99,
          parentId: 0,
          name: "nav_goal_beacon::nav_goal_orb",
          isVisual: true,
          worldPose: [0, 0, 0, 0, 0, 0, 1],
        },
      ],
      "warehouse",
    );

    expect(roots).toHaveLength(1);
    expect(roots[0].children).toHaveLength(1);
    expect(roots[0].children[0].name).toBe("dingo_d");
    expect(roots[0].children[0].children[0].name).toBe("base_link");
    expect(roots[0].children[0].children[0].children[0].name).toBe("chassis");
  });
});
