import {
  BevyWasmExports,
  BevyWasmScene,
  eulerRpyToQuat,
  ORBIT_MODE,
  parseCameraPoseParam,
  RENDERER_FEATURE,
} from "../../src/remote/index";

interface ListenerEntry {
  type: string;
  fn: (ev: any) => void;
}

class FakeElement {
  public id: string = "";
  public tabIndex: number = 0;
  public style: Record<string, string> = {};
  public clientWidth: number = 800;
  public clientHeight: number = 600;
  public children: FakeElement[] = [];
  public parentElement: FakeElement | null = null;
  public listeners: ListenerEntry[] = [];
  public download: string = "";
  public href: string = "";

  public get childElementCount(): number {
    return this.children.length;
  }

  public appendChild(child: FakeElement): FakeElement {
    child.parentElement = this;
    this.children.push(child);
    return child;
  }

  public removeChild(child: FakeElement): FakeElement {
    const idx = this.children.indexOf(child);
    if (idx >= 0) {
      this.children.splice(idx, 1);
    }
    child.parentElement = null;
    return child;
  }

  public addEventListener(type: string, fn: any): void {
    this.listeners.push({ type, fn });
  }

  public removeEventListener(type: string, fn: any): void {
    this.listeners = this.listeners.filter(
      (l) => !(l.type === type && l.fn === fn),
    );
  }

  public dispatch(type: string, event: any): void {
    for (const l of [...this.listeners]) {
      if (l.type === type) {
        l.fn(event);
      }
    }
  }

  public getBoundingClientRect(): {
    left: number;
    top: number;
    width: number;
    height: number;
  } {
    return {
      left: 0,
      top: 0,
      width: this.clientWidth,
      height: this.clientHeight,
    };
  }

  public setPointerCapture(_id: number): void {}
  public releasePointerCapture(_id: number): void {}
  public focus(): void {}
  public toDataURL(): string {
    return "data:image/png;base64,AAAA";
  }
  public click(): void {}
}

function createMockWasm(
  overrides: Partial<BevyWasmExports> = {},
): BevyWasmExports & { calls: Record<string, any[][]> } {
  const calls: Record<string, any[][]> = {};
  const record = (name: string, ...args: any[]) => {
    if (!calls[name]) calls[name] = [];
    calls[name].push(args);
  };

  const mock: BevyWasmExports & { calls: Record<string, any[][]> } = {
    calls,
    default: jest.fn(async () => {
      record("default");
    }),
    start_bevy_v2: jest.fn((...args: any[]) => {
      record("start_bevy_v2", ...args);
    }),
    set_quality_tier: jest.fn((tier: string) => {
      record("set_quality_tier", tier);
    }),
    set_feature: jest.fn((mask: number, values: number) => {
      record("set_feature", mask, values);
    }),
    set_exposure_ev: jest.fn((ev: number) => {
      record("set_exposure_ev", ev);
    }),
    set_ibl_intensity: jest.fn((lux: number) => {
      record("set_ibl_intensity", lux);
    }),
    reset_defaults: jest.fn(() => {
      record("reset_defaults");
    }),
    set_camera_pose: jest.fn((...args: any[]) => {
      record("set_camera_pose", ...args);
    }),
    orbit_pan_zoom: jest.fn((mode: number, dx: number, dy: number) => {
      record("orbit_pan_zoom", mode, dx, dy);
    }),
    reset_camera: jest.fn(() => {
      record("reset_camera");
    }),
    set_selected_entity: jest.fn((id: number) => {
      record("set_selected_entity", id);
    }),
    clear_selection: jest.fn(() => {
      record("clear_selection");
    }),
    set_force_arrow: jest.fn((...args: any[]) => {
      record("set_force_arrow", ...args);
    }),
    ray_pick: jest.fn((u: number, v: number) => {
      record("ray_pick", u, v);
      return JSON.stringify({
        hit: true,
        entity_id: 42,
        visual_id: 43,
        name: "box_link",
        hit_pos: [1.0, 2.0, 0.5],
        hit_normal: [0.0, 0.0, 1.0],
        distance: 4.5,
      });
    }),
    get_renderer_settings_json: jest.fn(() =>
      JSON.stringify({
        backend: "Bevy 0.20 WebGPU",
        tier: "medium",
        tier_code: 1,
        feature_flags:
          RENDERER_FEATURE.IBL |
          RENDERER_FEATURE.AGX |
          RENDERER_FEATURE.SHADOWS,
        supported_features:
          RENDERER_FEATURE.IBL |
          RENDERER_FEATURE.SSAO |
          RENDERER_FEATURE.BLOOM |
          RENDERER_FEATURE.AGX |
          RENDERER_FEATURE.SHADOWS |
          RENDERER_FEATURE.MSAA,
        exposure_ev: 9.7,
        ibl_intensity: 350.0,
        env_map_url: "/assets/r/0/studio.hdr",
        gi_enabled: false,
      }),
    ),
    get_live_stats_json: jest.fn(() =>
      JSON.stringify({
        fps: 60.2,
        frame_ms: 16.6,
        visual_count: 5,
        mesh_count: 5,
        light_count: 2,
        node_count: 8,
        ws_connected: true,
        backend: "Bevy 0.20 WebGPU",
        tier: "medium",
        width: 800,
        height: 600,
        deltas_received: 19,
      }),
    ),
    get_scene_entities_json: jest.fn(() =>
      JSON.stringify([
        {
          entity_id: 42,
          visual_id: 43,
          node_id: 43,
          parent_id: 1,
          name: "box_link",
          is_visual: true,
          world_pose: [1, 2, 0.5, 0, 0, 0, 1],
          aabb_min: [0.5, 1.5, 0],
          aabb_max: [1.5, 2.5, 1],
        },
      ]),
    ),
    unproject_drag_point: jest.fn(
      (u: number, v: number, ax: number, ay: number, az: number) =>
        JSON.stringify({
          ok: true,
          pos: [ax + (u - 0.5) * 4.0, ay, az + (0.5 - v) * 4.0],
        }),
    ),
    set_viewport_size: jest.fn((w: number, h: number) => {
      record("set_viewport_size", w, h);
    }),
    ...overrides,
  };

  return mock;
}

describe("BevyWasmScene", () => {
  let container: FakeElement;
  let resizeCallback: ((entries: any[]) => void) | null = null;
  let resizeDisconnected = false;

  beforeEach(() => {
    container = new FakeElement();
    container.id = "gz-scene";
    resizeCallback = null;
    resizeDisconnected = false;

    (global as any).document = {
      getElementById: (id: string) => (id === container.id ? container : null),
      createElement: (_tag: string) => new FakeElement(),
    };
    (global as any).ResizeObserver = class {
      constructor(cb: (entries: any[]) => void) {
        resizeCallback = cb;
      }
      observe(_el: any) {}
      disconnect() {
        resizeDisconnected = true;
      }
    };
  });

  afterEach(() => {
    delete (global as any).document;
    delete (global as any).ResizeObserver;
  });

  test("mounts canvas, tolerates winit control-flow unwind, and parses settings/stats/entities", async () => {
    const mockWasm = createMockWasm({
      start_bevy_v2: jest.fn(() => {
        throw new Error(
          "Using exceptions for control flow, don't mind me. This isn't actually an error!",
        );
      }),
    });

    let loadedUrl = "";
    const statuses: string[] = [];
    const scene = new BevyWasmScene({
      elementId: "gz-scene",
      remoteRenderUrl: "ws://127.0.0.1:8080/ws/render/v2/default",
      assetBaseUrl: "http://127.0.0.1:8080/",
      envMapUrl: "/assets/r/0/env.hdr",
      wasmPkgUrl: "/pkg/",
      quality: "high",
      onStatusChange: (s) => statuses.push(s),
      wasmModuleLoader: async (url) => {
        loadedUrl = url;
        return mockWasm;
      },
    });

    await scene.mount();

    expect(loadedUrl).toBe("/pkg/gz_bevy_renderer.js");
    expect(scene.isMounted()).toBe(true);
    expect(scene.getStatus()).toBe("ready");
    expect(statuses).toEqual(["connecting", "ready"]);
    expect(container.children).toHaveLength(1);
    expect(mockWasm.default).toHaveBeenCalledTimes(1);
    expect(mockWasm.start_bevy_v2).toHaveBeenCalledWith(
      expect.stringMatching(/^#gz-bevy-canvas-\d+$/),
      "ws://127.0.0.1:8080/ws/render/v2/default",
      "http://127.0.0.1:8080",
      "/assets/r/0/env.hdr",
      "high",
    );

    // ResizeObserver propagation
    resizeCallback?.([{ contentRect: { width: 1280, height: 720 } }]);
    expect(mockWasm.set_viewport_size).toHaveBeenCalledWith(1280, 720);

    // Settings, stats, and entities parsing
    const settings = scene.getRendererSettings();
    expect(settings).not.toBeNull();
    expect(settings!.tier).toBe("medium");
    expect(settings!.ibl).toBe(true);
    expect(settings!.shadows).toBe(true);
    expect(settings!.agx).toBe(true);
    expect(settings!.bloom).toBe(false);
    expect(settings!.exposureEv).toBeCloseTo(9.7);

    const stats = scene.getLiveStats();
    expect(stats).not.toBeNull();
    expect(stats!.fps).toBeCloseTo(60.2);
    expect(stats!.visualCount).toBe(5);
    expect(stats!.wsConnected).toBe(true);
    expect(stats!.deltasReceived).toBe(19);

    const entities = scene.getSceneEntities();
    expect(entities).toHaveLength(1);
    expect(entities[0].name).toBe("box_link");
    expect(entities[0].entityId).toBe(42);

    // Control wrappers
    scene.setQualityTier("ultra");
    scene.setFeatureEnabled(RENDERER_FEATURE.BLOOM, true);
    scene.setExposureEv(10.5);
    scene.setIblIntensity(500);
    scene.resetDefaults();
    expect(mockWasm.set_quality_tier).toHaveBeenCalledWith("ultra");
    expect(mockWasm.set_feature).toHaveBeenCalledWith(
      RENDERER_FEATURE.BLOOM,
      RENDERER_FEATURE.BLOOM,
    );
    expect(mockWasm.set_exposure_ev).toHaveBeenCalledWith(10.5);
    expect(mockWasm.set_ibl_intensity).toHaveBeenCalledWith(500);
    expect(mockWasm.reset_defaults).toHaveBeenCalledTimes(1);

    // Cleanup
    scene.destroy();
    expect(resizeDisconnected).toBe(true);
    expect(container.children).toHaveLength(0);
    expect(scene.isMounted()).toBe(false);
    expect(scene.getStatus()).toBe("disconnected");
  });

  test("wires orbit/pan/zoom, click ray-pick selection, and MouseDrag wrench publishing", async () => {
    const mockWasm = createMockWasm();
    const fetchCalls: Array<{ url: string; body: any }> = [];
    const mockFetch = jest.fn(async (url: any, init?: any) => {
      fetchCalls.push({
        url: String(url),
        body: init?.body ? JSON.parse(init.body) : null,
      });
      return { ok: true, json: async () => ({ world: "shapes", session: "default" }) } as any;
    });

    const selectedEvents: any[] = [];
    const scene = new BevyWasmScene({
      elementId: "gz-scene",
      assetBaseUrl: "http://127.0.0.1:8080",
      worldName: "shapes",
      dragStiffness: 50,
      maxDragForce: 100,
      wrenchThrottleMs: 0,
      fetchFn: mockFetch as any,
      onSelect: (p) => selectedEvents.push(p),
      wasmModuleLoader: async () => mockWasm,
    });

    await scene.mount();
    const canvas = scene.getCanvas() as unknown as FakeElement;

    // 1. Left drag -> orbit
    canvas.dispatch("pointerdown", {
      pointerId: 1,
      button: 0,
      clientX: 100,
      clientY: 100,
      shiftKey: false,
      altKey: false,
      ctrlKey: false,
    });
    canvas.dispatch("pointermove", {
      pointerId: 1,
      clientX: 120,
      clientY: 115,
    });
    canvas.dispatch("pointerup", {
      pointerId: 1,
      button: 0,
      clientX: 120,
      clientY: 115,
    });
    expect(mockWasm.orbit_pan_zoom).toHaveBeenCalledWith(
      ORBIT_MODE.ORBIT,
      20,
      15,
    );

    // 2. Shift+Left drag -> pan
    canvas.dispatch("pointerdown", {
      pointerId: 2,
      button: 0,
      clientX: 200,
      clientY: 200,
      shiftKey: true,
      altKey: false,
      ctrlKey: false,
    });
    canvas.dispatch("pointermove", {
      pointerId: 2,
      clientX: 210,
      clientY: 190,
    });
    canvas.dispatch("pointerup", {
      pointerId: 2,
      button: 0,
      clientX: 210,
      clientY: 190,
    });
    expect(mockWasm.orbit_pan_zoom).toHaveBeenCalledWith(
      ORBIT_MODE.PAN,
      10,
      -10,
    );

    // 3. Wheel -> zoom
    const wheelPrevent = jest.fn();
    canvas.dispatch("wheel", {
      deltaX: 0,
      deltaY: -120,
      preventDefault: wheelPrevent,
    });
    expect(wheelPrevent).toHaveBeenCalled();
    expect(mockWasm.orbit_pan_zoom).toHaveBeenCalledWith(
      ORBIT_MODE.ZOOM,
      0,
      -120,
    );

    // 4. Short left click -> ray_pick & set_selected_entity (plain number)
    canvas.dispatch("pointerdown", {
      pointerId: 3,
      button: 0,
      clientX: 400,
      clientY: 300,
      shiftKey: false,
      altKey: false,
      ctrlKey: false,
    });
    canvas.dispatch("pointerup", {
      pointerId: 3,
      button: 0,
      clientX: 401,
      clientY: 301,
    });
    expect(mockWasm.ray_pick).toHaveBeenCalledWith(
      expect.closeTo(401 / 800, 4),
      expect.closeTo(301 / 600, 4),
    );
    expect(mockWasm.set_selected_entity).toHaveBeenCalledWith(42);
    expect(scene.getSelectedEntityId()).toBe(42);
    expect(selectedEvents[selectedEvents.length - 1]?.name).toBe("box_link");

    // 5. MouseDrag mode -> force arrow + clamped wrench POST + clear on release
    scene.setInteractionMode("drag");
    canvas.dispatch("pointerdown", {
      pointerId: 4,
      button: 0,
      clientX: 400,
      clientY: 300,
      shiftKey: false,
      altKey: false,
      ctrlKey: false,
    });
    canvas.dispatch("pointermove", {
      pointerId: 4,
      clientX: 800, // u = 1.0 -> dx = +2.0m -> unclamped force 100N
      clientY: 300,
    });
    expect(mockWasm.set_force_arrow).toHaveBeenCalledWith(
      true,
      1.0,
      2.0,
      0.5,
      3.0,
      2.0,
      0.5,
    );
    expect(fetchCalls.some((c) => c.url === "http://127.0.0.1:8080/api/wrench")).toBe(true);
    const wrenchPost = fetchCalls.find((c) => c.url.endsWith("/api/wrench"))!;
    expect(wrenchPost.body.entity_id).toBe(42);
    expect(wrenchPost.body.world).toBe("shapes");
    expect(wrenchPost.body.force[0]).toBeCloseTo(100.0);

    canvas.dispatch("pointerup", {
      pointerId: 4,
      button: 0,
      clientX: 800,
      clientY: 300,
    });
    expect(mockWasm.set_force_arrow).toHaveBeenLastCalledWith(
      false,
      0,
      0,
      0,
      0,
      0,
      0,
    );
    expect(
      fetchCalls.some((c) => c.url === "http://127.0.0.1:8080/api/wrench/clear"),
    ).toBe(true);

    // 6. World control & Bridge Info
    const info = await scene.fetchBridgeInfo();
    expect(info?.world).toBe("shapes");
    const ok = await scene.sendWorldControl({ pause: true });
    expect(ok).toBe(true);
    expect(
      fetchCalls.some((c) => c.url.endsWith("/api/world/control")),
    ).toBe(true);

    scene.destroy();
  });

  test("Alt+Drag updates force arrow from moving entity world pose", async () => {
    let entityX = 1.0;
    const mockWasm = createMockWasm({
      get_scene_entities_json: jest.fn(() =>
        JSON.stringify([
          {
            entity_id: 42,
            visual_id: 43,
            node_id: 43,
            parent_id: 1,
            name: "box_link",
            is_visual: true,
            world_pose: [entityX, 2.0, 0.5, 0, 0, 0, 1],
          },
        ]),
      ),
    });
    const wrenches: any[] = [];
    const scene = new BevyWasmScene({
      elementId: "gz-scene",
      dragStiffness: 50,
      maxDragForce: 500,
      wrenchThrottleMs: 0,
      onWrench: (w) => wrenches.push(w),
      wasmModuleLoader: async () => mockWasm,
    });

    await scene.mount();
    const canvas = scene.getCanvas() as unknown as FakeElement;

    // Alt+Left-drag works directly in default orbit mode
    canvas.dispatch("pointerdown", {
      pointerId: 9,
      button: 0,
      clientX: 400,
      clientY: 300,
      shiftKey: false,
      altKey: true,
      ctrlKey: false,
    });
    // Target at u=1.0 -> x = 1.0 + 2.0 = 3.0; entity still at x=1.0 -> fx = 100N
    canvas.dispatch("pointermove", { pointerId: 9, clientX: 800, clientY: 300 });
    expect(wrenches[wrenches.length - 1].force[0]).toBeCloseTo(100.0);

    // Entity moves halfway toward target (x = 2.0) -> spring force drops to 50N
    entityX = 2.0;
    canvas.dispatch("pointermove", { pointerId: 9, clientX: 800, clientY: 300 });
    expect(wrenches[wrenches.length - 1].force[0]).toBeCloseTo(50.0);
    expect(mockWasm.set_force_arrow).toHaveBeenLastCalledWith(
      true,
      2.0,
      2.0,
      0.5,
      3.0,
      2.0,
      0.5,
    );

    canvas.dispatch("pointerup", { pointerId: 9, button: 0, clientX: 800, clientY: 300 });
    scene.destroy();
  });
});

describe("Camera pose query param parsing (RPY -> quaternion)", () => {
  test("converts Gazebo Z-up RPY to unit quaternion matching +X forward", () => {
    const pose = parseCameraPoseParam("7.4 -9.2 4.55 0.0 0.21 2.22");
    expect(pose).not.toBeNull();
    const [px, py, pz, qx, qy, qz, qw] = pose!;
    expect([px, py, pz]).toEqual([7.4, -9.2, 4.55]);
    expect(Math.hypot(qx, qy, qz, qw)).toBeCloseTo(1.0, 6);

    // Rotate Gazebo +X forward vector by quaternion: expect (-0.591, +0.779, -0.208)
    const fx = 1 - 2 * (qy * qy + qz * qz);
    const fy = 2 * (qx * qy + qw * qz);
    const fz = 2 * (qx * qz - qw * qy);
    expect(fx).toBeCloseTo(Math.cos(0.21) * Math.cos(2.22), 5);
    expect(fy).toBeCloseTo(Math.cos(0.21) * Math.sin(2.22), 5);
    expect(fz).toBeCloseTo(-Math.sin(0.21), 5);
  });

  test("parses 7-tuple quaternion poses and rejects malformed input", () => {
    const q = eulerRpyToQuat(0, 0, Math.PI / 2);
    expect(q[2]).toBeCloseTo(Math.SQRT1_2, 5);
    expect(q[3]).toBeCloseTo(Math.SQRT1_2, 5);

    const pose7 = parseCameraPoseParam("1,2,3, 0,0,0,2");
    expect(pose7).toEqual([1, 2, 3, 0, 0, 0, 1]);
    expect(parseCameraPoseParam("")).toBeNull();
    expect(parseCameraPoseParam("1 2 3")).toBeNull();
    expect(parseCameraPoseParam("1 2 NaN 0 0 0")).toBeNull();
  });
});
