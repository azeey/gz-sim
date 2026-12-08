import {
  BevyWasmExports,
  createSabControl,
  createSabSensorPool,
  FilamentWasmScene,
  MessagePortLike,
  RENDERER_FEATURE,
  SERVERLESS_WORLD_PRESETS,
  ServerlessGazebo,
  WorkerLike,
} from "../../src/remote/index";

class FakeElement {
  public id = "gz-scene";
  public tabIndex = 0;
  public width = 0;
  public height = 0;
  public style: Record<string, string> = {};
  public clientWidth = 960;
  public clientHeight = 540;
  public children: FakeElement[] = [];
  public parentElement: FakeElement | null = null;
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
  public addEventListener() {}
  public removeEventListener() {}
  public getBoundingClientRect() {
    return { left: 0, top: 0, width: this.clientWidth, height: this.clientHeight };
  }
}

class FakeMessagePort implements MessagePortLike {
  public peer: FakeMessagePort | null = null;
  public onmessage: ((ev: any) => any) | null = null;
  public sent: any[] = [];
  public postMessage(msg: any): void {
    this.sent.push(msg);
    if (this.peer?.onmessage) {
      this.peer.onmessage({ data: msg });
    }
  }
  public start(): void {}
  public close(): void {}
}

function createFakeChannel() {
  const port1 = new FakeMessagePort();
  const port2 = new FakeMessagePort();
  port1.peer = port2;
  port2.peer = port1;
  return { port1, port2 };
}

function createMockFilamentApi(): BevyWasmExports {
  return {
    default: jest.fn(async (_opts?: any) => ({})),
    start_filament_v2: jest.fn(),
    start_filament_v2_sab: jest.fn(),
    set_env_map: jest.fn(),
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
    set_viewport_size: jest.fn(),
    ray_pick: jest.fn(() => JSON.stringify({ hit: false })),
    get_renderer_settings_json: jest.fn(() =>
      JSON.stringify({
        backend: "Filament (WebGL2)",
        tier: "high",
        tier_code: 2,
        feature_flags:
          RENDERER_FEATURE.IBL |
          RENDERER_FEATURE.SHADOWS |
          RENDERER_FEATURE.AGX |
          RENDERER_FEATURE.MSAA,
        supported_features:
          RENDERER_FEATURE.IBL |
          RENDERER_FEATURE.SSAO |
          RENDERER_FEATURE.BLOOM |
          RENDERER_FEATURE.AGX |
          RENDERER_FEATURE.SHADOWS |
          RENDERER_FEATURE.MSAA |
          RENDERER_FEATURE.EXPOSURE |
          RENDERER_FEATURE.IBL_INTENSITY |
          RENDERER_FEATURE.QUALITY_TIERS,
        exposure_ev: 9.7,
        ibl_intensity: 1000,
        env_map_url: "/assets/resolve?uri=brown_photostudio_02_2k.hdr",
        gi_enabled: false,
      }),
    ),
    get_live_stats_json: jest.fn(() =>
      JSON.stringify({
        fps: 60.0,
        frame_ms: 16.6,
        visual_count: 14,
        mesh_count: 18,
        light_count: 2,
        node_count: 20,
        ws_connected: true,
        backend: "Filament (WebGL2)",
        tier: "high",
        width: 960,
        height: 540,
        deltas_received: 35,
      }),
    ),
    get_sensor_stats_json: jest.fn(() =>
      JSON.stringify({
        rgb_frames: 42,
        depth_frames: 42,
        lidar_frames: 15,
      }),
    ),
    get_scene_entities_json: jest.fn(() =>
      JSON.stringify([
        {
          entity_id: 10,
          visual_id: 11,
          node_id: 11,
          parent_id: 1,
          name: "helmet_visual",
          is_visual: true,
          world_pose: [0, 0, 0.5, 0, 0, 0, 1],
        },
      ]),
    ),
  };
}

describe("FilamentWasmScene & SceneManager filament-wasm backend", () => {
  let container: FakeElement;
  let resizeCallback: ((entries: any[]) => void) | null = null;

  beforeEach(() => {
    container = new FakeElement();
    resizeCallback = null;
    (global as any).document = {
      getElementById: (id: string) => (id === "gz-scene" ? container : null),
      createElement: () => new FakeElement(),
    };
    (global as any).window = {
      devicePixelRatio: 2,
      location: { protocol: "http:", host: "127.0.0.1:8080", origin: "http://127.0.0.1:8080", href: "http://127.0.0.1:8080/" },
    };
    (global as any).ResizeObserver = class {
      constructor(cb: (entries: any[]) => void) {
        resizeCallback = cb;
      }
      observe() {}
      disconnect() {}
    };
  });

  afterEach(() => {
    delete (global as any).document;
    delete (global as any).window;
    delete (global as any).ResizeObserver;
  });

  test("mounts Filament wrapper-style ES module in SAB mode with DPR canvas sizing and sensor stats", async () => {
    const mockApi = createMockFilamentApi();
    const sabControl = createSabControl(8192);
    const sabSensorPool = createSabSensorPool(8192);
    let loadedUrl = "";

    const scene = new FilamentWasmScene({
      elementId: "gz-scene",
      sabControl,
      sabSensorPool,
      assetBaseUrl: "http://127.0.0.1:8080",
      envMapUrl: "/assets/resolve?uri=brown_photostudio_02_2k.hdr",
      quality: "high",
      wasmModuleLoader: async (url) => {
        loadedUrl = url;
        return mockApi;
      },
    });

    await scene.mount();

    expect(loadedUrl).toBe("/filament_pkg/gz_filament_renderer.js");
    expect(scene.getRendererKind()).toBe("filament");
    expect(scene.isMounted()).toBe(true);
    expect(scene.getStatus()).toBe("ready");

    const canvas = scene.getCanvas() as unknown as FakeElement;
    expect(canvas.id).toMatch(/^gz-filament-canvas-\d+$/);
    // Retina DPR=2 is capped to 1.5x (960*1.5=1440, 540*1.5=810) to cut GPU fragment load by 44%
    expect(canvas.width).toBe(1440);
    expect(canvas.height).toBe(810);

    expect(mockApi.default).toHaveBeenCalledWith(
      expect.objectContaining({
        canvas,
        locateFile: expect.any(Function),
      }),
    );
    const initOpts = (mockApi.default as jest.Mock).mock.calls[0][0];
    expect(initOpts.locateFile("gz_filament_renderer.wasm")).toBe(
      "/filament_pkg/gz_filament_renderer.wasm",
    );

    expect(mockApi.start_filament_v2_sab).toHaveBeenCalledWith(
      `#${canvas.id}`,
      sabControl,
      sabSensorPool,
      "http://127.0.0.1:8080",
      "/assets/resolve?uri=brown_photostudio_02_2k.hdr",
      "high",
    );

    // ResizeObserver scales by capped DPR (1.5x) for WebGL2 drawing buffer
    resizeCallback?.([{ contentRect: { width: 640, height: 360 } }]);
    expect(canvas.width).toBe(960);
    expect(canvas.height).toBe(540);
    expect(mockApi.set_viewport_size).toHaveBeenCalledWith(960, 540);

    expect(scene.getRendererSettings()?.backend).toBe("Filament (WebGL2)");
    expect(scene.getLiveStats()?.backend).toBe("Filament (WebGL2)");
    expect(scene.getSensorStats()).toEqual({
      rgb_frames: 42,
      depth_frames: 42,
      lidar_frames: 15,
    });

    scene.setEnvMap("/assets/resolve?uri=studio.hdr");
    expect(mockApi.set_env_map).toHaveBeenCalledWith("/assets/resolve?uri=studio.hdr");

    scene.destroy();
  });

  test("supports raw Emscripten -sMODULARIZE=1 -sEXPORT_ES6=1 factory modules", async () => {
    const innerInstance = createMockFilamentApi();
    delete innerInstance.default;
    const rawFactoryMod = {
      default: jest.fn(async (_opts: any) => innerInstance),
    } as unknown as BevyWasmExports;

    const sabControl = createSabControl(8192);
    const sabSensorPool = createSabSensorPool(8192);

    const scene = new FilamentWasmScene({
      elementId: "gz-scene",
      sabControl,
      sabSensorPool,
      wasmModuleLoader: async () => rawFactoryMod,
    });

    await scene.mount();
    expect(rawFactoryMod.default).toHaveBeenCalledTimes(1);
    expect(innerInstance.start_filament_v2_sab).toHaveBeenCalledTimes(1);
    expect(scene.getLiveStats()?.backend).toBe("Filament (WebGL2)");
    scene.destroy();
  });

  test("ServerlessGazebo boots Filament WebGL2 renderer and updates env map on hot world switch", async () => {
    const mockApi = createMockFilamentApi();
    const { port1, port2 } = createFakeChannel();
    const fakeWorker: WorkerLike = {
      onmessage: null,
      onerror: null,
      postMessage: jest.fn(),
      terminate: jest.fn(),
    };
    let loadedUrl = "";

    const app = new ServerlessGazebo({
      renderer: "filament",
      elementId: "gz-scene",
      worldName: "shapes",
      sdfXml: `<sdf version="1.9"><world name="shapes"/></sdf>`,
      sabControlBytes: 8192,
      sabSensorPoolBytes: 8192,
      wasmModuleLoader: async (url) => {
        loadedUrl = url;
        return mockApi;
      },
      workerFactory: () => fakeWorker,
      channelFactory: () => ({ port1, port2 }),
      fetchFn: jest.fn(async () => ({
        ok: true,
        text: async () => `<sdf version="1.9"><world name="damaged_helmet"/></sdf>`,
      })) as any,
    });

    await app.boot();
    expect(loadedUrl).toBe("/filament_pkg/gz_filament_renderer.js");
    expect(app.getRendererKind()).toBe("filament");
    expect(mockApi.start_filament_v2_sab).toHaveBeenCalledTimes(1);
    expect(app.getSensorStats()?.lidar_frames).toBe(15);

    await app.loadWorld("damaged_helmet");
    expect(mockApi.set_env_map).toHaveBeenCalledWith(
      "/assets/resolve?uri=brown_photostudio_02_2k.hdr",
    );
    expect(
      port1.sent.some(
        (m) => m.type === "load_world" && m.worldName === "damaged_helmet",
      ),
    ).toBe(true);

    // Hot-switch to Warehouse Intralogistics preset (487k tris + warehouse_probe.hdr @ 450 lux)
    expect(SERVERLESS_WORLD_PRESETS.warehouse.worldName).toBe(
      "warehouse_intralogistics",
    );
    expect(SERVERLESS_WORLD_PRESETS.warehouse.hasSensors).toBe(true);
    expect(SERVERLESS_WORLD_PRESETS.warehouse.hasDiffDrive).toBe(true);
    await app.loadWorld("warehouse");
    expect(mockApi.set_env_map).toHaveBeenLastCalledWith(
      "/assets/resolve?uri=warehouse_probe.hdr",
    );
    expect(mockApi.set_ibl_intensity).toHaveBeenLastCalledWith(450);
    expect(mockApi.set_exposure_ev).toHaveBeenLastCalledWith(9.7);
    expect(
      port1.sent.some(
        (m) =>
          m.type === "load_world" && m.worldName === "warehouse_intralogistics",
      ),
    ).toBe(true);

    app.destroy();
    expect(fakeWorker.terminate).toHaveBeenCalledTimes(1);
  });
});
