import * as cp from "child_process";
import * as fs from "fs";
import * as path from "path";
import {
  BevyWasmScene,
  cameraRayFromUv,
  computeRotateDragQuat,
  computeTranslateDragPos,
  ConsoleLogStore,
  eulerRpyToQuat,
  extractStlGazeboAabb,
  GIZMO_AXIS,
  GIZMO_MODE,
  hitTestRotateGizmo,
  hitTestTranslateGizmo,
  inferLogSource,
  loadFuelWorld,
  loadZippedWorld,
  MAX_COLLISION_MESH_BYTES,
  MessagePortTransport,
  parseFuelUri,
  quatToEulerRpy,
  stripXmlComments,
} from "../../src/remote/index";

/** Builds a minimal uncompressed (Store method 0) ZIP archive from entries. */
function makeStoreZip(entries: Array<{ name: string; data: Uint8Array }>): Uint8Array {
  const localChunks: Buffer[] = [];
  const cdChunks: Buffer[] = [];
  let offset = 0;

  for (const e of entries) {
    const nameBuf = Buffer.from(e.name, "utf8");
    const dataBuf = Buffer.from(e.data);
    const lfh = Buffer.alloc(30);
    lfh.writeUInt32LE(0x04034b50, 0);
    lfh.writeUInt16LE(20, 4);
    lfh.writeUInt16LE(0, 8);
    lfh.writeUInt32LE(dataBuf.length, 18);
    lfh.writeUInt32LE(dataBuf.length, 22);
    lfh.writeUInt16LE(nameBuf.length, 26);
    localChunks.push(lfh, nameBuf, dataBuf);

    const cdh = Buffer.alloc(46);
    cdh.writeUInt32LE(0x02014b50, 0);
    cdh.writeUInt16LE(20, 4);
    cdh.writeUInt16LE(20, 6);
    cdh.writeUInt16LE(0, 10);
    cdh.writeUInt32LE(dataBuf.length, 20);
    cdh.writeUInt32LE(dataBuf.length, 24);
    cdh.writeUInt16LE(nameBuf.length, 28);
    cdh.writeUInt32LE(offset, 42);
    cdChunks.push(cdh, nameBuf);

    offset += 30 + nameBuf.length + dataBuf.length;
  }

  const cdBuf = Buffer.concat(cdChunks);
  const eocd = Buffer.alloc(22);
  eocd.writeUInt32LE(0x06054b50, 0);
  eocd.writeUInt16LE(entries.length, 8);
  eocd.writeUInt16LE(entries.length, 10);
  eocd.writeUInt32LE(cdBuf.length, 12);
  eocd.writeUInt32LE(offset, 16);

  const out = Buffer.concat([...localChunks, cdBuf, eocd]);
  return new Uint8Array(out.buffer, out.byteOffset, out.byteLength);
}

/** Builds a binary STL containing `triCount` valid triangles spanning `[min, max]`. */
function makeBinaryStl(triCount: number): Uint8Array {
  const buf = Buffer.alloc(84 + triCount * 50);
  buf.write("gzweb-test-stl", 0, "ascii");
  buf.writeUInt32LE(triCount, 80);
  for (let i = 0; i < triCount; i++) {
    const off = 84 + i * 50;
    buf.writeFloatLE(0, off);
    buf.writeFloatLE(0, off + 4);
    buf.writeFloatLE(1, off + 8);
    // v0 = (-0.1, -0.2, 0.0)
    buf.writeFloatLE(-0.1, off + 12);
    buf.writeFloatLE(-0.2, off + 16);
    buf.writeFloatLE(0.0, off + 20);
    // v1 = (0.3, -0.2, 0.0)
    buf.writeFloatLE(0.3, off + 24);
    buf.writeFloatLE(-0.2, off + 28);
    buf.writeFloatLE(0.0, off + 32);
    // v2 = (0.3, 0.4, 0.5)
    buf.writeFloatLE(0.3, off + 36);
    buf.writeFloatLE(0.4, off + 40);
    buf.writeFloatLE(0.5, off + 44);
  }
  return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
}

describe("TransformGizmo math & BevyWasmScene integration", () => {
  test("quatToEulerRpy round-trips eulerRpyToQuat accurately", () => {
    const cases: Array<[number, number, number]> = [
      [0, 0, 0],
      [0.35, -0.25, 1.2],
      [-0.6, 0.4, -2.1],
    ];
    for (const [r, p, y] of cases) {
      const q = eulerRpyToQuat(r, p, y);
      const [rr, pp, yy] = quatToEulerRpy(q);
      expect(rr).toBeCloseTo(r, 5);
      expect(pp).toBeCloseTo(p, 5);
      expect(yy).toBeCloseTo(y, 5);
    }
  });

  test("hitTestTranslateGizmo hits X, Y, Z axes and center XY handle accurately", () => {
    const origin: [number, number, number] = [0, 0, 1];
    const scale = 1.0;

    // Ray aiming at center handle
    expect(
      hitTestTranslateGizmo({ origin: [3, 0, 1], dir: [-1, 0, 0] }, origin, scale),
    ).toBe(GIZMO_AXIS.XY);

    // Ray aiming at +X arrow midpoint (0.6, 0, 1) from (0.6, -3, 1)
    expect(
      hitTestTranslateGizmo({ origin: [0.6, -3, 1], dir: [0, 1, 0] }, origin, scale),
    ).toBe(GIZMO_AXIS.X);

    // Ray aiming at +Y arrow midpoint (0, 0.6, 1) from (3, 0.6, 1)
    expect(
      hitTestTranslateGizmo({ origin: [3, 0.6, 1], dir: [-1, 0, 0] }, origin, scale),
    ).toBe(GIZMO_AXIS.Y);

    // Ray aiming at +Z arrow midpoint (0, 0, 1.6) from (3, 0, 1.6)
    expect(
      hitTestTranslateGizmo({ origin: [3, 0, 1.6], dir: [-1, 0, 0] }, origin, scale),
    ).toBe(GIZMO_AXIS.Z);

    // Ray missing far away
    expect(
      hitTestTranslateGizmo({ origin: [3, 5, 5], dir: [-1, 0, 0] }, origin, scale),
    ).toBe(GIZMO_AXIS.NONE);
  });

  test("hitTestRotateGizmo hits X, Y, Z rings accurately", () => {
    const origin: [number, number, number] = [0, 0, 1];
    const scale = 1.0;

    // Z-ring lies in XY plane z=1 at radius 1 -> hit at (1, 0, 1) from above
    expect(
      hitTestRotateGizmo({ origin: [1, 0, 5], dir: [0, 0, -1] }, origin, scale),
    ).toBe(GIZMO_AXIS.Z);

    // X-ring lies in YZ plane x=0 at radius 1 -> hit at (0, 1, 1) from +X
    expect(
      hitTestRotateGizmo({ origin: [5, 1, 1], dir: [-1, 0, 0] }, origin, scale),
    ).toBe(GIZMO_AXIS.X);

    // Y-ring lies in XZ plane y=0 at radius 1 -> hit at (0, 0, 2) from +Y
    expect(
      hitTestRotateGizmo({ origin: [0, 5, 2], dir: [0, -1, 0] }, origin, scale),
    ).toBe(GIZMO_AXIS.Y);
  });

  test("computeTranslateDragPos translates & snaps cleanly on axis and XY plane", () => {
    const startPos: [number, number, number] = [1, 2, 0.5];
    const startRay = { origin: [1.4, -4, 0.5] as [number, number, number], dir: [0, 1, 0] as [number, number, number] };
    const nextRay = { origin: [2.03, -4, 0.5] as [number, number, number], dir: [0, 1, 0] as [number, number, number] };

    const free = computeTranslateDragPos(nextRay, startRay, startPos, GIZMO_AXIS.X, 0);
    expect(free[0]).toBeCloseTo(1.63, 4);
    expect(free[1]).toBeCloseTo(2, 4);
    expect(free[2]).toBeCloseTo(0.5, 4);

    const snapped = computeTranslateDragPos(nextRay, startRay, startPos, GIZMO_AXIS.X, 0.25);
    expect(snapped[0]).toBeCloseTo(1.75, 4);

    // XY plane drag from above
    const xyStart = { origin: [1, 2, 5] as [number, number, number], dir: [0, 0, -1] as [number, number, number] };
    const xyNext = { origin: [2.1, 2.6, 5] as [number, number, number], dir: [0, 0, -1] as [number, number, number] };
    const xyPos = computeTranslateDragPos(xyNext, xyStart, startPos, GIZMO_AXIS.XY, 0.25);
    expect(xyPos[0]).toBeCloseTo(2.0, 4);
    expect(xyPos[1]).toBeCloseTo(2.5, 4);
    expect(xyPos[2]).toBeCloseTo(0.5, 4);
  });

  test("computeRotateDragQuat rotates & snaps cleanly around Z axis", () => {
    const origin: [number, number, number] = [0, 0, 0];
    const startQuat: [number, number, number, number] = [0, 0, 0, 1];
    // Start point on ring at angle 0 -> (1, 0, 0); end point at ~50 deg
    const startRay = { origin: [1, 0, 5] as [number, number, number], dir: [0, 0, -1] as [number, number, number] };
    const rad50 = (50 * Math.PI) / 180;
    const nextRay = {
      origin: [Math.cos(rad50), Math.sin(rad50), 5] as [number, number, number],
      dir: [0, 0, -1] as [number, number, number],
    };

    const qFree = computeRotateDragQuat(nextRay, startRay, origin, startQuat, GIZMO_AXIS.Z, 0);
    const [, , yawFree] = quatToEulerRpy(qFree);
    expect((yawFree * 180) / Math.PI).toBeCloseTo(50, 2);

    const qSnap = computeRotateDragQuat(
      nextRay,
      startRay,
      origin,
      startQuat,
      GIZMO_AXIS.Z,
      Math.PI / 12, // 15 deg
    );
    const [, , yawSnap] = quatToEulerRpy(qSnap);
    expect((yawSnap * 180) / Math.PI).toBeCloseTo(45, 2);
  });

  test("cameraRayFromUv aims forward along camera +X at center (0.5, 0.5)", () => {
    const ray = cameraRayFromUv(
      { pos: [-5, 0, 2], quat: [0, 0, 0, 1], hfovRad: 1.0472, aspect: 1.6, width: 1280, height: 800 },
      0.5,
      0.5,
    );
    expect(ray.origin).toEqual([-5, 0, 2]);
    expect(ray.dir[0]).toBeCloseTo(1, 5);
    expect(ray.dir[1]).toBeCloseTo(0, 5);
    expect(ray.dir[2]).toBeCloseTo(0, 5);
  });

  test("BevyWasmScene syncs transform gizmo & sends /world/<w>/set_pose", async () => {
    const gizmoCalls: any[] = [];
    const reqCalls: any[] = [];
    const mockTransport = {
      isMessagePortMode: () => true,
      getWorld: () => "shapes",
      requestService: (service: string, msgType: string, data: any) => {
        reqCalls.push({ service, msgType, data });
      },
    };
    const mockWasm: any = {
      start_bevy_v2: jest.fn(),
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
      set_transform_gizmo: (...args: any[]) => gizmoCalls.push(args),
      get_entity_pose_json: (id: number) =>
        JSON.stringify({
          found: id === 7,
          entity_id: 7,
          name: "box",
          pos: [1, 2, 0.5],
          quat: [0, 0, 0, 1],
          aabb_min: [0.5, 1.5, 0],
          aabb_max: [1.5, 2.5, 1],
          radius: 0.866,
        }),
      get_camera_pose_json: () =>
        JSON.stringify({ pos: [5, -5, 3], quat: [0, 0, 0, 1], hfov_rad: 1.0472, aspect: 1.6, width: 1280, height: 800 }),
      ray_pick: () => JSON.stringify({ hit: false }),
      get_renderer_settings_json: () => "{}",
      get_live_stats_json: () => "{}",
    };

    const fakeCanvas: any = {
      id: "",
      style: {},
      clientWidth: 1280,
      clientHeight: 800,
      addEventListener: jest.fn(),
      removeEventListener: jest.fn(),
      getBoundingClientRect: () => ({ left: 0, top: 0, width: 1280, height: 800 }),
      parentElement: null,
    };
    const fakeContainer: any = {
      clientWidth: 1280,
      clientHeight: 800,
      appendChild: (c: any) => {
        c.parentElement = fakeContainer;
      },
      removeChild: jest.fn(),
    };
    const prevDoc = (globalThis as any).document;
    (globalThis as any).document = {
      createElement: () => fakeCanvas,
    };
    try {
      const scene = new BevyWasmScene({
        container: fakeContainer,
        worldName: "shapes",
        transport: mockTransport,
        wasmModuleLoader: async () => mockWasm,
      });
      await scene.mount();

      scene.setSelectedEntity(7);
      scene.setInteractionMode("translate");
      expect(gizmoCalls.length).toBeGreaterThan(0);
      const lastTranslate = gizmoCalls[gizmoCalls.length - 1];
      expect(lastTranslate[0]).toBe(GIZMO_MODE.TRANSLATE);
      expect(lastTranslate[1]).toBe(true);
      expect(lastTranslate[2]).toBeCloseTo(1);
      expect(lastTranslate[3]).toBeCloseTo(2);
      expect(lastTranslate[4]).toBeCloseTo(0.5);

      scene.setInteractionMode("rotate");
      expect(gizmoCalls[gizmoCalls.length - 1][0]).toBe(GIZMO_MODE.ROTATE);

      await scene.setEntityPose(7, "box", [2, 3, 1], [0, 0, 0.7071, 0.7071]);
      expect(reqCalls).toHaveLength(1);
      expect(reqCalls[0].service).toBe("/world/shapes/set_pose");
      expect(reqCalls[0].data.id).toBe(7);
      expect(reqCalls[0].data.position).toEqual({ x: 2, y: 3, z: 1 });

      scene.clearSelection();
      expect(gizmoCalls[gizmoCalls.length - 1][1]).toBe(false);
      scene.destroy();
    } finally {
      (globalThis as any).document = prevDoc;
    }
  });
});

describe("ConsoleLogStore & MessagePortTransport worker log forwarding", () => {
  test("tracks unread warn/error counts, filters levels, and clears on drawer open", () => {
    const store = new ConsoleLogStore(25);
    store.add("info", "sim", "Loaded shapes.sdf");
    store.add("warn", "fuel", "Optional texture missing");
    store.add("error", "zip", "Corrupt zip header");

    expect(store.getUnreadWarnCount()).toBe(1);
    expect(store.getUnreadErrorCount()).toBe(1);
    expect(store.getUnreadBadgeCount()).toBe(2);
    expect(store.getEntries("warn")).toHaveLength(1);
    expect(store.getEntries("error")).toHaveLength(1);
    expect(store.formatForCopy("error")).toContain("[ERROR] [zip] Corrupt zip header");

    store.setDrawerOpen(true);
    expect(store.getUnreadBadgeCount()).toBe(0);
    store.add("error", "sim", "Visible while open");
    expect(store.getUnreadBadgeCount()).toBe(0);

    store.clear();
    expect(store.getEntries("all")).toHaveLength(0);
    expect(inferLogSource("[gz-wasm] MuJoCo ready")).toBe("sim");
    expect(inferLogSource("Fuel load failed")).toBe("fuel");
    expect(inferLogSource("THREE.ColladaLoader: File version 1.4.1")).toBe("zip");
    expect(inferLogSource("Bevy WebGPU surface ready")).toBe("render");
  });

  test("MessagePortTransport delivers worker log events to onLog listeners", () => {
    const transport = new MessagePortTransport();
    const received: any[] = [];
    transport.onLog((entry) => received.push(entry));

    const fakePort: any = {
      postMessage: jest.fn(),
      onmessage: null,
    };
    transport.connect(fakePort);
    fakePort.onmessage({
      data: {
        type: "log",
        level: "warn",
        source: "sim",
        message: "Replaced heightmap collision with box",
      },
    });
    expect(received).toEqual([
      {
        level: "warn",
        source: "sim",
        message: "Replaced heightmap collision with box",
      },
    ]);
  });
});

describe("Jetty World (%20 + commented <include>) & Spot zip (.stl + local Fuel override) fixes", () => {
  test("parseFuelUri decodes Jetty%20World once without double-encoding", () => {
    const parsed = parseFuelUri(
      "https://app.gazebosim.org/OpenRobotics/fuel/worlds/Jetty%20World",
    );
    expect(parsed).not.toBeNull();
    expect(parsed!.owner).toBe("OpenRobotics");
    expect(parsed!.type).toBe("worlds");
    expect(parsed!.name).toBe("Jetty World");
    expect(parsed!.proxyBaseUrl).toBe(
      "/api/fuel/1.0/OpenRobotics/worlds/Jetty%20World",
    );
  });

  test("loadFuelWorld ignores commented-out <include> blocks (Jetty World regression)", async () => {
    const jettySdf = `<?xml version="1.0"?>
<sdf version="1.12">
  <world name="default">
    <include>
      <static>true</static>
      <name>Shelf_Live</name>
      <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Picking_Shelves</uri>
      <pose>1 2 0 0 0 0</pose>
    </include>
    <!--
    <include>
      <static>true</static>
      <name>Shelf_Commented_Out</name>
      <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Picking_Shelves</uri>
      <pose>9 9 0 0 0 0</pose>
    </include>
    -->
  </world>
</sdf>`;
    const shelfSdf = `<?xml version="1.0"?>
<sdf version="1.6">
  <model name="Picking_Shelves">
    <link name="base_link">
      <collision name="c1">
        <!-- Bullet featherstone comment inside model.sdf -->
        <geometry><box><size>1 1 2</size></box></geometry>
      </collision>
    </link>
  </model>
</sdf>`;

    const mockFetch = async (url: string) => {
      if (url.endsWith("/Jetty%20World/tip/files")) {
        return new Response(
          JSON.stringify({ version: 2, file_tree: [{ path: "/jetty.sdf" }] }),
          { status: 200 },
        );
      }
      if (url.endsWith("/Jetty%20World/2/files/jetty.sdf")) {
        return new Response(jettySdf, { status: 200 });
      }
      if (url.endsWith("/Picking_Shelves/tip/files")) {
        return new Response(
          JSON.stringify({ version: 1, file_tree: [{ path: "/model.sdf" }] }),
          { status: 200 },
        );
      }
      if (url.endsWith("/Picking_Shelves/1/files/model.sdf")) {
        return new Response(shelfSdf, { status: 200 });
      }
      return new Response("Not Found", { status: 404 });
    };

    const loaded = await loadFuelWorld(
      "https://app.gazebosim.org/OpenRobotics/fuel/worlds/Jetty%20World",
      { fetchFn: mockFetch as any },
    );
    expect(loaded.sdfXml).toContain('name="Shelf_Live"');
    expect(loaded.sdfXml).not.toContain("Shelf_Commented_Out");
    expect(stripXmlComments("<a><!-- <include/> --><b></b></a>")).toBe("<a><b></b></a>");
  });

  test("loadZippedWorld resolves local zip meshes before remote Fuel, replaces oversized STL colliders with AABB boxes, converts visual STLs, and lifts negative-Z models (Spot zip regression)", async () => {
    const bigStlTris = Math.ceil((MAX_COLLISION_MESH_BYTES + 4096) / 50);
    const bigPayloadStl = makeBinaryStl(bigStlTris);
    const smallLegStl = makeBinaryStl(4);
    const dummyDae = new TextEncoder().encode("<COLLADA/>");

    expect(extractStlGazeboAabb(bigPayloadStl)?.size[0]).toBeCloseTo(0.4, 3);

    const spotSdf = `<?xml version="1.0"?>
<sdf version="1.6">
  <model name="explorer_spot_sensor_config_1">
    <link name="base_link">
      <collision name="body_col">
        <geometry><mesh><uri>https://fuel.ignitionrobotics.org/1.0/OpenRobotics/models/BOSDYN_SPOT/tip/files/meshes/body_collision.stl</uri></mesh></geometry>
      </collision>
      <visual name="body_vis">
        <geometry><mesh><uri>https://fuel.ignitionrobotics.org/1.0/OpenRobotics/models/BOSDYN_SPOT/tip/files/meshes/body.dae</uri></mesh></geometry>
      </visual>
    </link>
    <link name="payload">
      <collision name="payload_collision">
        <geometry><mesh><uri>meshes/spot_payload.stl</uri></mesh></geometry>
      </collision>
      <visual name="payload_visual">
        <geometry><mesh><uri>meshes/spot_payload.stl</uri></mesh></geometry>
      </visual>
    </link>
    <link name="front_left_ee">
      <pose>0.32 0.16 -0.6905 0 0 0</pose>
    </link>
  </model>
</sdf>`;

    const zipBytes = makeStoreZip([
      { name: "model.sdf", data: new TextEncoder().encode(spotSdf) },
      { name: "meshes/body.dae", data: dummyDae },
      { name: "meshes/body_collision.stl", data: smallLegStl },
      { name: "meshes/spot_payload.stl", data: bigPayloadStl },
      { name: "meshes/unused_huge.STL", data: bigPayloadStl },
    ]);

    const fetchSpy = jest.fn(async () => new Response("should not fetch", { status: 500 }));
    const convertedPaths: string[] = [];
    const mockConverter = async (meshPath: string) => {
      convertedPaths.push(meshPath);
      return {
        glbBytes: new Uint8Array([0x67, 0x6c, 0x54, 0x46, 2, 0, 0, 0, 28, 0, 0, 0, 8, 0, 0, 0, 0x4a, 0x53, 0x4f, 0x4e, 0x7b, 0x7d, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20]),
        aabbGz: { min: [-0.1, -0.2, 0], max: [0.3, 0.4, 0.5], size: [0.4, 0.6, 0.5], center: [0.1, 0.1, 0.25] },
      };
    };

    const res = await loadZippedWorld(zipBytes, {
      fileName: "explorer_spot_sensor_config_1.zip",
      fetchFn: fetchSpy as any,
      meshConverter: mockConverter as any,
    });

    // Zero remote Fuel calls because body.dae & body_collision.stl exist locally in the zip!
    expect(fetchSpy).not.toHaveBeenCalled();
    // Both body.dae AND visual spot_payload.stl were converted to GLB!
    expect(convertedPaths.sort()).toEqual(["meshes/body.dae", "meshes/spot_payload.stl"]);
    expect(res.sdfXml).toMatch(/\/__gz_virtual\/\d+\/meshes\/spot_payload\.glb/);
    // Oversized payload_collision replaced by AABB <box> collider!
    expect(res.sdfXml).toContain("<box><size>0.40000 0.60000 0.50000</size></box>");
    // virtualFiles ONLY contains the compact referenced body_collision.stl (NOT 23MB spot_payload or unused STL!)
    expect(res.virtualFiles.map((f) => f.path)).toEqual(["meshes/body_collision.stl"]);
    // Standalone Spot model lifted above ground_plane (z = 0.6905 + 0.02 = 0.7105)
    expect(res.sdfXml).toContain("<pose>0 0 0.7105 0 0 0</pose>");
  });

  test("preserves medium-sized static building .stl colliders (<= 4 MiB) in virtualFiles for worker concave decomposition", async () => {
    const buildingStlTris = Math.ceil((MAX_COLLISION_MESH_BYTES + 200 * 1024) / 50); // ~712 KiB
    const buildingStl = makeBinaryStl(buildingStlTris);
    const worldSdf = `<?xml version="1.0"?>
<sdf version="1.8">
  <world name="depot_world">
    <model name="depot_building">
      <static>1</static>
      <link name="base">
        <collision name="shell_col">
          <geometry><mesh><uri>meshes/depot_collision.stl</uri></mesh></geometry>
        </collision>
      </link>
    </model>
  </world>
</sdf>`;
    const zipBytes = makeStoreZip([
      { name: "world.sdf", data: new TextEncoder().encode(worldSdf) },
      { name: "meshes/depot_collision.stl", data: buildingStl },
    ]);
    const res = await loadZippedWorld(zipBytes, { fileName: "depot.zip" });
    expect(res.sdfXml).toContain("<uri>meshes/depot_collision.stl</uri>");
    expect(res.virtualFiles.map((f) => f.path)).toEqual(["meshes/depot_collision.stl"]);
  });

  test("bundled MeshConverter converts binary and ASCII .stl to valid Gazebo Z-up .glb", () => {
    const repoRoot = path.resolve(__dirname, "../..");
    const converterBundle = path.join(repoRoot, "dist/gzweb-mesh-converter.module.js");
    if (!fs.existsSync(converterBundle)) return;

    const script = `
import assert from "node:assert/strict";
import { convertMeshToGlb } from ${JSON.stringify("file://" + converterBundle)};

const buf = Buffer.alloc(84 + 50);
buf.writeUInt32LE(1, 80);
buf.writeFloatLE(0, 84); buf.writeFloatLE(0, 88); buf.writeFloatLE(1, 92);
buf.writeFloatLE(-1, 96); buf.writeFloatLE(-2, 100); buf.writeFloatLE(0, 104);
buf.writeFloatLE(1, 108); buf.writeFloatLE(-2, 112); buf.writeFloatLE(0, 116);
buf.writeFloatLE(1, 120); buf.writeFloatLE(2, 124); buf.writeFloatLE(3, 128);

const binRes = await convertMeshToGlb("meshes/part.stl", new Map([["meshes/part.stl", new Uint8Array(buf)]]));
assert.equal(new DataView(binRes.glbBytes.buffer, binRes.glbBytes.byteOffset).getUint32(0, true), 0x46546c67);
assert.deepEqual(binRes.aabbGz.size.map((n) => +n.toFixed(2)), [2, 4, 3]);

const ascii = "solid s\\nfacet normal 0 0 1\\nouter loop\\nvertex 0 0 0\\nvertex 2 0 0\\nvertex 2 1 4\\nendloop\\nendfacet\\nendsolid s\\n";
const ascRes = await convertMeshToGlb("meshes/ascii.stl", new Map([["meshes/ascii.stl", new TextEncoder().encode(ascii)]]));
assert.deepEqual(ascRes.aabbGz.size.map((n) => +n.toFixed(2)), [2, 1, 4]);
console.log("STL_TO_GLB_OK");
`;
    const out = cp.execFileSync(process.execPath, ["--input-type=module", "-e", script], {
      encoding: "utf8",
      timeout: 15000,
    });
    expect(out).toContain("STL_TO_GLB_OK");
  });

  test("serverless_gazebo.html exposes Translate, Rotate, Console Drawer, Pose Inspector, and error dismiss controls", () => {
    const html = fs.readFileSync(
      path.resolve(__dirname, "../../demo/serverless_gazebo.html"),
      "utf8",
    );
    expect(html).toContain('id="mode-translate"');
    expect(html).toContain('id="mode-rotate"');
    expect(html).toContain('id="btn-toggle-console"');
    expect(html).toContain('id="console-drawer"');
    expect(html).toContain('id="btn-dismiss-status"');
    expect(html).toContain('id="pose-inspector"');
  });
});
