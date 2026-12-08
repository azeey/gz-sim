import * as zlib from "zlib";
import {
  clearVirtualAssets,
  extractZipEntries,
  installGlobalAssetResolver,
  loadZippedWorld,
  lookupVirtualAsset,
  ServerlessGazebo,
  VIRTUAL_ASSET_PREFIX,
} from "../../src/remote/index";

/**
 * Minimal standard ZIP builder supporting both Method 0 (Store) and Method 8
 * (Deflate) for self-contained unit tests without external dependencies.
 */
function buildTestZip(
  entries: Array<{ name: string; content: string | Uint8Array; deflate?: boolean }>,
): Uint8Array {
  const localParts: Uint8Array[] = [];
  const cdParts: Uint8Array[] = [];
  let offset = 0;

  for (const ent of entries) {
    const nameBytes = Buffer.from(ent.name, "utf8");
    const raw =
      typeof ent.content === "string"
        ? Buffer.from(ent.content, "utf8")
        : Buffer.from(ent.content);
    const useDeflate = Boolean(ent.deflate);
    const comp = useDeflate ? zlib.deflateRawSync(raw) : raw;
    const method = useDeflate ? 8 : 0;

    // Local File Header (30 bytes + name)
    const lfh = Buffer.alloc(30);
    lfh.writeUInt32LE(0x04034b50, 0);
    lfh.writeUInt16LE(20, 4);
    lfh.writeUInt16LE(0, 6);
    lfh.writeUInt16LE(method, 8);
    lfh.writeUInt16LE(0, 10);
    lfh.writeUInt16LE(0, 12);
    lfh.writeUInt32LE(0, 14); // crc32 (unused by reader)
    lfh.writeUInt32LE(comp.length, 18);
    lfh.writeUInt32LE(raw.length, 22);
    lfh.writeUInt16LE(nameBytes.length, 26);
    lfh.writeUInt16LE(0, 28);

    localParts.push(lfh, nameBytes, comp);

    // Central Directory Header (46 bytes + name)
    const cd = Buffer.alloc(46);
    cd.writeUInt32LE(0x02014b50, 0);
    cd.writeUInt16LE(20, 4);
    cd.writeUInt16LE(20, 6);
    cd.writeUInt16LE(0, 8);
    cd.writeUInt16LE(method, 10);
    cd.writeUInt16LE(0, 12);
    cd.writeUInt16LE(0, 14);
    cd.writeUInt32LE(0, 16);
    cd.writeUInt32LE(comp.length, 20);
    cd.writeUInt32LE(raw.length, 24);
    cd.writeUInt16LE(nameBytes.length, 28);
    cd.writeUInt16LE(0, 30);
    cd.writeUInt16LE(0, 32);
    cd.writeUInt16LE(0, 34);
    cd.writeUInt16LE(0, 36);
    cd.writeUInt32LE(0, 38);
    cd.writeUInt32LE(offset, 42);

    cdParts.push(cd, nameBytes);
    offset += lfh.length + nameBytes.length + comp.length;
  }

  const cdBuf = Buffer.concat(cdParts);
  const eocd = Buffer.alloc(22);
  eocd.writeUInt32LE(0x06054b50, 0);
  eocd.writeUInt16LE(0, 4);
  eocd.writeUInt16LE(0, 6);
  eocd.writeUInt16LE(entries.length, 8);
  eocd.writeUInt16LE(entries.length, 10);
  eocd.writeUInt32LE(cdBuf.length, 12);
  eocd.writeUInt32LE(offset, 16);
  eocd.writeUInt16LE(0, 20);

  const out = Buffer.concat([...localParts, cdBuf, eocd]);
  return new Uint8Array(out.buffer, out.byteOffset, out.byteLength);
}

function makeFakeGlb(): Uint8Array {
  const json = Buffer.from(JSON.stringify({ asset: { version: "2.0" } }), "utf8");
  const pad = (4 - (json.length % 4)) % 4;
  const jsonPadded = Buffer.concat([json, Buffer.alloc(pad, 0x20)]);
  const total = 12 + 8 + jsonPadded.length;
  const buf = Buffer.alloc(total);
  buf.writeUInt32LE(0x46546c67, 0); // "glTF"
  buf.writeUInt32LE(2, 4);
  buf.writeUInt32LE(total, 8);
  buf.writeUInt32LE(jsonPadded.length, 12);
  buf.writeUInt32LE(0x4e4f534a, 16); // "JSON"
  jsonPadded.copy(buf, 20);
  return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
}

describe("ZipWorldLoader", () => {
  afterEach(() => {
    clearVirtualAssets();
    installGlobalAssetResolver(null);
  });

  test("extracts both Store and Deflate ZIP entries while skipping __MACOSX and traversal paths", async () => {
    const zip = buildTestZip([
      { name: "world.sdf", content: "<sdf><world name='a'/></sdf>", deflate: true },
      { name: "meshes/cube.stl", content: "solid cube\nendsolid cube\n", deflate: false },
      { name: "__MACOSX/._world.sdf", content: "junk", deflate: false },
      { name: "../evil.txt", content: "nope", deflate: false },
    ]);

    const files = await extractZipEntries(zip);
    expect(Array.from(files.keys()).sort()).toEqual(["meshes/cube.stl", "world.sdf"]);
    expect(new TextDecoder().decode(files.get("world.sdf")!)).toContain("world name='a'");
  });

  test("expands <include>, converts .dae/.obj -> .glb, replaces .dae collider with scaled AABB <box>, preserves .stl collider, and rewrites .gltf", async () => {
    const worldSdf = `<?xml version="1.0"?>
<sdf version="1.9">
  <world name="crate_arena">
    <gui><camera name="cam"><pose>4 -4 3 0 0.4 2.3</pose></camera></gui>
    <include>
      <uri>model://my_crate</uri>
      <name>hero_crate</name>
      <pose>1 2 0.5 0 0 0</pose>
    </include>
    <model name="stl_prop">
      <link name="link">
        <collision name="col">
          <geometry><mesh><uri>meshes/prop.stl</uri></mesh></geometry>
        </collision>
        <visual name="vis">
          <geometry><mesh><uri>meshes/prop.gltf</uri></mesh></geometry>
        </visual>
      </link>
    </model>
  </world>
</sdf>`;

    const crateConfig = `<model><name>my_crate</name><sdf version="1.9">crate.sdf</sdf></model>`;
    const crateSdf = `<sdf version="1.9">
  <model name="my_crate">
    <link name="body">
      <collision name="crate_col">
        <geometry>
          <mesh>
            <uri>meshes/crate.dae</uri>
            <scale>2 1 0.5</scale>
          </mesh>
        </geometry>
      </collision>
      <visual name="crate_vis">
        <geometry>
          <mesh>
            <uri>meshes/crate.dae</uri>
            <scale>2 1 0.5</scale>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>`;

    const gltfJson = JSON.stringify({
      asset: { version: "2.0" },
      buffers: [{ uri: "prop.bin", byteLength: 4 }],
      images: [{ uri: "../textures/prop.png" }],
    });

    const zip = buildTestZip([
      { name: "arena.sdf", content: worldSdf, deflate: true },
      { name: "my_crate/model.config", content: crateConfig, deflate: true },
      { name: "my_crate/crate.sdf", content: crateSdf, deflate: true },
      { name: "my_crate/meshes/crate.dae", content: "<COLLADA/>", deflate: true },
      { name: "my_crate/textures/crate.png", content: new Uint8Array([0x89, 0x50, 0x4e, 0x47]) },
      { name: "meshes/prop.stl", content: new Uint8Array(84).fill(1) },
      { name: "meshes/prop.gltf", content: gltfJson, deflate: true },
      { name: "meshes/prop.bin", content: new Uint8Array([1, 2, 3, 4]) },
      { name: "textures/prop.png", content: new Uint8Array([0x89, 0x50, 0x4e, 0x47]) },
      { name: "env/studio.hdr", content: "#?RADIANCE\n", deflate: true },
    ]);

    const fakeGlb = makeFakeGlb();
    const converterSpy = jest.fn(async () => ({
      glbBytes: fakeGlb,
      aabbGz: {
        min: [-0.5, -0.5, 0.0] as [number, number, number],
        max: [0.5, 0.5, 1.0] as [number, number, number],
        size: [1.0, 1.0, 1.0] as [number, number, number],
        center: [0.0, 0.0, 0.5] as [number, number, number],
      },
    }));

    const loaded = await loadZippedWorld(zip, {
      fileName: "crate_arena.zip",
      meshConverter: converterSpy,
    });

    expect(loaded.worldName).toBe("crate_arena");
    expect(loaded.cameraPose).toBe("4 -4 3 0 0.4 2.3");
    expect(loaded.envMapUrl).toMatch(/^\/__gz_virtual\/\d+\/env\/studio\.hdr$/);
    expect(loaded.convertedMeshes).toEqual(["my_crate/meshes/crate.dae"]);
    expect(converterSpy).toHaveBeenCalledTimes(1);

    // <include> expanded with overridden name & pose
    expect(loaded.sdfXml).toContain('<model name="hero_crate">');
    expect(loaded.sdfXml).toContain("<pose>1 2 0.5 0 0 0</pose>");

    // Visual .dae rewritten to virtual .glb; collision .dae replaced with scaled AABB <box> + center pose offset
    expect(loaded.sdfXml).toContain(
      `<uri>${VIRTUAL_ASSET_PREFIX}${loaded.uploadId}/my_crate/meshes/crate.glb</uri>`,
    );
    expect(loaded.sdfXml).toContain("<box><size>2.00000 1.00000 0.50000</size></box>");
    expect(loaded.sdfXml).toContain("<pose>0.00000 0.00000 0.25000 0 0 0</pose>");

    // Collision .stl preserved for MuJoCo MEMFS & included in virtualFiles
    expect(loaded.sdfXml).toContain("<uri>meshes/prop.stl</uri>");
    expect(loaded.virtualFiles.some((vf) => vf.path === "meshes/prop.stl")).toBe(true);

    // Multi-file .gltf JSON relative URIs rewritten to virtual prefix
    const gltfEntry = lookupVirtualAsset(
      `${VIRTUAL_ASSET_PREFIX}${loaded.uploadId}/meshes/prop.gltf`,
    );
    expect(gltfEntry).not.toBeNull();
    const rewrittenGltf = JSON.parse(new TextDecoder().decode(gltfEntry!.bytes));
    expect(rewrittenGltf.buffers[0].uri).toBe(
      `${VIRTUAL_ASSET_PREFIX}${loaded.uploadId}/meshes/prop.bin`,
    );
    expect(rewrittenGltf.images[0].uri).toBe(
      `${VIRTUAL_ASSET_PREFIX}${loaded.uploadId}/textures/prop.png`,
    );

    // Global resolver returns virtual GLB for both converted path & original model:// URI
    const glbUrl = `${VIRTUAL_ASSET_PREFIX}${loaded.uploadId}/my_crate/meshes/crate.glb`;
    expect((globalThis as any).__gzResolveAssetUrl("model://my_crate/meshes/crate.dae")).toBe(
      glbUrl,
    );
    expect(lookupVirtualAsset(glbUrl)?.mime).toBe("model/gltf-binary");
  });

  test("auto-wraps standalone model.sdf zip into a studio world with ground_plane and sun", async () => {
    const modelOnly = `<sdf version="1.9">
      <model name="lonely_box">
        <link name="base">
          <visual name="v"><geometry><box><size>1 1 1</size></box></geometry></visual>
        </link>
      </model>
    </sdf>`;
    const zip = buildTestZip([{ name: "lonely_box/model.sdf", content: modelOnly, deflate: true }]);

    const loaded = await loadZippedWorld(zip, { fileName: "lonely_box.zip" });
    expect(loaded.worldName).toBe("lonely_box_world");
    expect(loaded.sdfXml).toContain("<world name=\"lonely_box_world\">");
    expect(loaded.sdfXml).toContain('<model name="ground_plane">');
    expect(loaded.sdfXml).toContain('<light type="directional" name="sun">');
    expect(loaded.sdfXml).toContain('<model name="lonely_box">');
    expect(loaded.warnings.some((w) => w.includes("Auto-wrapped"))).toBe(true);
  });

  test("ServerlessGazebo.loadCustomWorld forwards virtualFiles, emits ready.warnings, and applies ready.camera_pose", async () => {
    const container: any = {
      id: "gz-scene",
      clientWidth: 800,
      clientHeight: 600,
      style: {},
      children: [],
      appendChild(c: any) {
        c.parentElement = this;
        this.children.push(c);
        return c;
      },
      removeChild() {},
      addEventListener() {},
      removeEventListener() {},
      getBoundingClientRect: () => ({ left: 0, top: 0, width: 800, height: 600 }),
    };
    (global as any).document = {
      getElementById: () => container,
      createElement: () => ({ ...container, children: [], style: {} }),
    };

    const setCameraPoseSpy = jest.fn();
    const mockWasm: any = {
      default: jest.fn(async () => {}),
      start_bevy_v2: jest.fn(),
      start_bevy_v2_sab: jest.fn(),
      set_quality_tier: jest.fn(),
      set_feature: jest.fn(),
      set_exposure_ev: jest.fn(),
      set_ibl_intensity: jest.fn(),
      set_env_map: jest.fn(),
      reset_defaults: jest.fn(),
      set_camera_pose: setCameraPoseSpy,
      orbit_pan_zoom: jest.fn(),
      reset_camera: jest.fn(),
      set_selected_entity: jest.fn(),
      clear_selection: jest.fn(),
      set_force_arrow: jest.fn(),
      ray_pick: jest.fn(() => JSON.stringify({ hit: false })),
      get_renderer_settings_json: jest.fn(() => "{}"),
      get_live_stats_json: jest.fn(() => "{}"),
    };

    const port1Sent: any[] = [];
    let port1OnMsg: ((ev: any) => void) | null = null;
    const port1: any = {
      postMessage: (m: any) => port1Sent.push(m),
      set onmessage(fn: any) {
        port1OnMsg = fn;
      },
      get onmessage() {
        return port1OnMsg;
      },
      close() {},
    };
    const port2: any = { postMessage: (m: any) => port1OnMsg?.({ data: m }), onmessage: null };

    const warningsSeen: string[][] = [];
    const app = new ServerlessGazebo({
      elementId: "gz-scene",
      assetMapUrl: "",
      sabControlBytes: 65536,
      sabSensorPoolBytes: 65536,
      wasmModuleLoader: async () => mockWasm,
      workerFactory: () => ({ postMessage: jest.fn(), terminate: jest.fn(), onmessage: null, onerror: null }),
      channelFactory: () => ({ port1, port2 }),
      fetchFn: (async () => ({ ok: true, text: async () => "<sdf><world name='s'/></sdf>" })) as any,
      onWarnings: (w) => warningsSeen.push(w),
    });

    await app.boot();
    await app.loadCustomWorld({
      worldName: "custom_zip",
      sdfXml: "<sdf><world name='custom_zip'/></sdf>",
      virtualFiles: [{ path: "meshes/box.stl", bytes: new Uint8Array([1, 2, 3]) }],
    });

    const loadMsg = port1Sent.find((m) => m.type === "load_world");
    expect(loadMsg).toBeDefined();
    expect(loadMsg.worldName).toBe("custom_zip");
    expect(loadMsg.virtualFiles).toHaveLength(1);
    expect(loadMsg.virtualFiles[0].path).toBe("meshes/box.stl");

    // Simulate worker ready with warnings & camera_pose
    setCameraPoseSpy.mockClear();
    port2.postMessage({
      type: "ready",
      world: "custom_zip",
      topics: [],
      warnings: ["Skipped uncompiled plugin: WeatherPlugin"],
      camera_pose: [4.5, -3.5, 2.8, 0, 0.45, 2.4],
    });

    expect(warningsSeen[warningsSeen.length - 1]).toEqual([
      "Skipped uncompiled plugin: WeatherPlugin",
    ]);
    expect(setCameraPoseSpy).toHaveBeenCalledTimes(1);
    expect(setCameraPoseSpy.mock.calls[0][0]).toBeCloseTo(4.5, 3);
    expect(setCameraPoseSpy.mock.calls[0][1]).toBeCloseTo(-3.5, 3);
    expect(setCameraPoseSpy.mock.calls[0][2]).toBeCloseTo(2.8, 3);

    app.destroy();
    delete (global as any).document;
  });
});
