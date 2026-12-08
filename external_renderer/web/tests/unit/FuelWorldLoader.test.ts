import * as zlib from "zlib";
import {
  clearVirtualAssets,
  installGlobalAssetResolver,
  isFuelUri,
  loadFuelWorld,
  loadZippedWorld,
  lookupVirtualAsset,
  parseFuelUri,
  sanitizeColladaXml,
  VIRTUAL_ASSET_PREFIX,
} from "../../src/remote/index";
import fuelProxyHandler, {
  config as fuelProxyConfig,
  resolveFuelProxyUpstream,
} from "../../netlify/edge-functions/fuel-proxy";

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

    const lfh = Buffer.alloc(30);
    lfh.writeUInt32LE(0x04034b50, 0);
    lfh.writeUInt16LE(20, 4);
    lfh.writeUInt16LE(method, 8);
    lfh.writeUInt32LE(comp.length, 18);
    lfh.writeUInt32LE(raw.length, 22);
    lfh.writeUInt16LE(nameBytes.length, 26);

    localParts.push(lfh, nameBytes, comp);

    const cd = Buffer.alloc(46);
    cd.writeUInt32LE(0x02014b50, 0);
    cd.writeUInt16LE(20, 4);
    cd.writeUInt16LE(20, 6);
    cd.writeUInt16LE(method, 10);
    cd.writeUInt32LE(comp.length, 20);
    cd.writeUInt32LE(raw.length, 24);
    cd.writeUInt16LE(nameBytes.length, 28);
    cd.writeUInt32LE(offset, 42);

    cdParts.push(cd, nameBytes);
    offset += lfh.length + nameBytes.length + comp.length;
  }

  const cdBuf = Buffer.concat(cdParts);
  const eocd = Buffer.alloc(22);
  eocd.writeUInt32LE(0x06054b50, 0);
  eocd.writeUInt16LE(entries.length, 8);
  eocd.writeUInt16LE(entries.length, 10);
  eocd.writeUInt32LE(cdBuf.length, 12);
  eocd.writeUInt32LE(offset, 16);

  const out = Buffer.concat([...localParts, cdBuf, eocd]);
  return new Uint8Array(out.buffer, out.byteOffset, out.byteLength);
}

function makeFakeGlb(min: [number, number, number] = [-0.5, 0, -0.5], max: [number, number, number] = [0.5, 1.0, 0.5]): Uint8Array {
  const json = Buffer.from(
    JSON.stringify({
      asset: { version: "2.0" },
      accessors: [{ min, max }],
      meshes: [{ primitives: [{ attributes: { POSITION: 0 } }] }],
    }),
    "utf8",
  );
  const pad = (4 - (json.length % 4)) % 4;
  const jsonPadded = Buffer.concat([json, Buffer.alloc(pad, 0x20)]);
  const total = 12 + 8 + jsonPadded.length;
  const buf = Buffer.alloc(total);
  buf.writeUInt32LE(0x46546c67, 0);
  buf.writeUInt32LE(2, 4);
  buf.writeUInt32LE(total, 8);
  buf.writeUInt32LE(jsonPadded.length, 12);
  buf.writeUInt32LE(0x4e4f534a, 16);
  jsonPadded.copy(buf, 20);
  return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
}

function makeMockFetch(routes: Record<string, { json?: any; body?: string | Uint8Array; status?: number }>) {
  const callCounts = new Map<string, number>();
  const fetchFn = jest.fn(async (input: any) => {
    const url = typeof input === "string" ? input : String(input);
    callCounts.set(url, (callCounts.get(url) || 0) + 1);
    const route = routes[url];
    if (!route) {
      return {
        ok: false,
        status: 404,
        statusText: "Not Found",
        json: async () => ({}),
        arrayBuffer: async () => new ArrayBuffer(0),
      } as any;
    }
    const status = route.status ?? 200;
    const rawBytes =
      route.body instanceof Uint8Array
        ? route.body
        : typeof route.body === "string"
          ? new TextEncoder().encode(route.body)
          : route.json !== undefined
            ? new TextEncoder().encode(JSON.stringify(route.json))
            : new Uint8Array(0);
    const ab = rawBytes.buffer.slice(
      rawBytes.byteOffset,
      rawBytes.byteOffset + rawBytes.byteLength,
    );
    return {
      ok: status >= 200 && status < 300,
      status,
      statusText: status === 200 ? "OK" : "Error",
      json: async () => route.json ?? JSON.parse(new TextDecoder().decode(rawBytes)),
      arrayBuffer: async () => ab,
    } as any;
  });
  return { fetchFn: fetchFn as unknown as typeof fetch, callCounts };
}

describe("FuelWorldLoader URI parsing", () => {
  test("normalizes fuel.gazebosim.org, fuel.ignitionrobotics.org, and app.gazebosim.org URLs", () => {
    const a = parseFuelUri("https://fuel.gazebosim.org/1.0/OpenRobotics/models/Construction Cone");
    const b = parseFuelUri("https://fuel.ignitionrobotics.org/1.0/OpenRobotics/models/Construction%20Cone");
    const c = parseFuelUri("https://app.gazebosim.org/OpenRobotics/fuel/models/Construction%20Cone/");

    expect(a).not.toBeNull();
    expect(b).not.toBeNull();
    expect(c).not.toBeNull();

    expect(a!.owner).toBe("OpenRobotics");
    expect(a!.type).toBe("models");
    expect(a!.name).toBe("Construction Cone");
    expect(a!.version).toBe("tip");
    expect(a!.proxyBaseUrl).toBe("/api/fuel/1.0/OpenRobotics/models/Construction%20Cone");
    expect(a!.canonicalUri).toBe("https://fuel.gazebosim.org/1.0/OpenRobotics/models/Construction%20Cone");
    expect(b!.cacheKey).toBe(a!.cacheKey);
    expect(c!.cacheKey).toBe(a!.cacheKey);
    expect(c!.proxyBaseUrl).toBe(a!.proxyBaseUrl);

    const worldApp = parseFuelUri("https://app.gazebosim.org/OpenRobotics/fuel/worlds/Tugbot%20in%20Warehouse/2");
    expect(worldApp).not.toBeNull();
    expect(worldApp!.type).toBe("worlds");
    expect(worldApp!.name).toBe("Tugbot in Warehouse");
    expect(worldApp!.version).toBe("2");
    expect(worldApp!.proxyBaseUrl).toBe("/api/fuel/1.0/OpenRobotics/worlds/Tugbot%20in%20Warehouse");

    const fileUrl = parseFuelUri("https://fuel.ignitionrobotics.org/1.0/OpenRobotics/models/X1/1/files/meshes/chassis.dae");
    expect(fileUrl).not.toBeNull();
    expect(fileUrl!.filePath).toBe("meshes/chassis.dae");
    expect(fileUrl!.version).toBe("1");
  });

  test("rejects non-Fuel hosts, local model:// URIs, traversal, and malformed paths", () => {
    expect(isFuelUri("https://evil.example.com/1.0/OpenRobotics/models/Cone")).toBe(false);
    expect(isFuelUri("model://construction_cone")).toBe(false);
    expect(isFuelUri("https://fuel.gazebosim.org/1.0/OpenRobotics/users/admin")).toBe(false);
    expect(isFuelUri("https://fuel.gazebosim.org/1.0/OpenRobotics/models/Cone/../../../etc")).toBe(false);
    expect(isFuelUri("https://app.gazebosim.org/OpenRobotics/other/models/Cone")).toBe(false);
    expect(parseFuelUri("not a url")).toBeNull();
  });
});

describe("FuelWorldLoader models, worlds, deduplication & Zip Fuel includes", () => {
  afterEach(() => {
    clearVirtualAssets();
    installGlobalAssetResolver(null);
  });

  test("loads standalone app.gazebosim.org Fuel model, skips thumbnails/legacy SDFs, converts .dae -> .glb, and auto-wraps with AABB framing", async () => {
    const coneGlb = makeFakeGlb([-0.02, 0, -0.02], [0.02, 0.06, 0.02]);
    const { fetchFn, callCounts } = makeMockFetch({
      "/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/tip/files": {
        json: {
          name: "Construction Cone",
          owner: "OpenRobotics",
          version: 3,
          file_tree: [
            { name: "model.config", path: "/model.config" },
            { name: "model-1_3.sdf", path: "/model-1_3.sdf" },
            { name: "model.sdf", path: "/model.sdf" },
            {
              name: "meshes",
              path: "/meshes",
              children: [{ name: "construction_cone.dae", path: "/meshes/construction_cone.dae" }],
            },
            {
              name: "materials",
              path: "/materials",
              children: [
                {
                  name: "textures",
                  path: "/materials/textures",
                  children: [{ name: "cone.png", path: "/materials/textures/cone.png" }],
                },
              ],
            },
            {
              name: "thumbnails",
              path: "/thumbnails",
              children: [{ name: "1.png", path: "/thumbnails/1.png" }],
            },
          ],
        },
      },
      "/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/3/files/model.config": {
        body: `<model><name>Construction Cone</name><sdf version="1.3">model-1_3.sdf</sdf><sdf version="1.5">model.sdf</sdf></model>`,
      },
      "/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/3/files/model.sdf": {
        body: `<sdf version="1.5">
  <model name="Construction Cone">
    <link name="link">
      <collision name="collision">
        <geometry><mesh><scale>10 10 10</scale><uri>model://construction_cone/meshes/construction_cone.dae</uri></mesh></geometry>
      </collision>
      <visual name="visual">
        <geometry><mesh><scale>10 10 10</scale><uri>model://construction_cone/meshes/construction_cone.dae</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>`,
      },
      "/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/3/files/meshes/construction_cone.dae": {
        body: "<COLLADA/>",
      },
      "/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/3/files/materials/textures/cone.png": {
        body: new Uint8Array([0x89, 0x50, 0x4e, 0x47]),
      },
    });

    const meshConverter = jest.fn(async () => ({
      glbBytes: coneGlb,
      aabbGz: {
        min: [-0.02, -0.02, 0] as [number, number, number],
        max: [0.02, 0.02, 0.06] as [number, number, number],
        size: [0.04, 0.04, 0.06] as [number, number, number],
        center: [0, 0, 0.03] as [number, number, number],
      },
    }));

    const loaded = await loadFuelWorld(
      "https://app.gazebosim.org/OpenRobotics/fuel/models/Construction%20Cone",
      { fetchFn, meshConverter },
    );

    expect(loaded.resourceType).toBe("models");
    expect(loaded.worldName).toBe("Construction_Cone_world");
    expect(loaded.sdfXml).toContain('<world name="Construction_Cone_world">');
    expect(loaded.sdfXml).toContain('<model name="ground_plane">');
    expect(loaded.sdfXml).toContain('<light type="directional" name="sun">');
    // Thumbnails & legacy model-1_3.sdf MUST be skipped!
    expect(callCounts.has("/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/3/files/thumbnails/1.png")).toBe(false);
    expect(callCounts.has("/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/3/files/model-1_3.sdf")).toBe(false);
    // Scaled AABB collision box: 0.04*10=0.4, 0.06*10=0.6
    expect(loaded.sdfXml).toContain("<box><size>0.40000 0.40000 0.60000</size></box>");
    // Visual URI rewritten to virtual GLB
    const expectedVUrl = `${VIRTUAL_ASSET_PREFIX}${loaded.uploadId}/fuel/OpenRobotics/Construction_Cone/meshes/construction_cone.glb`;
    expect(loaded.sdfXml).toContain(`<uri>${expectedVUrl}</uri>`);
    expect(lookupVirtualAsset(expectedVUrl)?.mime).toBe("model/gltf-binary");
    // Auto-framed camera pose computed from scaled model AABB
    expect(loaded.cameraPose).toBeTruthy();
    expect(meshConverter).toHaveBeenCalledTimes(1);
  });

  test("loads Fuel world with repeated Fuel <include>s (deduplicating HTTP & conversion to ONCE) + <light> Sun include + .stl collider", async () => {
    const shelfGlb = makeFakeGlb();
    const { fetchFn, callCounts } = makeMockFetch({
      "/api/fuel/1.0/OpenRobotics/worlds/Mini%20Warehouse/tip/files": {
        json: {
          version: 1,
          file_tree: [{ name: "world.sdf", path: "/world.sdf" }],
        },
      },
      "/api/fuel/1.0/OpenRobotics/worlds/Mini%20Warehouse/1/files/world.sdf": {
        body: `<sdf version="1.8">
  <world name="mini_warehouse">
    <gui><plugin filename="GzScene3D" name="3D View"><camera_pose>8 -6 3 0 0.35 2.4</camera_pose></plugin></gui>
    <include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Sun</uri></include>
    <include>
      <uri>https://fuel.ignitionrobotics.org/1.0/MovAi/models/shelf</uri>
      <name>shelf_0</name>
      <pose>0 0 0 0 0 0</pose>
    </include>
    <include>
      <uri>https://fuel.gazebosim.org/1.0/MovAi/models/shelf</uri>
      <name>shelf_1</name>
      <pose>3 0 0 0 0 0</pose>
    </include>
    <include>
      <uri>https://app.gazebosim.org/MovAi/fuel/models/shelf</uri>
      <name>shelf_2</name>
      <pose>6 0 0 0 0 0</pose>
    </include>
  </world>
</sdf>`,
      },
      "/api/fuel/1.0/OpenRobotics/models/Sun/tip/files": {
        json: { version: 3, file_tree: [{ name: "model.sdf", path: "/model.sdf" }] },
      },
      "/api/fuel/1.0/OpenRobotics/models/Sun/3/files/model.sdf": {
        body: `<sdf version="1.5"><light type="directional" name="sun"><diffuse>0.9 0.9 0.9 1</diffuse></light></sdf>`,
      },
      "/api/fuel/1.0/MovAi/models/shelf/tip/files": {
        json: {
          version: 1,
          file_tree: [
            { name: "model.sdf", path: "/model.sdf" },
            {
              name: "meshes",
              path: "/meshes",
              children: [
                { name: "shelf.dae", path: "/meshes/shelf.dae" },
                { name: "shelf_col.stl", path: "/meshes/shelf_col.stl" },
              ],
            },
          ],
        },
      },
      "/api/fuel/1.0/MovAi/models/shelf/1/files/model.sdf": {
        body: `<sdf version="1.7">
  <model name="shelf">
    <static>true</static>
    <link name="link">
      <collision name="col"><geometry><mesh><uri>meshes/shelf_col.stl</uri></mesh></geometry></collision>
      <visual name="vis"><geometry><mesh><uri>meshes/shelf.dae</uri></mesh></geometry></visual>
    </link>
  </model>
</sdf>`,
      },
      "/api/fuel/1.0/MovAi/models/shelf/1/files/meshes/shelf.dae": {
        body: "<COLLADA/>",
      },
      "/api/fuel/1.0/MovAi/models/shelf/1/files/meshes/shelf_col.stl": {
        body: "solid s\nendsolid s\n",
      },
    });

    const meshConverter = jest.fn(async () => ({
      glbBytes: shelfGlb,
      aabbGz: {
        min: [-1, -0.5, 0] as [number, number, number],
        max: [1, 0.5, 2] as [number, number, number],
        size: [2, 1, 2] as [number, number, number],
        center: [0, 0, 1] as [number, number, number],
      },
    }));

    const loaded = await loadFuelWorld(
      "https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Mini%20Warehouse",
      { fetchFn, meshConverter },
    );

    expect(loaded.worldName).toBe("mini_warehouse");
    expect(loaded.cameraPose).toBe("8 -6 3 0 0.35 2.4");
    expect(loaded.sdfXml).toContain('<light type="directional" name="sun">');
    expect(loaded.sdfXml).toContain('<model name="shelf_0">');
    expect(loaded.sdfXml).toContain('<model name="shelf_1">');
    expect(loaded.sdfXml).toContain('<model name="shelf_2">');
    // 3 shelf includes across 3 different URL hosts deduplicated to 1 HTTP tree fetch & 1 GLB conversion!
    expect(callCounts.get("/api/fuel/1.0/MovAi/models/shelf/tip/files")).toBe(1);
    expect(meshConverter).toHaveBeenCalledTimes(1);
    expect(loaded.deduplicatedIncludes).toBe(2);
    // .stl collider preserved in MuJoCo MEMFS virtualFiles & collision URI untouched
    expect(loaded.virtualFiles.some((vf) => vf.path === "fuel/MovAi/shelf/meshes/shelf_col.stl")).toBe(true);
    expect(loaded.sdfXml).toContain("<uri>fuel/MovAi/shelf/meshes/shelf_col.stl</uri>");
  });

  test("loadZippedWorld seamlessly fetches & inlines remote Fuel <include> alongside local zip models", async () => {
    const forkliftGlb = makeFakeGlb([-0.5, 0, -1.2], [0.5, 2.0, 1.2]);
    const zip = buildTestZip([
      {
        name: "world.sdf",
        deflate: true,
        content: `<?xml version="1.0"?>
<sdf version="1.9">
  <world name="hybrid_zip_fuel">
    <include><uri>model://local_pedestal</uri><pose>0 0 0 0 0 0</pose></include>
    <include>
      <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Forklift</uri>
      <name>fuel_forklift</name>
      <pose>2.5 0 0 0 0 0</pose>
    </include>
  </world>
</sdf>`,
      },
      {
        name: "local_pedestal/model.sdf",
        deflate: true,
        content: `<sdf version="1.9">
  <model name="local_pedestal">
    <static>true</static>
    <link name="link">
      <visual name="v"><geometry><box><size>1 1 0.2</size></box></geometry></visual>
    </link>
  </model>
</sdf>`,
      },
    ]);

    const { fetchFn } = makeMockFetch({
      "/api/fuel/1.0/OpenRobotics/models/Forklift/tip/files": {
        json: {
          version: 1,
          file_tree: [
            { name: "model.sdf", path: "/model.sdf" },
            { name: "base_visual.glb", path: "/base_visual.glb" },
          ],
        },
      },
      "/api/fuel/1.0/OpenRobotics/models/Forklift/1/files/model.sdf": {
        body: `<sdf version="1.6">
  <model name="Forklift">
    <link name="base_link">
      <visual name="base_visual"><geometry><mesh><uri>base_visual.glb</uri></mesh></geometry></visual>
    </link>
  </model>
</sdf>`,
      },
      "/api/fuel/1.0/OpenRobotics/models/Forklift/1/files/base_visual.glb": {
        body: forkliftGlb,
      },
    });

    const loaded = await loadZippedWorld(zip, { fetchFn });

    expect(loaded.worldName).toBe("hybrid_zip_fuel");
    expect(loaded.sdfXml).toContain('<model name="local_pedestal">');
    expect(loaded.sdfXml).toContain('<model name="fuel_forklift">');
    expect(loaded.sdfXml).toContain("<pose>2.5 0 0 0 0 0</pose>");
    expect(loaded.fetchedFuelModels).toEqual(["OpenRobotics/Forklift"]);

    const expectedGlbUrl = `${VIRTUAL_ASSET_PREFIX}${loaded.uploadId}/fuel/OpenRobotics/Forklift/base_visual.glb`;
    expect(loaded.sdfXml).toContain(`<uri>${expectedGlbUrl}</uri>`);
    expect(lookupVirtualAsset(expectedGlbUrl)?.bytes.byteLength).toBe(forkliftGlb.byteLength);
  });
});

describe("Netlify Edge Function /api/fuel/* proxy allowlist & security", () => {
  test("exports exact /api/fuel/* route config and allows valid Fuel paths", () => {
    expect(fuelProxyConfig).toEqual({ path: "/api/fuel/*" });

    const ok1 = resolveFuelProxyUpstream(
      "/api/fuel/1.0/OpenRobotics/models/Construction%20Cone/tip/files",
    );
    expect(ok1).toEqual({
      ok: true,
      upstreamUrl:
        "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Construction%20Cone/tip/files",
    });

    const okLegacy = resolveFuelProxyUpstream(
      "/api/fuel/fuel.ignitionrobotics.org/1.0/OpenRobotics/models/Forklift/1/files/base_visual.glb",
    );
    expect(okLegacy).toEqual({
      ok: true,
      upstreamUrl:
        "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Forklift/1/files/base_visual.glb",
    });
  });

  test("rejects foreign hosts, path traversal, protocol smuggling, and non-resource API paths with 403", () => {
    const blocked = [
      "/api/fuel/",
      "/api/fuel/https://evil.com/1.0/OpenRobotics/models/Cone",
      "/api/fuel/evil.com/1.0/OpenRobotics/models/Cone",
      "/api/fuel//evil.com/1.0/OpenRobotics/models/Cone",
      "/api/fuel/1.0/OpenRobotics/models/Cone/../../../etc/passwd",
      "/api/fuel/1.0/OpenRobotics/models/Cone/%2e%2e/%2e%2e/secret",
      "/api/fuel/1.0/OpenRobotics/models/Cone%00.sdf",
      "/api/fuel/1.0/OpenRobotics/users/admin",
      "/api/fuel/2.0/OpenRobotics/models/Cone",
      "/api/fuel/fuel.gazebosim.org@evil.com/1.0/OpenRobotics/models/Cone",
    ];
    for (const bad of blocked) {
      const res = resolveFuelProxyUpstream(bad);
      expect(res.ok).toBe(false);
      if (!res.ok) {
        expect(res.status).toBe(403);
      }
    }
  });

  test("handler adds Cross-Origin-Resource-Policy: cross-origin and rejects POST/foreign host", async () => {
    if (typeof Request === "undefined" || typeof Response === "undefined") {
      return;
    }
    const fakeUpstreamFetch = jest.fn(async () => {
      return new Response('{"version":3}', {
        status: 200,
        headers: {
          "content-type": "application/json",
          "x-ign-resource-version": "3",
        },
      });
    }) as unknown as typeof fetch;

    const okResp = await fuelProxyHandler(
      new Request("https://demo.netlify.app/api/fuel/1.0/OpenRobotics/models/Forklift/tip/files"),
      undefined,
      fakeUpstreamFetch,
    );
    expect(okResp.status).toBe(200);
    expect(okResp.headers.get("cross-origin-resource-policy")).toBe("cross-origin");
    expect(okResp.headers.get("access-control-allow-origin")).toBe("*");
    expect(okResp.headers.get("cache-control")).toBe("public, max-age=3600");
    expect(await okResp.text()).toBe('{"version":3}');

    const badHostResp = await fuelProxyHandler(
      new Request("https://demo.netlify.app/api/fuel/https://evil.com/1.0/OpenRobotics/models/Forklift"),
      undefined,
      fakeUpstreamFetch,
    );
    expect(badHostResp.status).toBe(403);

    const postResp = await fuelProxyHandler(
      new Request("https://demo.netlify.app/api/fuel/1.0/OpenRobotics/models/Forklift/tip/files", {
        method: "POST",
      }),
      undefined,
      fakeUpstreamFetch,
    );
    expect(postResp.status).toBe(405);
  });
});

describe("MeshConverter Collada XML sanitizer", () => {
  test("escapes Assimp/MeshLab unescaped < and > inside quoted XML attributes (Velodyne VLP16 regression)", () => {
    const raw = `\uFEFF<?xml version="1.0" encoding="utf-8"?>
<COLLADA version="1.4.1">
  <!-- comment with <ignored> tags -->
  <library_visual_scenes>
    <visual_scene id="scene">
      <node id="<STL_BINARY>" name="<STL_BINARY>" extra="a & b &amp; c">
        <instance_geometry url="#<STL_BINARY>-mesh"/>
      </node>
    </visual_scene>
  </library_visual_scenes>
</COLLADA>`;

    const sanitized = sanitizeColladaXml(raw);
    expect(sanitized.startsWith("<?xml")).toBe(true);
    expect(sanitized).toContain('id="&lt;STL_BINARY&gt;"');
    expect(sanitized).toContain('name="&lt;STL_BINARY&gt;"');
    expect(sanitized).toContain('extra="a &amp; b &amp; c"');
    expect(sanitized).toContain('url="#&lt;STL_BINARY&gt;-mesh"');
    expect(sanitized).toContain("<!-- comment with <ignored> tags -->");
  });
});
