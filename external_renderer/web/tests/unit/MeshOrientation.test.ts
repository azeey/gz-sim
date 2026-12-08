import * as cp from "child_process";
import * as fs from "fs";
import * as path from "path";
import { extractGlbGazeboAabb } from "../../src/remote/index";

function buildSyntheticGlb(jsonObj: Record<string, any>): Uint8Array {
  const json = Buffer.from(JSON.stringify(jsonObj), "utf8");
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

describe("Gazebo Z-up GLB AABB & MeshConverter orientation parity", () => {
  test("extractGlbGazeboAabb preserves Gazebo Z-up axes directly without Y/Z swap (Forklift & CardboardBox parity)", () => {
    // Matches OpenRobotics/models/Forklift/1/files/base_visual.glb node transform
    const forkliftGlb = buildSyntheticGlb({
      asset: { version: "2.0" },
      scene: 0,
      scenes: [{ nodes: [0] }],
      nodes: [
        {
          mesh: 0,
          name: "Forklift_b.139",
          rotation: [0, Math.SQRT1_2, 0, Math.SQRT1_2],
          scale: [0.2239877, 0.2239877, 0.2239877],
        },
      ],
      accessors: [
        {
          min: [-9.510467, -3.902262, -2.534183],
          max: [0.070139, 10.243841, 2.534184],
        },
      ],
      meshes: [{ primitives: [{ attributes: { POSITION: 0 } }] }],
    });

    const aabb = extractGlbGazeboAabb(forkliftGlb);
    expect(aabb).not.toBeNull();
    // Exact Gazebo Z-up bounds: width X ~1.135m, length Y ~3.169m, height Z ~2.146m (z in [0, 2.13])
    expect(aabb!.size[0]).toBeCloseTo(1.135, 2);
    expect(aabb!.size[1]).toBeCloseTo(3.169, 2);
    expect(aabb!.size[2]).toBeCloseTo(2.146, 2);
    expect(aabb!.min[2]).toBeCloseTo(-0.016, 2);
    expect(aabb!.max[2]).toBeCloseTo(2.13, 2);
  });

  test("convertMeshToGlb exports Z_UP/Y_UP/X_UP .dae and .obj upright in Gazebo Z-up with identity root rotation and matching AABBs", () => {
    const repoRoot = path.resolve(__dirname, "../..");
    const converterBundle = path.join(repoRoot, "dist/gzweb-mesh-converter.module.js");
    const remoteBundle = path.join(repoRoot, "dist/gzweb-remote.module.js");
    if (!fs.existsSync(converterBundle) || !fs.existsSync(remoteBundle)) {
      // Skip only if dist/ has not been built yet (npm run build builds both bundles).
      return;
    }

    const script = `
import assert from "node:assert/strict";
import { convertMeshToGlb } from ${JSON.stringify("file://" + converterBundle)};
import { extractGlbGazeboAabb } from ${JSON.stringify("file://" + remoteBundle)};

if (typeof globalThis.FileReader === "undefined") {
  globalThis.FileReader = class {
    readAsArrayBuffer(blob) {
      blob.arrayBuffer().then((ab) => {
        this.result = ab;
        if (this.onloadend) this.onloadend();
      });
    }
  };
}
if (typeof globalThis.document === "undefined") {
  globalThis.document = { createElementNS: () => ({ addEventListener() {}, setAttribute() {} }) };
}
function parseXmlDom(xmlStr) {
  const clean = xmlStr.replace(/<\\?[\\s\\S]*?\\?>/g, "").replace(/<!--[\\s\\S]*?-->/g, "");
  function makeNode(nodeName, attrs = {}) {
    return {
      nodeType: 1, nodeName, tagName: nodeName, attributes: attrs, childNodes: [], children: [],
      get textContent() { return this.childNodes.map((c) => (c.nodeType === 3 ? c.data : c.textContent)).join(""); },
      getAttribute(k) { return Object.prototype.hasOwnProperty.call(this.attributes, k) ? this.attributes[k] : null; },
      setAttribute(k, v) { this.attributes[k] = String(v); },
      hasAttribute(k) { return Object.prototype.hasOwnProperty.call(this.attributes, k); },
      getElementsByTagName(name) {
        const res = [];
        const walk = (n) => { for (const ch of n.children) { if (name === "*" || ch.nodeName === name) res.push(ch); walk(ch); } };
        walk(this);
        return res;
      },
    };
  }
  const doc = makeNode("#document");
  const stack = [doc];
  const re = /<\\/?([A-Za-z_][\\w:.-]*)([^>]*?)\\/?>|([^<]+)/g;
  let m;
  while ((m = re.exec(clean)) !== null) {
    const raw = m[0];
    const parent = stack[stack.length - 1];
    if (m[3] !== undefined) parent.childNodes.push({ nodeType: 3, data: m[3], textContent: m[3] });
    else if (raw.startsWith("</")) { if (stack.length > 1) stack.pop(); }
    else {
      const attrs = {};
      const attrRe = /([A-Za-z_][\\w:.-]*)\\s*=\\s*(?:"([^"]*)"|'([^']*)')/g;
      let am;
      while ((am = attrRe.exec(m[2])) !== null) {
        attrs[am[1]] = (am[2] ?? am[3] ?? "").replace(/&lt;/g, "<").replace(/&gt;/g, ">").replace(/&amp;/g, "&");
      }
      const el = makeNode(m[1], attrs);
      parent.childNodes.push(el);
      parent.children.push(el);
      if (!raw.endsWith("/>")) stack.push(el);
    }
  }
  return doc;
}
globalThis.DOMParser = class { parseFromString(str) { return parseXmlDom(str); } };

function makeBoxDae(upAxis, unitMeter) {
  return \`<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="u" meter="\${unitMeter}"/><up_axis>\${upAxis}</up_axis></asset>
  <library_geometries><geometry id="g"><mesh>
    <source id="p">
      <float_array id="pa" count="12">-1.0 -0.5 0.0  1.0 -0.5 0.0  1.0 0.5 4.0  -1.0 0.5 4.0</float_array>
      <technique_common><accessor source="#pa" count="4" stride="3">
        <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
      </accessor></technique_common>
    </source>
    <source id="t">
      <float_array id="ta" count="12">0 0 0  1 0 0  1 1 0  0 1 0</float_array>
      <technique_common><accessor source="#ta" count="4" stride="3">
        <param name="S" type="float"/><param name="T" type="float"/><param name="P" type="float"/>
      </accessor></technique_common>
    </source>
    <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
    <triangles count="2">
      <input semantic="VERTEX" source="#v" offset="0"/>
      <input semantic="TEXCOORD" source="#t" offset="0" set="0"/>
      <p>0 1 2 0 2 3</p>
    </triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="S"><node id="N"><instance_geometry url="#g"/></node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#S"/></scene>
</COLLADA>\`;
}

function readGlbJson(bytes) {
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  return JSON.parse(new TextDecoder().decode(bytes.subarray(20, 20 + dv.getUint32(12, true))));
}

for (const [upAxis, unit] of [["Z_UP", 0.0254], ["Y_UP", 1.0], ["X_UP", 0.5]]) {
  const files = new Map([["meshes/test.dae", new TextEncoder().encode(makeBoxDae(upAxis, unit))]]);
  const res = await convertMeshToGlb("meshes/test.dae", files);
  const json = readGlbJson(res.glbBytes);
  const root = json.nodes[json.scenes[0].nodes[0]];
  // Must NEVER emit Rx(-90 deg) rotation on exported GLB root node
  if (root.rotation) {
    assert.ok(Math.abs(root.rotation[0]) < 1e-5 && Math.abs(root.rotation[3] - 1) < 1e-5);
  }
  // 3-component Collada UVW must be clamped to glTF 2.0 VEC2 for Bevy WebGPU
  const tcIdx = json.meshes[0].primitives[0].attributes.TEXCOORD_0;
  assert.equal(typeof tcIdx, "number", upAxis + " missing TEXCOORD_0");
  assert.equal(json.accessors[tcIdx].type, "VEC2", upAxis + " TEXCOORD_0 must be VEC2 (not VEC3)");
  const glbAabb = extractGlbGazeboAabb(res.glbBytes);
  assert.ok(Math.abs(res.aabbGz.size[0] - 2.0 * unit) < 1e-4, upAxis + " X size");
  assert.ok(Math.abs(res.aabbGz.size[1] - 1.0 * unit) < 1e-4, upAxis + " Y size");
  assert.ok(Math.abs(res.aabbGz.size[2] - 4.0 * unit) < 1e-4, upAxis + " Z height");
  assert.ok(Math.abs(res.aabbGz.min[2]) < 1e-4, upAxis + " Z base on ground");
  assert.ok(Math.abs(glbAabb.size[2] - 4.0 * unit) < 1e-4, upAxis + " GLB AABB Z height");
}

const obj = "v -1.0 -0.5 0.0\\nv 1.0 -0.5 0.0\\nv 1.0 0.5 3.0\\nv -1.0 0.5 3.0\\nf 1 2 3\\nf 1 3 4\\n";
{
  const files = new Map([["meshes/tower.obj", new TextEncoder().encode(obj)]]);
  const res = await convertMeshToGlb("meshes/tower.obj", files);
  const json = readGlbJson(res.glbBytes);
  const root = json.nodes[json.scenes[0].nodes[0]];
  assert.equal(root.rotation, undefined, "OBJ root must stay identity in Gazebo Z-up");
  const glbAabb = extractGlbGazeboAabb(res.glbBytes);
  assert.deepEqual(res.aabbGz.size.map((v) => +v.toFixed(3)), [2, 1, 3]);
  assert.deepEqual(res.aabbGz.center.map((v) => +v.toFixed(3)), [0, 0, 1.5]);
  assert.deepEqual(glbAabb.size.map((v) => +v.toFixed(3)), [2, 1, 3]);
}
console.log("MESH_ORIENTATION_OK");
`;

    const out = cp.execFileSync(process.execPath, ["--input-type=module", "-e", script], {
      encoding: "utf8",
      timeout: 15000,
    });
    expect(out).toContain("MESH_ORIENTATION_OK");
  });
});
