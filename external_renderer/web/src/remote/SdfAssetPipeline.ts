/**
 * Shared client-side SDF wrapping, balanced XML entity extraction, mesh
 * conversion (`.dae`/`.obj` -> `.glb`), AABB `<box>` collision replacement,
 * and `/__gz_virtual/` asset registration pipeline shared by both
 * `ZipWorldLoader` and `FuelWorldLoader`.
 */

import {
  clearVirtualAssets,
  registerVirtualAssets,
  VIRTUAL_ASSET_PREFIX,
  VirtualAssetEntry,
} from "./AssetResolver";
import { VirtualFileEntry } from "./ServerlessGazebo";

export interface GazeboAabb {
  min: [number, number, number];
  max: [number, number, number];
  size: [number, number, number];
  center: [number, number, number];
}

export interface ConvertedMeshResult {
  glbBytes: Uint8Array;
  aabbGz: GazeboAabb;
}

export type MeshConverterFn = (
  meshPath: string,
  filesByPath: Map<string, Uint8Array>,
) => Promise<ConvertedMeshResult>;

export interface LoadedCustomWorld {
  worldName: string;
  sdfXml: string;
  envMapUrl: string;
  cameraPose: string | null;
  virtualFiles: VirtualFileEntry[];
  virtualAssets?: ReadonlyMap<string, VirtualAssetEntry>;
  virtualAliasMap?: Readonly<Record<string, string>>;
  warnings: string[];
  convertedMeshes: string[];
  assetCount: number;
  uploadId: number;
}

export interface FinalizeSdfWorldOptions {
  worldName: string;
  expandedXml: string;
  rootDir: string;
  files: Map<string, Uint8Array>;
  warnings: string[];
  autoWrappedModel?: boolean;
  converterModuleUrl?: string;
  meshConverter?: MeshConverterFn;
  onProgress?: (stage: string, detail?: string) => void;
}

const MIME_BY_EXT: Readonly<Record<string, string>> = {
  glb: "model/gltf-binary",
  gltf: "model/gltf+json",
  bin: "application/octet-stream",
  stl: "model/stl",
  obj: "text/plain; charset=utf-8",
  mtl: "text/plain; charset=utf-8",
  dae: "model/vnd.collada+xml",
  png: "image/png",
  jpg: "image/jpeg",
  jpeg: "image/jpeg",
  webp: "image/webp",
  hdr: "image/vnd.radiance",
  exr: "image/x-exr",
  sdf: "application/xml; charset=utf-8",
  xml: "application/xml; charset=utf-8",
};

const REGISTERED_ASSET_EXTS = new Set([
  "glb",
  "gltf",
  "bin",
  "stl",
  "png",
  "jpg",
  "jpeg",
  "webp",
  "hdr",
  "exr",
]);

/**
 * Maximum size (bytes) of a dynamic `.stl` or `.obj` collision mesh shipped raw
 * into MuJoCo WASM MEMFS. Larger dynamic CAD meshes (such as Spot's 23 MB
 * 465k-triangle payload STL) exceed MuJoCo's Wasm compile heap and are
 * automatically replaced with exact Gazebo Z-up AABB `<box>` colliders.
 */
export const MAX_COLLISION_MESH_BYTES = 512 * 1024;

/**
 * Maximum size (bytes) of a `<static>` `.stl` or `.obj` collision mesh passed
 * through to the Wasm Worker so its concave static-mesh voxel decomposer
 * (`TryDecomposeConcaveStaticMesh`) can carve open walkable building interiors
 * instead of collapsing the building into a single solid AABB box.
 */
export const MAX_STATIC_COLLISION_MESH_BYTES = 4 * 1024 * 1024;

/**
 * Strips XML comments (`<!-- ... -->`) from SDF XML so commented-out `<include>`
 * or `<model>` blocks are never expanded or accidentally corrupted by nested
 * comments inside included models (e.g. Fuel `Jetty World`).
 */
export function stripXmlComments(xml: string): string {
  return xml.replace(/<!--[\s\S]*?-->/g, "");
}

/**
 * Fast, zero-dependency Gazebo Z-up AABB extractor for binary and ASCII `.stl`
 * meshes so oversized STL colliders can be replaced with exact AABB `<box>`
 * geometry without allocating Three.js scenes.
 */
export function extractStlGazeboAabb(stlBytes: Uint8Array): GazeboAabb | null {
  try {
    if (stlBytes.byteLength < 15) return null;
    const dv = new DataView(
      stlBytes.buffer,
      stlBytes.byteOffset,
      stlBytes.byteLength,
    );
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;

    let isBinary = false;
    let triCount = 0;
    if (stlBytes.byteLength >= 84) {
      triCount = dv.getUint32(80, true);
      const expected = 84 + triCount * 50;
      if (triCount > 0 && expected <= stlBytes.byteLength && expected + 64 >= stlBytes.byteLength) {
        isBinary = true;
      }
    }

    if (isBinary) {
      let off = 84;
      for (let i = 0; i < triCount; i++) {
        off += 12; // normal
        for (let v = 0; v < 3; v++) {
          const x = dv.getFloat32(off, true);
          const y = dv.getFloat32(off + 4, true);
          const z = dv.getFloat32(off + 8, true);
          if (x < minX) minX = x;
          if (x > maxX) maxX = x;
          if (y < minY) minY = y;
          if (y > maxY) maxY = y;
          if (z < minZ) minZ = z;
          if (z > maxZ) maxZ = z;
          off += 12;
        }
        off += 2;
      }
    } else {
      const text = new TextDecoder("utf-8").decode(stlBytes);
      const re =
        /vertex\s+([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s+([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s+([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)/gi;
      let m: RegExpExecArray | null;
      while ((m = re.exec(text)) !== null) {
        const x = Number(m[1]);
        const y = Number(m[2]);
        const z = Number(m[3]);
        if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
        if (z < minZ) minZ = z;
        if (z > maxZ) maxZ = z;
      }
    }

    if (!Number.isFinite(minX) || !Number.isFinite(maxX)) return null;
    return {
      min: [minX, minY, minZ],
      max: [maxX, maxY, maxZ],
      size: [
        Math.max(0.02, maxX - minX),
        Math.max(0.02, maxY - minY),
        Math.max(0.02, maxZ - minZ),
      ],
      center: [
        0.5 * (minX + maxX),
        0.5 * (minY + maxY),
        0.5 * (minZ + maxZ),
      ],
    };
  } catch {
    return null;
  }
}

let nextUploadSeq = 1;
let cachedConverterPromise: Promise<MeshConverterFn> | null = null;

export function extOf(p: string): string {
  const base = p.split("/").pop() || "";
  const idx = base.lastIndexOf(".");
  return idx >= 0 ? base.slice(idx + 1).toLowerCase() : "";
}

export function dirnamePosix(p: string): string {
  const idx = p.lastIndexOf("/");
  return idx >= 0 ? p.slice(0, idx) : "";
}

export function normalizePosixPath(raw: string): string | null {
  const cleaned = raw
    .replace(/\\/g, "/")
    .replace(/^\/+/, "")
    .split("?")[0]
    .split("#")[0];
  if (!cleaned || cleaned.includes("\0")) return null;
  const parts = cleaned.split("/");
  const stack: string[] = [];
  for (const part of parts) {
    if (!part || part === ".") continue;
    if (part === "..") return null;
    stack.push(part);
  }
  return stack.length > 0 ? stack.join("/") : null;
}

export function joinRelativePosix(baseDir: string, rel: string): string | null {
  const cleaned = rel
    .replace(/\\/g, "/")
    .split("?")[0]
    .split("#")[0];
  if (!cleaned || cleaned.includes("\0")) return null;
  const combined =
    baseDir && !cleaned.startsWith("/") ? `${baseDir}/${cleaned}` : cleaned;
  const stack: string[] = [];
  for (const part of combined.split("/")) {
    if (!part || part === ".") continue;
    if (part === "..") {
      if (stack.length === 0) return null;
      stack.pop();
    } else {
      stack.push(part);
    }
  }
  return stack.length > 0 ? stack.join("/") : null;
}

export function sanitizeWorldName(raw: string): string {
  const cleaned = raw
    .replace(/\.zip$/i, "")
    .replace(/[^a-zA-Z0-9_-]+/g, "_")
    .replace(/^_+|_+$/g, "");
  return cleaned || "uploaded_world";
}

export function guessMime(p: string): string {
  return MIME_BY_EXT[extOf(p)] || "application/octet-stream";
}

/**
 * Sanitizes Collada `.dae` XML produced by Assimp/MeshLab exporters that emit
 * unescaped `<`, `>`, or bare `&` inside quoted XML attribute values (such as
 * Velodyne VLP-16 `<node id="<STL_BINARY>" name="<STL_BINARY>">`), which would
 * otherwise cause browser strict `DOMParser` / `THREE.ColladaLoader` to return `null`.
 */
export function sanitizeColladaXml(xml: string): string {
  const cleaned = xml
    .replace(/^\uFEFF/, "")
    .replace(/[\x00-\x08\x0B\x0C\x0E-\x1F]/g, "");

  return cleaned.replace(
    /<(?!!--|!\[CDATA\[)(?:[^>"']|"[^"]*"|'[^']*')*>/g,
    (tag) =>
      tag.replace(
        /(\b[\w:.-]+\s*=\s*)(["'])((?:(?!\2)[\s\S])*)\2/g,
        (_full, prefix: string, quote: string, val: string) => {
          const escaped = val
            .replace(/&(?!#(?:\d+|x[0-9a-fA-F]+);|[a-zA-Z][\w.-]*;)/g, "&amp;")
            .replace(/</g, "&lt;")
            .replace(/>/g, "&gt;");
          return `${prefix}${quote}${escaped}${quote}`;
        },
      ),
  );
}

export function resolvePathInFileMap(
  rawUri: string,
  baseDir: string,
  files: Map<string, Uint8Array>,
): string | null {
  const trimmed = (rawUri || "").trim();
  if (!trimmed || /^https?:\/\//i.test(trimmed) || trimmed.startsWith("data:")) {
    return null;
  }

  let decoded = trimmed;
  try {
    decoded = decodeURIComponent(trimmed);
  } catch {
    decoded = trimmed;
  }

  const stripped = decoded
    .replace(/^(?:file|model|package):\/\//i, "")
    .replace(/\\/g, "/")
    .replace(/^\/+/, "");
  if (!stripped) return null;

  const candidates: string[] = [];
  if (baseDir && !/^(?:file|model|package):\/\//i.test(decoded)) {
    const joined = joinRelativePosix(baseDir, stripped);
    if (joined) candidates.push(joined);
  }
  const norm = normalizePosixPath(stripped);
  if (norm) candidates.push(norm);

  // 1. Exact path match
  for (const c of candidates) {
    if (files.has(c)) return c;
  }

  // 2. Suffix match (handles zips wrapped in a top-level folder or Fuel prefixes)
  const lowerCandidates = candidates.map((c) => c.toLowerCase());
  const suffixHits: string[] = [];
  for (const k of files.keys()) {
    const lk = k.toLowerCase();
    for (const lc of lowerCandidates) {
      if (lk === lc || lk.endsWith("/" + lc)) {
        suffixHits.push(k);
        break;
      }
    }
  }
  if (suffixHits.length > 0) {
    suffixHits.sort((a, b) => a.length - b.length);
    return suffixHits[0];
  }

  // 3. Unique basename fallback
  const baseName = (stripped.split("/").pop() || "").toLowerCase();
  if (baseName) {
    const baseHits: string[] = [];
    for (const k of files.keys()) {
      if ((k.split("/").pop() || "").toLowerCase() === baseName) {
        baseHits.push(k);
      }
    }
    if (baseHits.length === 1) {
      return baseHits[0];
    }
  }

  return null;
}

/**
 * Extracts the first top-level balanced XML element matching one of `tagNames`
 * (correctly skipping XML comments and preserving nested elements with the same
 * tag name, such as nested `<model>` inside `<model>`).
 */
export function extractFirstBalancedElement(
  xml: string,
  tagNames: readonly string[] = ["model", "light", "actor"],
): { tagName: string; xml: string } | null {
  // Mask XML comments with spaces of identical length so indices stay exact.
  const masked = xml.replace(/<!--[\s\S]*?-->/g, (m) => " ".repeat(m.length));
  const tagAlt = tagNames.join("|");
  const openRe = new RegExp(`<(${tagAlt})\\b[^>]*>`, "i");
  const startMatch = openRe.exec(masked);
  if (!startMatch) return null;

  const tagName = startMatch[1].toLowerCase();
  const startIdx = startMatch.index;
  if (startMatch[0].endsWith("/>")) {
    return { tagName, xml: xml.slice(startIdx, startIdx + startMatch[0].length) };
  }

  const tokenRe = new RegExp(`<\\/?${tagName}\\b[^>]*>`, "gi");
  tokenRe.lastIndex = startIdx;
  let depth = 0;
  let tok: RegExpExecArray | null;
  while ((tok = tokenRe.exec(masked)) !== null) {
    const raw = tok[0];
    if (raw.startsWith("</")) {
      depth--;
      if (depth === 0) {
        return {
          tagName,
          xml: xml.slice(startIdx, tok.index + raw.length),
        };
      }
    } else if (!raw.endsWith("/>")) {
      depth++;
    }
  }
  return null;
}

export function extractFirstModelBlock(sdfXml: string): string | null {
  const hit = extractFirstBalancedElement(sdfXml, ["model"]);
  return hit ? hit.xml : null;
}

export function wrapStandaloneModelInWorld(
  modelSdfXml: string,
  fallbackName: string,
): { worldName: string; worldXml: string } {
  const entity = extractFirstBalancedElement(modelSdfXml, ["model", "actor", "light"]);
  if (!entity) {
    throw new Error("SDF file does not contain a <world> or <model> element.");
  }
  let entityBlock = entity.xml;

  // Lift standalone articulated models whose links extend below z = 0 (e.g.
  // quadrupeds like Spot with feet at z = -0.69 m) so they spawn cleanly above
  // the studio ground_plane instead of intersecting the floor.
  if (entity.tagName === "model") {
    const openEnd = entityBlock.indexOf(">");
    if (openEnd >= 0) {
      const body = entityBlock.slice(openEnd + 1);
      const firstChildIdx = body.search(/<(?:link|joint|model|plugin)\b/i);
      const preamble = firstChildIdx >= 0 ? body.slice(0, firstChildIdx) : body;
      const hasTopPose = /<pose\b[^>]*>[\s\S]*?<\/pose>/i.test(preamble);
      if (!hasTopPose) {
        let minLinkZ = 0;
        const linkPoseRe = /<link\b[^>]*>\s*<pose\b[^>]*>([^<]+)<\/pose>/gi;
        let lm: RegExpExecArray | null;
        while ((lm = linkPoseRe.exec(body)) !== null) {
          const nums = lm[1].trim().split(/\s+/).map(Number);
          if (nums.length >= 3 && Number.isFinite(nums[2]) && nums[2] < minLinkZ) {
            minLinkZ = nums[2];
          }
        }
        if (minLinkZ < -0.02) {
          const liftZ = (-minLinkZ + 0.02).toFixed(4);
          entityBlock =
            entityBlock.slice(0, openEnd + 1) +
            `\n      <pose>0 0 ${liftZ} 0 0 0</pose>` +
            body;
        }
      }
    }
  }

  const nameMatch = entityBlock.match(
    /<(?:model|actor|light)\b[^>]*\bname\s*=\s*["']([^"']+)["']/i,
  );
  const worldName = sanitizeWorldName(
    nameMatch ? `${nameMatch[1]}_world` : fallbackName,
  );
  const worldXml = `<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="${worldName}">
    <physics name="default" type="mujoco">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>3.6 -3.6 2.5 0 0.44 2.356</pose>
      </camera>
    </gui>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.88 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.45 0.35 -0.82</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>24 24</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>24 24</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.35 0.38 0.42 1</ambient>
            <diffuse>0.48 0.52 0.58 1</diffuse>
            <specular>0.08 0.08 0.08 1</specular>
          </material>
        </visual>
      </link>
    </model>
    ${entityBlock}
  </world>
</sdf>`;
  return { worldName, worldXml };
}

export function rewriteRelativeUrisInXml(
  xml: string,
  baseDir: string,
  files: Map<string, Uint8Array>,
): string {
  if (!baseDir) return xml;
  return xml.replace(
    /(<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)\b[^>]*>)([^<]+)(<\/(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)>)/gi,
    (full, openTag, rawVal, closeTag) => {
      const trimmed = rawVal.trim();
      if (
        !trimmed ||
        /^(?:model|file|package|https?):\/\//i.test(trimmed) ||
        trimmed.startsWith("/")
      ) {
        return full;
      }
      const resolved = resolvePathInFileMap(trimmed, baseDir, files);
      return resolved ? `${openTag}${resolved}${closeTag}` : full;
    },
  );
}

export function applyIncludeOverridesToEntity(
  entityXml: string,
  tagName: string,
  overrideName: string | null,
  overridePose: string | null,
  overrideStatic: string | null,
): string {
  let out = entityXml;
  const escapedTag = tagName.replace(/[^a-z]/gi, "") || "model";
  const openTagEnd = out.indexOf(">");
  if (openTagEnd < 0) return out;

  if (overrideName) {
    const safeName = overrideName.replace(/"/g, "&quot;");
    const openTag = out.slice(0, openTagEnd + 1);
    if (/\bname\s*=\s*["'][^"']*["']/i.test(openTag)) {
      out =
        openTag.replace(
          new RegExp(`(<${escapedTag}\\b[^>]*\\bname\\s*=\\s*)(["'])[^"']*\\2`, "i"),
          `$1"${safeName}"`,
        ) + out.slice(openTagEnd + 1);
    } else {
      out =
        openTag.replace(
          new RegExp(`<${escapedTag}\\b`, "i"),
          `<${escapedTag} name="${safeName}"`,
        ) + out.slice(openTagEnd + 1);
    }
  }

  const openEnd = out.indexOf(">");
  if (openEnd < 0) return out;
  const header = out.slice(0, openEnd + 1);
  let body = out.slice(openEnd + 1);

  if (overridePose) {
    const firstChildIdx = body.search(/<(?:link|joint|model|plugin|visual|collision)\b/i);
    const preamble = firstChildIdx >= 0 ? body.slice(0, firstChildIdx) : body;
    const rest = firstChildIdx >= 0 ? body.slice(firstChildIdx) : "";
    if (/<pose\b[^>]*>[\s\S]*?<\/pose>/i.test(preamble)) {
      body =
        preamble.replace(
          /<pose\b[^>]*>[\s\S]*?<\/pose>/i,
          `<pose>${overridePose}</pose>`,
        ) + rest;
    } else {
      body = `\n      <pose>${overridePose}</pose>${body}`;
    }
  }

  if (overrideStatic && escapedTag.toLowerCase() === "model") {
    const firstChildIdx = body.search(/<(?:link|joint|model|plugin)\b/i);
    const preamble = firstChildIdx >= 0 ? body.slice(0, firstChildIdx) : body;
    const rest = firstChildIdx >= 0 ? body.slice(firstChildIdx) : "";
    if (/<static\b[^>]*>[\s\S]*?<\/static>/i.test(preamble)) {
      body =
        preamble.replace(
          /<static\b[^>]*>[\s\S]*?<\/static>/i,
          `<static>${overrideStatic}</static>`,
        ) + rest;
    } else {
      body = `\n      <static>${overrideStatic}</static>${body}`;
    }
  }

  return header + body;
}

function mulMat4(a: Float64Array, b: Float64Array): Float64Array {
  const out = new Float64Array(16);
  for (let c = 0; c < 4; c++) {
    const c4 = c * 4;
    const b0 = b[c4];
    const b1 = b[c4 + 1];
    const b2 = b[c4 + 2];
    const b3 = b[c4 + 3];
    out[c4] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
    out[c4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
    out[c4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
    out[c4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
  }
  return out;
}

function gltfNodeLocalMatrix(node: any): Float64Array {
  if (Array.isArray(node?.matrix) && node.matrix.length === 16) {
    return Float64Array.from(node.matrix.map(Number));
  }
  const t = Array.isArray(node?.translation) ? node.translation : [0, 0, 0];
  const r = Array.isArray(node?.rotation) ? node.rotation : [0, 0, 0, 1];
  const s = Array.isArray(node?.scale) ? node.scale : [1, 1, 1];
  const x = Number(r[0]) || 0;
  const y = Number(r[1]) || 0;
  const z = Number(r[2]) || 0;
  const w = Number(r[3] ?? 1);
  const sx = Number(s[0] ?? 1);
  const sy = Number(s[1] ?? 1);
  const sz = Number(s[2] ?? 1);
  const x2 = x + x;
  const y2 = y + y;
  const z2 = z + z;
  const xx = x * x2;
  const xy = x * y2;
  const xz = x * z2;
  const yy = y * y2;
  const yz = y * z2;
  const zz = z * z2;
  const wx = w * x2;
  const wy = w * y2;
  const wz = w * z2;

  const m = new Float64Array(16);
  m[0] = (1 - (yy + zz)) * sx;
  m[1] = (xy + wz) * sx;
  m[2] = (xz - wy) * sx;
  m[3] = 0;
  m[4] = (xy - wz) * sy;
  m[5] = (1 - (xx + zz)) * sy;
  m[6] = (yz + wx) * sy;
  m[7] = 0;
  m[8] = (xz + wy) * sz;
  m[9] = (yz - wx) * sz;
  m[10] = (1 - (xx + yy)) * sz;
  m[11] = 0;
  m[12] = Number(t[0]) || 0;
  m[13] = Number(t[1]) || 0;
  m[14] = Number(t[2]) || 0;
  m[15] = 1;
  return m;
}

export function extractGlbGazeboAabb(glbBytes: Uint8Array): GazeboAabb | null {
  try {
    if (glbBytes.byteLength < 28) return null;
    const dv = new DataView(
      glbBytes.buffer,
      glbBytes.byteOffset,
      glbBytes.byteLength,
    );
    if (dv.getUint32(0, true) !== 0x46546c67) return null; // "glTF"
    const jsonLen = dv.getUint32(12, true);
    if (20 + jsonLen > glbBytes.byteLength) return null;
    const json = JSON.parse(
      new TextDecoder("utf-8").decode(glbBytes.subarray(20, 20 + jsonLen)),
    );
    const accessors = Array.isArray(json.accessors) ? json.accessors : [];
    const meshes = Array.isArray(json.meshes) ? json.meshes : [];
    const nodes = Array.isArray(json.nodes) ? json.nodes : [];

    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;

    const expandMesh = (meshIdx: number, worldMat: Float64Array | null) => {
      const mesh = meshes[meshIdx];
      if (!mesh) return;
      for (const prim of mesh.primitives || []) {
        const posIdx = prim.attributes?.POSITION;
        if (typeof posIdx !== "number") continue;
        const acc = accessors[posIdx];
        if (!acc || !Array.isArray(acc.min) || !Array.isArray(acc.max)) continue;
        const xs = [Number(acc.min[0]), Number(acc.max[0])];
        const ys = [Number(acc.min[1]), Number(acc.max[1])];
        const zs = [Number(acc.min[2]), Number(acc.max[2])];
        if (!worldMat) {
          minX = Math.min(minX, xs[0]);
          minY = Math.min(minY, ys[0]);
          minZ = Math.min(minZ, zs[0]);
          maxX = Math.max(maxX, xs[1]);
          maxY = Math.max(maxY, ys[1]);
          maxZ = Math.max(maxZ, zs[1]);
        } else {
          for (const px of xs) {
            for (const py of ys) {
              for (const pz of zs) {
                const tx = worldMat[0] * px + worldMat[4] * py + worldMat[8] * pz + worldMat[12];
                const ty = worldMat[1] * px + worldMat[5] * py + worldMat[9] * pz + worldMat[13];
                const tz = worldMat[2] * px + worldMat[6] * py + worldMat[10] * pz + worldMat[14];
                minX = Math.min(minX, tx);
                minY = Math.min(minY, ty);
                minZ = Math.min(minZ, tz);
                maxX = Math.max(maxX, tx);
                maxY = Math.max(maxY, ty);
                maxZ = Math.max(maxZ, tz);
              }
            }
          }
        }
      }
    };

    if (nodes.length > 0) {
      const identity = new Float64Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
      const sceneIdx = typeof json.scene === "number" ? json.scene : 0;
      const scene = Array.isArray(json.scenes) ? json.scenes[sceneIdx] : null;
      let rootNodeIds: number[] = Array.isArray(scene?.nodes) ? scene.nodes : [];
      if (rootNodeIds.length === 0) {
        const childSet = new Set<number>();
        for (const n of nodes) {
          if (Array.isArray(n?.children)) {
            for (const c of n.children) childSet.add(c);
          }
        }
        rootNodeIds = nodes
          .map((_: any, idx: number) => idx)
          .filter((idx: number) => !childSet.has(idx));
      }
      const walk = (nodeIdx: number, parentMat: Float64Array, depth: number) => {
        if (depth > 32 || nodeIdx < 0 || nodeIdx >= nodes.length) return;
        const node = nodes[nodeIdx];
        const worldMat = mulMat4(parentMat, gltfNodeLocalMatrix(node));
        if (typeof node?.mesh === "number") {
          expandMesh(node.mesh, worldMat);
        }
        if (Array.isArray(node?.children)) {
          for (const childIdx of node.children) {
            walk(childIdx, worldMat, depth + 1);
          }
        }
      };
      for (const rootId of rootNodeIds) {
        walk(rootId, identity, 0);
      }
    } else {
      for (let i = 0; i < meshes.length; i++) {
        expandMesh(i, null);
      }
    }

    if (!Number.isFinite(minX) || !Number.isFinite(maxX)) return null;
    // Both Bevy WebGPU and Filament WebGL2 spawn `.glb` meshes with identity
    // rotation directly in Gazebo Z-up space, so node-transformed GLB bounds
    // map 1:1 to Gazebo (gx, gy, gz) with no Y/Z axis swap.
    const gxMin = minX;
    const gxMax = maxX;
    const gyMin = minY;
    const gyMax = maxY;
    const gzMin = minZ;
    const gzMax = maxZ;
    return {
      min: [gxMin, gyMin, gzMin],
      max: [gxMax, gyMax, gzMax],
      size: [
        Math.max(0.02, gxMax - gxMin),
        Math.max(0.02, gyMax - gyMin),
        Math.max(0.02, gzMax - gzMin),
      ],
      center: [
        0.5 * (gxMin + gxMax),
        0.5 * (gyMin + gyMax),
        0.5 * (gzMin + gzMax),
      ],
    };
  } catch {
    return null;
  }
}

export function rewriteGltfRelativeUris(
  gltfBytes: Uint8Array,
  gltfPath: string,
  uploadPrefix: string,
  files: Map<string, Uint8Array>,
): Uint8Array {
  try {
    const json = JSON.parse(new TextDecoder("utf-8").decode(gltfBytes));
    const dir = dirnamePosix(gltfPath);
    let mutated = false;

    const rewriteUri = (u: string): string => {
      if (!u || u.startsWith("data:") || /^https?:\/\//i.test(u)) return u;
      const resolved = resolvePathInFileMap(u, dir, files);
      if (resolved) {
        mutated = true;
        return `${uploadPrefix}${resolved}`;
      }
      return u;
    };

    if (Array.isArray(json.buffers)) {
      for (const b of json.buffers) {
        if (typeof b.uri === "string") b.uri = rewriteUri(b.uri);
      }
    }
    if (Array.isArray(json.images)) {
      for (const img of json.images) {
        if (typeof img.uri === "string") img.uri = rewriteUri(img.uri);
      }
    }
    if (!mutated) return gltfBytes;
    return new TextEncoder().encode(JSON.stringify(json));
  } catch {
    return gltfBytes;
  }
}

function parseScaleTuple(meshBlock: string): [number, number, number] {
  const m = meshBlock.match(/<scale\b[^>]*>([^<]+)<\/scale>/i);
  if (!m) return [1, 1, 1];
  const nums = m[1].trim().split(/\s+/).map(Number);
  if (nums.length >= 3 && nums.every((n) => Number.isFinite(n) && n !== 0)) {
    return [Math.abs(nums[0]), Math.abs(nums[1]), Math.abs(nums[2])];
  }
  return [1, 1, 1];
}

function offsetCollisionPose(
  collisionXml: string,
  dx: number,
  dy: number,
  dz: number,
): string {
  if (Math.abs(dx) + Math.abs(dy) + Math.abs(dz) < 1e-4) {
    return collisionXml;
  }
  const openEnd = collisionXml.indexOf(">");
  if (openEnd < 0) return collisionXml;
  const header = collisionXml.slice(0, openEnd + 1);
  const body = collisionXml.slice(openEnd + 1);

  const poseMatch = body.match(/<pose\b([^>]*)>([^<]+)<\/pose>/i);
  if (poseMatch) {
    const nums = poseMatch[2].trim().split(/\s+/).map(Number);
    if (nums.length >= 3 && nums.every(Number.isFinite)) {
      const rx = nums[3] ?? 0;
      const ry = nums[4] ?? 0;
      const rz = nums[5] ?? 0;
      const nextPose = `<pose${poseMatch[1]}>${(nums[0] + dx).toFixed(5)} ${(nums[1] + dy).toFixed(5)} ${(nums[2] + dz).toFixed(5)} ${rx} ${ry} ${rz}</pose>`;
      return header + body.replace(poseMatch[0], nextPose);
    }
  }
  return `${header}\n          <pose>${dx.toFixed(5)} ${dy.toFixed(5)} ${dz.toFixed(5)} 0 0 0</pose>${body}`;
}

export async function loadLazyMeshConverter(
  moduleUrl: string,
): Promise<MeshConverterFn> {
  if (!cachedConverterPromise) {
    const resolvedUrl =
      typeof window !== "undefined" &&
      window.location &&
      moduleUrl.startsWith("/")
        ? new URL(moduleUrl, window.location.origin).href
        : moduleUrl;
    // Prevent Rollup/TS static bundler from trying to inline the lazy module.
    const dynamicImport = Function("u", "return import(u)") as (
      u: string,
    ) => Promise<any>;
    cachedConverterPromise = dynamicImport(resolvedUrl).then((mod) => {
      if (!mod || typeof mod.convertMeshToGlb !== "function") {
        throw new Error(
          `Mesh converter module at ${resolvedUrl} does not export convertMeshToGlb.`,
        );
      }
      return mod.convertMeshToGlb as MeshConverterFn;
    });
  }
  return cachedConverterPromise;
}

/**
 * Computes a crisp 3/4 studio Gazebo Z-up framing camera pose for a standalone
 * auto-wrapped model based on its scaled visual AABB.
 */
export function computeAutoFrameCameraPose(aabb: GazeboAabb): string {
  const [cx, cy, cz] = aabb.center;
  const [sx, sy, sz] = aabb.size;
  const radius = Math.max(0.15, 0.5 * Math.hypot(sx, sy, sz));
  const dist = Math.max(1.5, Math.min(18.0, radius * 3.1));

  const px = cx + 0.68 * dist;
  const py = cy - 0.68 * dist;
  const pz = Math.max(0.45, cz + 0.48 * dist);

  const dx = cx - px;
  const dy = cy - py;
  const dz = cz - pz;
  const yaw = Math.atan2(dy, dx);
  const pitch = Math.atan2(-dz, Math.hypot(dx, dy));

  return `${px.toFixed(3)} ${py.toFixed(3)} ${pz.toFixed(3)} 0 ${pitch.toFixed(4)} ${yaw.toFixed(4)}`;
}

function buildScopedFilesForMesh(
  meshPath: string,
  allFiles: Map<string, Uint8Array>,
): Map<string, Uint8Array> {
  // Isolate Fuel models (`fuel/<owner>/<name>/...`) so two Fuel models with
  // identical texture basenames never collide during Collada/OBJ conversion.
  const fuelPrefixMatch = meshPath.match(/^(fuel\/[^/]+\/[^/]+\/)/);
  if (!fuelPrefixMatch) {
    return allFiles;
  }
  const prefix = fuelPrefixMatch[1];
  const scoped = new Map<string, Uint8Array>();
  for (const [k, v] of allFiles.entries()) {
    if (k.startsWith(prefix)) {
      scoped.set(k, v);
    }
  }
  return scoped.size > 0 ? scoped : allFiles;
}

export function extractGuiCameraPose(sdfXml: string): string | null {
  const guiCamMatch = sdfXml.match(
    /<gui\b[^>]*>[\s\S]*?<camera\b[^>]*>[\s\S]*?<pose\b[^>]*>([^<]+)<\/pose>[\s\S]*?<\/camera>[\s\S]*?<\/gui>/i,
  );
  if (guiCamMatch && guiCamMatch[1]) {
    return guiCamMatch[1].trim();
  }
  // Gazebo MinimalScene / GzScene3D uses `<camera_pose>` inside `<gui>`.
  const guiCamPoseMatch = sdfXml.match(
    /<gui\b[^>]*>[\s\S]*?<camera_pose\b[^>]*>([^<]+)<\/camera_pose>[\s\S]*?<\/gui>/i,
  );
  if (guiCamPoseMatch && guiCamPoseMatch[1]) {
    return guiCamPoseMatch[1].trim();
  }
  return null;
}

/**
 * Shared Steps 3–9 of world finalization:
 *  - Discovers & converts all referenced `.dae`/`.obj` meshes to binary `.glb`
 *    (deduplicated by path, scoped per Fuel model to avoid texture collisions).
 *  - Replaces `.dae`/`.glb` `<collision><geometry><mesh>` with scaled AABB `<box>`
 *    colliders while keeping `.stl`/`.obj` collision meshes for MuJoCo MEMFS.
 *  - Rewrites visual mesh & texture URIs to `/__gz_virtual/<uploadId>/...`.
 *  - Extracts `<gui>` camera pose (or auto-frames standalone wrapped models).
 *  - Clears prior virtual assets & registers all new virtual assets in RAM.
 */
export async function finalizeSdfWorldAssets(
  opts: FinalizeSdfWorldOptions,
): Promise<LoadedCustomWorld> {
  const { worldName, rootDir, files, warnings, onProgress } = opts;
  let expandedXml = stripXmlComments(opts.expandedXml);

  // Ensure the world has at least one <light> so Fuel worlds missing a Sun aren't pitch-black.
  if (/<world\b/i.test(expandedXml) && !/<light\b/i.test(expandedXml)) {
    const fallbackSun = `
    <light type="directional" name="auto_sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.88 0.88 0.86 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.45 0.35 -0.82</direction>
    </light>`;
    expandedXml = expandedXml.replace(/(<world\b[^>]*>)/i, `$1${fallbackSun}`);
  }

  // 1. Discover all referenced .dae / .obj meshes AND visual .stl meshes (deduplicated!).
  const uploadId = nextUploadSeq++;
  const uploadPrefix = `${VIRTUAL_ASSET_PREFIX}${uploadId}/`;
  const referencedConvertible = new Set<string>();
  const uriTagRe =
    /<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)\b[^>]*>([^<]+)<\//gi;

  let m: RegExpExecArray | null;
  while ((m = uriTagRe.exec(expandedXml)) !== null) {
    const resolved = resolvePathInFileMap(m[1].trim(), rootDir, files);
    if (!resolved) continue;
    const ext = extOf(resolved);
    if (ext === "dae" || ext === "obj") {
      referencedConvertible.add(resolved);
    }
  }
  // Visual .stl meshes must also be converted to binary .glb because neither
  // Bevy WebGPU nor Filament WebGL2 loads raw .stl visuals directly.
  const visualBlockRe = /<visual\b[^>]*>[\s\S]*?<\/visual>/gi;
  let visMatch: RegExpExecArray | null;
  while ((visMatch = visualBlockRe.exec(expandedXml)) !== null) {
    const innerRe = /<uri\b[^>]*>([^<]+)<\/uri>/gi;
    let um: RegExpExecArray | null;
    while ((um = innerRe.exec(visMatch[0])) !== null) {
      const resolved = resolvePathInFileMap(um[1].trim(), rootDir, files);
      if (resolved && extOf(resolved) === "stl") {
        referencedConvertible.add(resolved);
      }
    }
  }

  // 2. Convert referenced .dae / .obj / visual .stl meshes to binary .glb via lazy module.
  const convertedByPath = new Map<
    string,
    { virtualGlbPath: string; glbBytes: Uint8Array; aabbGz: GazeboAabb }
  >();
  const convertedMeshes: string[] = [];

  if (referencedConvertible.size > 0) {
    const converterUrl =
      opts.converterModuleUrl ?? "/dist/gzweb-mesh-converter.module.js";
    onProgress?.(
      `Loading mesh converter (${referencedConvertible.size} unique mesh(es))…`,
    );
    const convertFn =
      opts.meshConverter ?? (await loadLazyMeshConverter(converterUrl));

    let doneCount = 0;
    for (const meshPath of referencedConvertible) {
      doneCount++;
      onProgress?.(
        `Converting ${meshPath.split("/").pop()} -> .glb (${doneCount}/${referencedConvertible.size})…`,
        meshPath,
      );
      const scopedFiles = buildScopedFilesForMesh(meshPath, files);
      const res = await convertFn(meshPath, scopedFiles);
      const stem = meshPath.replace(/\.(?:dae|obj|stl)$/i, "");
      const virtualGlbPath = `${uploadPrefix}${stem}.glb`;
      convertedByPath.set(meshPath, {
        virtualGlbPath,
        glbBytes: res.glbBytes,
        aabbGz: res.aabbGz,
      });
      convertedMeshes.push(meshPath);
    }
  }

  // 3. Build in-memory virtual asset store & alias table.
  const virtualStore = new Map<string, VirtualAssetEntry>();
  const aliasMap: Record<string, string> = {};
  const basenameCounts = new Map<string, string[]>();
  const virtualFiles: VirtualFileEntry[] = [];
  let detectedEnvMapUrl = "";

  const registerAlias = (filePath: string, virtualUrl: string) => {
    aliasMap[virtualUrl] = virtualUrl;
    aliasMap[filePath] = virtualUrl;
    aliasMap[`model://${filePath}`] = virtualUrl;
    if (!filePath.startsWith("fuel/")) {
      const slashIdx = filePath.indexOf("/");
      if (slashIdx > 0) {
        const sub = filePath.slice(slashIdx + 1);
        if (sub && !aliasMap[sub]) {
          aliasMap[sub] = virtualUrl;
          aliasMap[`model://${sub}`] = virtualUrl;
        }
      }
    }
    const base = filePath.split("/").pop() || "";
    if (base) {
      const list = basenameCounts.get(base) || [];
      list.push(virtualUrl);
      basenameCounts.set(base, list);
    }
  };

  for (const [filePath, conv] of convertedByPath.entries()) {
    virtualStore.set(conv.virtualGlbPath, {
      bytes: conv.glbBytes,
      mime: "model/gltf-binary",
    });
    registerAlias(filePath, conv.virtualGlbPath);
    const glbPath = filePath.replace(/\.(?:dae|obj|stl)$/i, ".glb");
    registerAlias(glbPath, conv.virtualGlbPath);
  }

  for (const [filePath, rawBytes] of files.entries()) {
    const ext = extOf(filePath);
    if (!REGISTERED_ASSET_EXTS.has(ext)) continue;
    // Skip registering raw .stl in renderer virtualStore when converted to .glb.
    if (ext === "stl" && convertedByPath.has(filePath)) continue;

    const virtualUrl = `${uploadPrefix}${filePath}`;
    const finalBytes =
      ext === "gltf"
        ? rewriteGltfRelativeUris(rawBytes, filePath, uploadPrefix, files)
        : rawBytes;
    virtualStore.set(virtualUrl, {
      bytes: finalBytes,
      mime: guessMime(filePath),
    });
    registerAlias(filePath, virtualUrl);

    if ((ext === "hdr" || ext === "exr") && !detectedEnvMapUrl) {
      detectedEnvMapUrl = virtualUrl;
    }
  }

  for (const [base, urls] of basenameCounts.entries()) {
    const uniq = Array.from(new Set(urls));
    if (uniq.length === 1 && !aliasMap[base]) {
      aliasMap[base] = uniq[0];
    }
  }

  // Optional: compute combined scaled visual AABB for standalone wrapped models
  // so small models (Construction Cone) and large models (Forklift/Spot) frame crisply.
  let wrappedModelAabb: GazeboAabb | null = null;
  if (opts.autoWrappedModel) {
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;
    // Account for top-level wrapped model Z lift if present.
    let modelOffsetZ = 0;
    const wrappedModelPose = expandedXml.match(
      /<model\b[^>]*>\s*<pose\b[^>]*>([^<]+)<\/pose>/i,
    );
    if (wrappedModelPose) {
      const nums = wrappedModelPose[1].trim().split(/\s+/).map(Number);
      if (nums.length >= 3 && Number.isFinite(nums[2])) {
        modelOffsetZ = nums[2];
      }
    }
    const visMeshRe =
      /<visual\b[^>]*>[\s\S]*?<mesh\b[^>]*>([\s\S]*?)<\/mesh>[\s\S]*?<\/visual>/gi;
    let vm: RegExpExecArray | null;
    while ((vm = visMeshRe.exec(expandedXml)) !== null) {
      const meshInner = vm[1];
      const u = meshInner.match(/<uri\b[^>]*>([^<]+)<\/uri>/i);
      if (!u) continue;
      const p = resolvePathInFileMap(u[1].trim(), rootDir, files);
      if (!p) continue;
      let aabb = convertedByPath.get(p)?.aabbGz ?? null;
      if (!aabb && extOf(p) === "glb") {
        aabb = extractGlbGazeboAabb(files.get(p)!);
      }
      if (!aabb) continue;
      const sc = parseScaleTuple(meshInner);
      minX = Math.min(minX, aabb.min[0] * sc[0]);
      minY = Math.min(minY, aabb.min[1] * sc[1]);
      minZ = Math.min(minZ, aabb.min[2] * sc[2] + modelOffsetZ);
      maxX = Math.max(maxX, aabb.max[0] * sc[0]);
      maxY = Math.max(maxY, aabb.max[1] * sc[1]);
      maxZ = Math.max(maxZ, aabb.max[2] * sc[2] + modelOffsetZ);
    }
    if (Number.isFinite(minX) && Number.isFinite(maxX)) {
      wrappedModelAabb = {
        min: [minX, minY, minZ],
        max: [maxX, maxY, maxZ],
        size: [
          Math.max(0.05, maxX - minX),
          Math.max(0.05, maxY - minY),
          Math.max(0.05, maxZ - minZ),
        ],
        center: [
          0.5 * (minX + maxX),
          0.5 * (minY + maxY),
          0.5 * (minZ + maxZ),
        ],
      };
    }
  }

  // 4. Rewrite <collision> mesh colliders (.dae/.glb/.gltf AND oversized
  //    .stl/.obj -> exact AABB <box>) while preserving compact dynamic (<=512 KiB)
  //    and static building (<=4 MiB) .stl/.obj collision meshes for MuJoCo MEMFS
  //    (letting the worker's concave static-mesh voxel decomposer preserve open
  //    walkable interiors), and stash finalized <collision> blocks so Step 5 only
  //    rewrites visual/material URIs.
  const staticRanges: Array<[number, number]> = [];
  const modelRe = /<model\b[^>]*>[\s\S]*?<\/model>/gi;
  let mm: RegExpExecArray | null;
  while ((mm = modelRe.exec(expandedXml)) !== null) {
    if (/<static\b[^>]*>\s*(?:true|1)\s*<\/static>/i.test(mm[0])) {
      staticRanges.push([mm.index, mm.index + mm[0].length]);
    }
  }
  const isOffsetInStaticModel = (offset: number): boolean => {
    for (const [s, e] of staticRanges) {
      if (offset >= s && offset < e) return true;
    }
    return false;
  };

  const keptCollisionMeshes = new Set<string>();
  const stashedCollisions: string[] = [];
  expandedXml = expandedXml.replace(
    /<collision\b[^>]*>[\s\S]*?<\/collision>/gi,
    (collisionBlock, offset: number) => {
      let processed = collisionBlock;
      const geomMatch = collisionBlock.match(
        /<geometry\b[^>]*>[\s\S]*?<mesh\b[^>]*>[\s\S]*?<\/mesh>[\s\S]*?<\/geometry>/i,
      );
      if (geomMatch) {
        const meshBlock = geomMatch[0];
        const uriMatch = meshBlock.match(/<uri\b[^>]*>([^<]+)<\/uri>/i);
        if (uriMatch) {
          const rawUri = uriMatch[1].trim();
          const filePath = resolvePathInFileMap(rawUri, rootDir, files);
          if (filePath) {
            const ext = extOf(filePath);
            const rawBytes = files.get(filePath);
            const byteLimit = isOffsetInStaticModel(offset)
              ? MAX_STATIC_COLLISION_MESH_BYTES
              : MAX_COLLISION_MESH_BYTES;
            const isCompactPhysicsMesh =
              (ext === "stl" || ext === "obj") &&
              rawBytes !== undefined &&
              rawBytes.byteLength <= byteLimit;
            if (isCompactPhysicsMesh) {
              keptCollisionMeshes.add(filePath);
              processed = collisionBlock.replace(
                uriMatch[0],
                `<uri>${filePath}</uri>`,
              );
            } else {
              let aabb: GazeboAabb | null =
                convertedByPath.get(filePath)?.aabbGz ?? null;
              if (!aabb && ext === "glb" && rawBytes) {
                aabb = extractGlbGazeboAabb(rawBytes);
              } else if (!aabb && ext === "stl" && rawBytes) {
                aabb = extractStlGazeboAabb(rawBytes);
              }
              if ((ext === "stl" || ext === "obj") && rawBytes && rawBytes.byteLength > byteLimit) {
                const mb = (rawBytes.byteLength / (1024 * 1024)).toFixed(1);
                warnings.push(
                  `Replaced oversized collision mesh "${filePath}" (${mb} MB) with exact AABB box collider for MuJoCo Wasm stability.`,
                );
              }
              if (aabb) {
                const scale = parseScaleTuple(meshBlock);
                const sx = Math.max(0.02, aabb.size[0] * scale[0]);
                const sy = Math.max(0.02, aabb.size[1] * scale[1]);
                const sz = Math.max(0.02, aabb.size[2] * scale[2]);
                const cx = aabb.center[0] * scale[0];
                const cy = aabb.center[1] * scale[1];
                const cz = aabb.center[2] * scale[2];

                const boxGeom = `<geometry><box><size>${sx.toFixed(5)} ${sy.toFixed(5)} ${sz.toFixed(5)}</size></box></geometry>`;
                let updated = collisionBlock.replace(geomMatch[0], boxGeom);
                updated = offsetCollisionPose(updated, cx, cy, cz);
                processed = updated;
              }
            }
          }
        }
      }
      const token = `__GZ_STASHED_COLLISION_${stashedCollisions.length}__`;
      stashedCollisions.push(processed);
      return token;
    },
  );

  // Only ship referenced, compact collision meshes to MuJoCo Worker MEMFS.
  for (const filePath of keptCollisionMeshes) {
    const rawBytes = files.get(filePath);
    if (rawBytes) {
      virtualFiles.push({ path: filePath, bytes: rawBytes });
    }
  }

  // 5. Rewrite visual mesh & texture URIs in SDF to direct `/__gz_virtual/<id>/...` URLs.
  expandedXml = expandedXml.replace(
    /(<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)\b[^>]*>)([^<]+)(<\/(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)>)/gi,
    (full, openTag, rawVal, closeTag) => {
      const trimmed = rawVal.trim();
      const filePath = resolvePathInFileMap(trimmed, rootDir, files);
      if (!filePath) return full;

      const conv = convertedByPath.get(filePath);
      if (conv) {
        return `${openTag}${conv.virtualGlbPath}${closeTag}`;
      }
      const virtualUrl = `${uploadPrefix}${filePath}`;
      if (virtualStore.has(virtualUrl)) {
        return `${openTag}${virtualUrl}${closeTag}`;
      }
      return full;
    },
  );

  // Restore finalized <collision> blocks untouched.
  for (let i = 0; i < stashedCollisions.length; i++) {
    expandedXml = expandedXml.replace(
      `__GZ_STASHED_COLLISION_${i}__`,
      () => stashedCollisions[i],
    );
  }

  // 6. Determine initial camera pose (auto-frame standalone wrapped models or read <gui>).
  let cameraPose: string | null = null;
  if (opts.autoWrappedModel && wrappedModelAabb) {
    cameraPose = computeAutoFrameCameraPose(wrappedModelAabb);
    expandedXml = expandedXml.replace(
      /(<camera\b[^>]*name\s*=\s*["']user_camera["'][^>]*>\s*<pose>)[^<]+(<\/pose>)/i,
      `$1${cameraPose}$2`,
    );
  } else {
    cameraPose = extractGuiCameraPose(expandedXml);
  }

  // 7. Replace prior virtual assets cleanly & register new virtual assets.
  clearVirtualAssets();
  registerVirtualAssets(virtualStore, aliasMap);

  return {
    worldName,
    sdfXml: expandedXml,
    envMapUrl: detectedEnvMapUrl,
    cameraPose,
    virtualFiles,
    virtualAssets: virtualStore,
    virtualAliasMap: aliasMap,
    warnings,
    convertedMeshes,
    assetCount: virtualStore.size,
    uploadId,
  };
}
