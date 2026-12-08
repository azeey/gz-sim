/**
 * Lazy-loaded Three.js Collada (`.dae`) & Wavefront (`.obj` + `.mtl`) -> binary
 * glTF 2.0 (`.glb`) converter + Gazebo Z-up AABB calculator.
 *
 * Bundled as a separate standalone ES module (`dist/gzweb-mesh-converter.module.js`)
 * so `dist/gzweb-remote.module.js` remains tiny and Three.js-free until a user
 * uploads a `.zip` world containing `.dae` or `.obj` meshes.
 */

import * as THREE from "three";
import { ColladaLoader } from "three/examples/jsm/loaders/ColladaLoader";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader";
import { MTLLoader } from "three/examples/jsm/loaders/MTLLoader";
import { GLTFExporter } from "three/examples/jsm/exporters/GLTFExporter";
import { sanitizeColladaXml } from "./SdfAssetPipeline";

export { sanitizeColladaXml };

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

const MIME_BY_EXT: Record<string, string> = {
  png: "image/png",
  jpg: "image/jpeg",
  jpeg: "image/jpeg",
  webp: "image/webp",
  gif: "image/gif",
  bmp: "image/bmp",
  svg: "image/svg+xml",
  mtl: "text/plain; charset=utf-8",
};

function normalizeRelPath(p: string): string {
  const cleaned = p
    .replace(/^(?:file|model|package):\/\//i, "")
    .replace(/\\/g, "/")
    .split("?")[0]
    .split("#")[0];
  const parts = cleaned.split("/");
  const stack: string[] = [];
  for (const part of parts) {
    if (!part || part === ".") continue;
    if (part === "..") {
      if (stack.length > 0) stack.pop();
    } else {
      stack.push(part);
    }
  }
  return stack.join("/");
}

function dirnamePosix(p: string): string {
  const idx = p.lastIndexOf("/");
  return idx >= 0 ? p.slice(0, idx) : "";
}

function guessMime(filePath: string): string {
  const ext = (filePath.split(".").pop() || "").toLowerCase();
  return MIME_BY_EXT[ext] || "application/octet-stream";
}

function findEntryInZip(
  rawUrl: string,
  baseDir: string,
  filesByPath: Map<string, Uint8Array>,
): { path: string; bytes: Uint8Array } | null {
  if (!rawUrl || rawUrl.startsWith("blob:") || rawUrl.startsWith("data:")) {
    return null;
  }
  let decoded = rawUrl;
  try {
    decoded = decodeURIComponent(rawUrl);
  } catch {
    decoded = rawUrl;
  }

  const candidates: string[] = [];
  const norm = normalizeRelPath(decoded);
  if (norm) candidates.push(norm);
  if (baseDir && !decoded.startsWith("/") && !/^[a-z]+:\/\//i.test(decoded)) {
    const joined = normalizeRelPath(`${baseDir}/${decoded}`);
    if (joined) candidates.unshift(joined);
  }

  // 1. Exact path match
  for (const c of candidates) {
    const hit = filesByPath.get(c);
    if (hit) return { path: c, bytes: hit };
  }

  // 2. Suffix match (case-insensitive)
  const lowerCandidates = candidates.map((c) => c.toLowerCase());
  for (const [k, v] of filesByPath.entries()) {
    const lk = k.toLowerCase();
    for (const lc of lowerCandidates) {
      if (lk === lc || lk.endsWith("/" + lc)) {
        return { path: k, bytes: v };
      }
    }
  }

  // 3. Basename fallback (case-insensitive)
  const baseName = (norm.split("/").pop() || "").toLowerCase();
  if (baseName) {
    for (const [k, v] of filesByPath.entries()) {
      const kb = (k.split("/").pop() || "").toLowerCase();
      if (kb === baseName) {
        return { path: k, bytes: v };
      }
    }
  }

  return null;
}

async function waitForTexturesLoaded(root: THREE.Object3D): Promise<void> {
  const textures = new Set<THREE.Texture>();
  const matProps = [
    "map",
    "normalMap",
    "roughnessMap",
    "metalnessMap",
    "emissiveMap",
    "bumpMap",
    "aoMap",
    "alphaMap",
    "specularMap",
  ] as const;

  const inspectMat = (mat: any) => {
    if (!mat) return;
    for (const prop of matProps) {
      const tex = mat[prop];
      if (tex && tex.isTexture) {
        textures.add(tex);
      }
    }
  };

  root.traverse((obj: any) => {
    if (obj.isMesh && obj.material) {
      if (Array.isArray(obj.material)) {
        obj.material.forEach(inspectMat);
      } else {
        inspectMat(obj.material);
      }
    }
  });

  const waits: Promise<void>[] = [];
  for (const tex of textures) {
    const img: any = tex.image;
    if (!img) continue;
    if (typeof HTMLImageElement !== "undefined" && img instanceof HTMLImageElement) {
      if (img.complete) {
        if (img.naturalWidth > 0 && typeof img.decode === "function") {
          waits.push(img.decode().catch(() => {}));
        }
        // If img.complete && naturalWidth === 0, load already failed; skip waiting.
      } else {
        waits.push(
          new Promise<void>((resolve) => {
            const timer = setTimeout(resolve, 4000);
            const done = () => {
              clearTimeout(timer);
              resolve();
            };
            img.addEventListener("load", done, { once: true });
            img.addEventListener("error", done, { once: true });
          }),
        );
      }
    }
  }

  if (waits.length > 0) {
    await Promise.all(waits);
  }
}

function validTextureOrNull(tex: any): THREE.Texture | null {
  if (!tex || !tex.isTexture) return null;
  const img: any = tex.image;
  if (!img) return null;
  if (typeof HTMLImageElement !== "undefined" && img instanceof HTMLImageElement) {
    return img.complete && img.naturalWidth > 0 && img.naturalHeight > 0
      ? (tex as THREE.Texture)
      : null;
  }
  const w = Number(img.width ?? img.videoWidth ?? 0);
  const h = Number(img.height ?? img.videoHeight ?? 0);
  return w > 0 && h > 0 ? (tex as THREE.Texture) : null;
}

const STANDARD_TEX_SLOTS = [
  "map",
  "normalMap",
  "bumpMap",
  "emissiveMap",
  "roughnessMap",
  "metalnessMap",
  "aoMap",
  "alphaMap",
  "lightMap",
  "envMap",
] as const;

function upgradeMaterialsToStandard(root: THREE.Object3D): void {
  const converted = new Map<THREE.Material, THREE.Material>();

  const convertOne = (mat: THREE.Material): THREE.Material => {
    const cached = converted.get(mat);
    if (cached) return cached;

    if ((mat as any).isMeshStandardMaterial) {
      const sm = mat as THREE.MeshStandardMaterial;
      for (const slot of STANDARD_TEX_SLOTS) {
        const cur = (sm as any)[slot];
        if (cur && !validTextureOrNull(cur)) {
          (sm as any)[slot] = null;
        }
      }
      if (sm.map) sm.map.encoding = THREE.sRGBEncoding;
      if (sm.emissiveMap) sm.emissiveMap.encoding = THREE.sRGBEncoding;
      converted.set(mat, sm);
      return sm;
    }

    const src = mat as any;
    let roughness = 0.65;
    if (typeof src.shininess === "number" && Number.isFinite(src.shininess)) {
      roughness = Math.max(
        0.18,
        Math.min(0.92, 1.0 - Math.sqrt(Math.max(0, src.shininess) / 128) * 0.75),
      );
    }

    const std = new THREE.MeshStandardMaterial({
      name: src.name || "",
      color: src.color ? src.color.clone() : new THREE.Color(0xffffff),
      map: validTextureOrNull(src.map),
      normalMap: validTextureOrNull(src.normalMap),
      bumpMap: validTextureOrNull(src.bumpMap),
      roughnessMap: validTextureOrNull(src.roughnessMap),
      metalnessMap: validTextureOrNull(src.metalnessMap),
      aoMap: validTextureOrNull(src.aoMap),
      alphaMap: validTextureOrNull(src.alphaMap),
      emissive: src.emissive ? src.emissive.clone() : new THREE.Color(0x000000),
      emissiveMap: validTextureOrNull(src.emissiveMap),
      opacity: typeof src.opacity === "number" ? src.opacity : 1.0,
      transparent: Boolean(src.transparent || (typeof src.opacity === "number" && src.opacity < 0.999)),
      alphaTest: typeof src.alphaTest === "number" ? src.alphaTest : 0,
      side: src.side ?? THREE.FrontSide,
      vertexColors: Boolean(src.vertexColors),
      metalness: 0.05,
      roughness,
    });
    if (std.map) {
      std.map.encoding = THREE.sRGBEncoding;
      std.map.needsUpdate = true;
    }
    if (std.emissiveMap) {
      std.emissiveMap.encoding = THREE.sRGBEncoding;
      std.emissiveMap.needsUpdate = true;
    }
    converted.set(mat, std);
    return std;
  };

  const toRemove: THREE.Object3D[] = [];
  root.traverse((obj: any) => {
    if (obj.isLight || obj.isCamera) {
      toRemove.push(obj);
      return;
    }
    if (obj.isMesh) {
      if (obj.geometry) {
        if (!obj.geometry.attributes?.normal) {
          obj.geometry.computeVertexNormals();
        }
        // glTF 2.0 strictly requires VEC2 for TEXCOORD_0 / TEXCOORD_1. Collada
        // meshes exported from 3ds Max (e.g. Fuel Construction Cone) often carry
        // 3-component UVW coords (`itemSize === 3`), which Bevy WebGPU rejects.
        for (const uvAttrName of ["uv", "uv2"] as const) {
          const attr = obj.geometry.attributes?.[uvAttrName];
          if (attr && attr.itemSize > 2) {
            const count = attr.count;
            const uv2 = new Float32Array(count * 2);
            for (let i = 0; i < count; i++) {
              uv2[i * 2] = attr.getX(i);
              uv2[i * 2 + 1] = attr.getY(i);
            }
            obj.geometry.setAttribute(
              uvAttrName,
              new THREE.BufferAttribute(uv2, 2),
            );
          }
        }
      }
      if (Array.isArray(obj.material)) {
        obj.material = obj.material.map(convertOne);
      } else if (obj.material) {
        obj.material = convertOne(obj.material);
      } else {
        obj.material = new THREE.MeshStandardMaterial({
          color: 0xd0d7e2,
          roughness: 0.65,
          metalness: 0.05,
        });
      }
    }
  });

  for (const obj of toRemove) {
    obj.parent?.remove(obj);
  }
}

function computeGazeboZUpAabb(rootGz: THREE.Object3D): GazeboAabb {
  rootGz.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(rootGz);
  if (box.isEmpty()) {
    return {
      min: [-0.25, -0.25, -0.25],
      max: [0.25, 0.25, 0.25],
      size: [0.5, 0.5, 0.5],
      center: [0, 0, 0],
    };
  }

  // `rootGz` is already normalized into Gazebo Z-up (matching both Bevy WebGPU
  // and Filament WebGL2, which spawn `.glb` meshes with identity rotation in
  // Gazebo Z-up space).
  const gxMin = box.min.x;
  const gxMax = box.max.x;
  const gyMin = box.min.y;
  const gyMax = box.max.y;
  const gzMin = box.min.z;
  const gzMax = box.max.z;

  const sx = Math.max(0.02, gxMax - gxMin);
  const sy = Math.max(0.02, gyMax - gyMin);
  const sz = Math.max(0.02, gzMax - gzMin);
  const cx = 0.5 * (gxMin + gxMax);
  const cy = 0.5 * (gyMin + gyMax);
  const cz = 0.5 * (gzMin + gzMax);

  return {
    min: [gxMin, gyMin, gzMin],
    max: [gxMax, gyMax, gzMax],
    size: [sx, sy, sz],
    center: [cx, cy, cz],
  };
}

/**
 * Fast, direct binary & ASCII STL -> binary glTF 2.0 (`.glb`) converter in
 * Gazebo Z-up coordinates. Avoids Three.js scene/GC overhead even on dense
 * 450k-triangle CAD STLs (e.g. Spot payload).
 */
function convertStlToGlb(rawBytes: Uint8Array): ConvertedMeshResult {
  const dv = new DataView(
    rawBytes.buffer,
    rawBytes.byteOffset,
    rawBytes.byteLength,
  );

  let positions: Float32Array;
  let normals: Float32Array;
  let vertexCount = 0;

  // Binary STL detection: >= 84 bytes and exact (or <=) triangle byte length,
  // avoiding false positives on ASCII files starting with "solid".
  let isBinary = false;
  let binTriCount = 0;
  if (rawBytes.byteLength >= 84) {
    binTriCount = dv.getUint32(80, true);
    const expectedLen = 84 + binTriCount * 50;
    if (binTriCount > 0 && expectedLen <= rawBytes.byteLength && expectedLen + 64 >= rawBytes.byteLength) {
      isBinary = true;
    }
  }

  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;

  if (isBinary) {
    vertexCount = binTriCount * 3;
    positions = new Float32Array(vertexCount * 3);
    normals = new Float32Array(vertexCount * 3);
    let off = 84;
    let outIdx = 0;
    for (let t = 0; t < binTriCount; t++) {
      let nx = dv.getFloat32(off, true);
      let ny = dv.getFloat32(off + 4, true);
      let nz = dv.getFloat32(off + 8, true);
      off += 12;

      const x0 = dv.getFloat32(off, true);
      const y0 = dv.getFloat32(off + 4, true);
      const z0 = dv.getFloat32(off + 8, true);
      const x1 = dv.getFloat32(off + 12, true);
      const y1 = dv.getFloat32(off + 16, true);
      const z1 = dv.getFloat32(off + 20, true);
      const x2 = dv.getFloat32(off + 24, true);
      const y2 = dv.getFloat32(off + 28, true);
      const z2 = dv.getFloat32(off + 32, true);
      off += 38; // 36 bytes vertices + 2 bytes attribute count

      let nLen = Math.hypot(nx, ny, nz);
      if (!Number.isFinite(nLen) || nLen < 1e-6) {
        const ax = x1 - x0;
        const ay = y1 - y0;
        const az = z1 - z0;
        const bx = x2 - x0;
        const by = y2 - y0;
        const bz = z2 - z0;
        nx = ay * bz - az * by;
        ny = az * bx - ax * bz;
        nz = ax * by - ay * bx;
        nLen = Math.hypot(nx, ny, nz);
      }
      if (Number.isFinite(nLen) && nLen > 1e-6) {
        nx /= nLen;
        ny /= nLen;
        nz /= nLen;
      } else {
        nx = 0;
        ny = 0;
        nz = 1;
      }

      if (x0 < minX) minX = x0;
      if (x0 > maxX) maxX = x0;
      if (y0 < minY) minY = y0;
      if (y0 > maxY) maxY = y0;
      if (z0 < minZ) minZ = z0;
      if (z0 > maxZ) maxZ = z0;

      if (x1 < minX) minX = x1;
      if (x1 > maxX) maxX = x1;
      if (y1 < minY) minY = y1;
      if (y1 > maxY) maxY = y1;
      if (z1 < minZ) minZ = z1;
      if (z1 > maxZ) maxZ = z1;

      if (x2 < minX) minX = x2;
      if (x2 > maxX) maxX = x2;
      if (y2 < minY) minY = y2;
      if (y2 > maxY) maxY = y2;
      if (z2 < minZ) minZ = z2;
      if (z2 > maxZ) maxZ = z2;

      positions[outIdx] = x0;
      positions[outIdx + 1] = y0;
      positions[outIdx + 2] = z0;
      positions[outIdx + 3] = x1;
      positions[outIdx + 4] = y1;
      positions[outIdx + 5] = z1;
      positions[outIdx + 6] = x2;
      positions[outIdx + 7] = y2;
      positions[outIdx + 8] = z2;

      normals[outIdx] = nx;
      normals[outIdx + 1] = ny;
      normals[outIdx + 2] = nz;
      normals[outIdx + 3] = nx;
      normals[outIdx + 4] = ny;
      normals[outIdx + 5] = nz;
      normals[outIdx + 6] = nx;
      normals[outIdx + 7] = ny;
      normals[outIdx + 8] = nz;
      outIdx += 9;
    }
  } else {
    const text = new TextDecoder("utf-8").decode(rawBytes);
    const posArr: number[] = [];
    const normArr: number[] = [];
    const vertRe =
      /vertex\s+([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s+([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s+([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)/gi;
    let m: RegExpExecArray | null;
    while ((m = vertRe.exec(text)) !== null) {
      const x = Number(m[1]);
      const y = Number(m[2]);
      const z = Number(m[3]);
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      posArr.push(x, y, z);
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }
    const triCount = Math.floor(posArr.length / 9);
    vertexCount = triCount * 3;
    positions = new Float32Array(vertexCount * 3);
    normals = new Float32Array(vertexCount * 3);
    for (let t = 0; t < triCount; t++) {
      const b = t * 9;
      const x0 = posArr[b], y0 = posArr[b + 1], z0 = posArr[b + 2];
      const x1 = posArr[b + 3], y1 = posArr[b + 4], z1 = posArr[b + 5];
      const x2 = posArr[b + 6], y2 = posArr[b + 7], z2 = posArr[b + 8];
      let nx = (y1 - y0) * (z2 - z0) - (z1 - z0) * (y2 - y0);
      let ny = (z1 - z0) * (x2 - x0) - (x1 - x0) * (z2 - z0);
      let nz = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
      const l = Math.hypot(nx, ny, nz);
      if (l > 1e-6) {
        nx /= l;
        ny /= l;
        nz /= l;
      } else {
        nx = 0;
        ny = 0;
        nz = 1;
      }
      for (let i = 0; i < 9; i++) positions[b + i] = posArr[b + i];
      normArr.push(nx, ny, nz, nx, ny, nz, nx, ny, nz);
    }
    normals.set(normArr);
  }

  if (vertexCount === 0 || !Number.isFinite(minX)) {
    throw new Error("STL mesh contains no valid triangles.");
  }

  const posBytes = positions.byteLength;
  const normBytes = normals.byteLength;
  const binLen = posBytes + normBytes;
  const binPad = (4 - (binLen % 4)) % 4;
  const binChunkLen = binLen + binPad;

  const gltfJson = {
    asset: { version: "2.0", generator: "gzweb-stl-to-glb" },
    scene: 0,
    scenes: [{ nodes: [0] }],
    nodes: [{ mesh: 0, name: "stl_root" }],
    materials: [
      {
        name: "stl_default",
        pbrMetallicRoughness: {
          baseColorFactor: [0.22, 0.28, 0.38, 1.0],
          metallicFactor: 0.15,
          roughnessFactor: 0.55,
        },
        doubleSided: true,
      },
    ],
    buffers: [{ byteLength: binLen }],
    bufferViews: [
      { buffer: 0, byteOffset: 0, byteLength: posBytes, target: 34962 },
      { buffer: 0, byteOffset: posBytes, byteLength: normBytes, target: 34962 },
    ],
    accessors: [
      {
        bufferView: 0,
        componentType: 5126,
        count: vertexCount,
        type: "VEC3",
        min: [minX, minY, minZ],
        max: [maxX, maxY, maxZ],
      },
      {
        bufferView: 1,
        componentType: 5126,
        count: vertexCount,
        type: "VEC3",
      },
    ],
    meshes: [
      {
        primitives: [
          {
            attributes: { POSITION: 0, NORMAL: 1 },
            material: 0,
          },
        ],
      },
    ],
  };

  const jsonRaw = new TextEncoder().encode(JSON.stringify(gltfJson));
  const jsonPad = (4 - (jsonRaw.byteLength % 4)) % 4;
  const jsonChunkLen = jsonRaw.byteLength + jsonPad;
  const totalBytes = 12 + 8 + jsonChunkLen + 8 + binChunkLen;
  const out = new Uint8Array(totalBytes);
  const outDv = new DataView(out.buffer);

  // GLB Header
  outDv.setUint32(0, 0x46546c67, true); // "glTF"
  outDv.setUint32(4, 2, true);
  outDv.setUint32(8, totalBytes, true);

  // JSON Chunk
  outDv.setUint32(12, jsonChunkLen, true);
  outDv.setUint32(16, 0x4e4f534a, true); // "JSON"
  out.set(jsonRaw, 20);
  for (let i = 0; i < jsonPad; i++) out[20 + jsonRaw.byteLength + i] = 0x20;

  // BIN Chunk
  const binHdrOff = 20 + jsonChunkLen;
  outDv.setUint32(binHdrOff, binChunkLen, true);
  outDv.setUint32(binHdrOff + 4, 0x004e4942, true); // "BIN\0"
  out.set(new Uint8Array(positions.buffer, positions.byteOffset, posBytes), binHdrOff + 8);
  out.set(new Uint8Array(normals.buffer, normals.byteOffset, normBytes), binHdrOff + 8 + posBytes);

  return {
    glbBytes: out,
    aabbGz: {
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
    },
  };
}

/**
 * Converts a Collada `.dae`, Wavefront `.obj` (+ `.mtl`), or `.stl` file inside
 * an extracted archive to a self-contained binary `.glb` (`Uint8Array`) with
 * embedded PBR textures and returns its exact Gazebo Z-up AABB.
 */
export async function convertMeshToGlb(
  meshPath: string,
  filesByPath: Map<string, Uint8Array>,
): Promise<ConvertedMeshResult> {
  const rawBytes = filesByPath.get(meshPath);
  if (!rawBytes) {
    throw new Error(`Mesh file not found in zip: ${meshPath}`);
  }

  const ext = (meshPath.split(".").pop() || "").toLowerCase();
  if (ext === "stl") {
    return convertStlToGlb(rawBytes);
  }
  const meshDir = dirnamePosix(meshPath);
  const text = new TextDecoder("utf-8").decode(rawBytes);

  const createdBlobUrls: string[] = [];
  const blobCache = new Map<string, string>();

  const makeBlobUrl = (entryPath: string, bytes: Uint8Array): string => {
    const cached = blobCache.get(entryPath);
    if (cached) return cached;
    const copy = new Uint8Array(bytes.byteLength);
    copy.set(bytes);
    const url = URL.createObjectURL(
      new Blob([copy.buffer], { type: guessMime(entryPath) }),
    );
    blobCache.set(entryPath, url);
    createdBlobUrls.push(url);
    return url;
  };

  try {
    let managerStarted = false;
    let managerFinished = false;
    let resolveManagerDone: (() => void) | null = null;
    const manager = new THREE.LoadingManager();
    manager.onStart = () => {
      managerStarted = true;
      managerFinished = false;
    };
    manager.onLoad = () => {
      managerFinished = true;
      if (resolveManagerDone) {
        resolveManagerDone();
        resolveManagerDone = null;
      }
    };
    manager.setURLModifier((url: string) => {
      if (!url || url.startsWith("blob:") || url.startsWith("data:")) {
        return url;
      }
      const hit = findEntryInZip(url, meshDir, filesByPath);
      if (hit) {
        return makeBlobUrl(hit.path, hit.bytes);
      }
      // Missing optional texture referenced inside .dae/.mtl (e.g. Fuel model
      // omitting an image): fail locally with zero HTTP 404s so
      // upgradeMaterialsToStandard strips the dead texture before GLTFExporter.
      return "data:,";
    });

    let rootGz: THREE.Object3D;

    if (ext === "dae") {
      const loader = new ColladaLoader(manager);
      const sanitizedText = sanitizeColladaXml(text);
      const collada = loader.parse(sanitizedText, meshDir ? `${meshDir}/` : "");
      if (!collada || !collada.scene) {
        throw new Error(
          `ColladaLoader failed to parse "${meshPath}" (malformed or unsupported COLLADA XML).`,
        );
      }
      // Native Gazebo (gz-common ColladaLoader & AssimpLoader useIdentityRotation=true)
      // ignores COLLADA <up_axis> and keeps raw coordinates directly in Gazebo Z-up
      // while applying <unit meter="...">. Cancel THREE.ColladaLoader's automatic
      // Z_UP -> Y_UP Rx(-90°) root rotation while preserving collada.scene.scale so
      // Bevy WebGPU and Filament WebGL2 (which spawn .glb with identity in Gazebo Z-up)
      // render Z_UP/Y_UP/X_UP Fuel .dae models upright 1:1 with native Gazebo.
      collada.scene.quaternion.identity();
      rootGz = collada.scene;
    } else if (ext === "obj") {
      const objLoader = new OBJLoader(manager);
      const mtlMatch = text.match(/^\s*mtllib\s+(.+)$/im);
      if (mtlMatch && mtlMatch[1]) {
        const mtlName = mtlMatch[1].trim();
        const mtlHit = findEntryInZip(mtlName, meshDir, filesByPath);
        if (mtlHit) {
          const mtlText = new TextDecoder("utf-8").decode(mtlHit.bytes);
          const mtlLoader = new MTLLoader(manager);
          const mtlDir = dirnamePosix(mtlHit.path);
          const matCreator = mtlLoader.parse(mtlText, mtlDir ? `${mtlDir}/` : "");
          matCreator.preload();
          objLoader.setMaterials(matCreator);
        }
      }
      // Gazebo SDF OBJ meshes are authored directly in Gazebo Z-up; keep raw
      // identity orientation matching Bevy & Filament's Z-up glTF convention.
      rootGz = objLoader.parse(text);
    } else {
      throw new Error(`Unsupported mesh conversion extension: .${ext}`);
    }

    // Wait for all async LoadingManager texture fetches + HTMLImageElement decodes.
    if (managerStarted && !managerFinished) {
      await new Promise<void>((resolve) => {
        const timer = setTimeout(resolve, 4000);
        resolveManagerDone = () => {
          clearTimeout(timer);
          resolve();
        };
      });
    }
    await waitForTexturesLoaded(rootGz);

    upgradeMaterialsToStandard(rootGz);
    const aabbGz = computeGazeboZUpAabb(rootGz);

    const exporter = new GLTFExporter();
    const glbBuffer = await exporter.parseAsync(rootGz, {
      binary: true,
      onlyVisible: true,
      truncateDrawRange: true,
    });
    if (!(glbBuffer instanceof ArrayBuffer)) {
      throw new Error(`GLTFExporter did not return binary ArrayBuffer for ${meshPath}`);
    }
    const glbBytes = new Uint8Array(glbBuffer);
    if (
      glbBytes.byteLength < 20 ||
      glbBytes[0] !== 0x67 ||
      glbBytes[1] !== 0x6c ||
      glbBytes[2] !== 0x54 ||
      glbBytes[3] !== 0x46
    ) {
      throw new Error(`Invalid GLB output generated for ${meshPath}`);
    }

    return { glbBytes, aabbGz };
  } finally {
    for (const u of createdBlobUrls) {
      try {
        URL.revokeObjectURL(u);
      } catch {
        // Ignore revoke errors.
      }
    }
  }
}
