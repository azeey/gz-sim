#!/usr/bin/env node
/**
 * Builds the self-contained static site in `netlify-site/` ready for Netlify
 * deploy (and local testing via `serve_serverless.mjs --site-dir netlify-site`).
 *
 * Responsibilities:
 *  1. Copy `demo/`, `dist/gzweb-remote.module.js`, `pkg/` (Bevy Wasm),
 *     `filament_pkg/` (Filament Wasm), `wasm_sim/` (MuJoCo + upstream Gazebo
 *     systems Wasm worker), and `worlds/` (`*.sdf` + `manifest.json`).
 *  2. Scan all world SDFs + `manifest.json` + known preset HDRIs/meshes and
 *     copy ONLY referenced assets into `netlify-site/assets/<rel_path>`.
 *  3. Optimize oversized Warehouse GLB embedded textures (>10 MB) INSIDE
 *     `netlify-site/assets/` ONLY (never modifying original source files!)
 *     using macOS `/usr/bin/sips` while preserving lossless PNG normal maps
 *     and MASK/BLEND alpha textures, then self-validate every repacked GLB.
 *  4. Generate `netlify/edge-functions/lib/asset-map.ts` and
 *     `netlify-site/assets/asset-map.json` mapping every referenced `model://`,
 *     relative path, and unique basename to `/assets/<rel_path>`.
 *  5. Print exact file count, total size, optimization savings, and largest files.
 */

import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import cp from "node:child_process";
import { fileURLToPath } from "node:url";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const WEB_ROOT = path.resolve(__dirname, "..");
const EXT_ROOT = path.resolve(WEB_ROOT, "..");

const GLB_MAGIC = 0x46546c67; // "glTF"
const GLB_CHUNK_JSON = 0x4e4f534a; // "JSON"
const GLB_CHUNK_BIN = 0x004e4942; // "BIN\0"

const SIPS_BIN = "/usr/bin/sips";
const OPTIMIZE_MIN_BYTES = 10 * 1024 * 1024; // Optimize GLBs > 10 MB

// Preset-referenced assets outside SDF tags (HDRIs & fallback helmet).
const EXTRA_ASSET_URIS = [
  "DamagedHelmet.glb",
  "brown_photostudio_02_2k.hdr",
  "warehouse_probe.hdr",
];

function parseArgs(argv) {
  const opts = {
    outDir: path.join(WEB_ROOT, "netlify-site"),
    pkgDir: process.env.GZ_BEVY_PKG_DIR || "",
    filamentPkgDir: process.env.GZ_FILAMENT_PKG_DIR || "",
    wasmSimDir: process.env.GZ_WASM_SIM_DIR || "",
    worldsDir: process.env.GZ_WASM_WORLDS_DIR || "",
    assetRoots: [],
    optimize: true,
  };

  for (let i = 2; i < argv.length; i++) {
    const a = argv[i];
    if (a === "--out-dir" && argv[i + 1]) {
      opts.outDir = path.resolve(argv[++i]);
    } else if (a === "--pkg-dir" && argv[i + 1]) {
      opts.pkgDir = path.resolve(argv[++i]);
    } else if (a === "--filament-pkg-dir" && argv[i + 1]) {
      opts.filamentPkgDir = path.resolve(argv[++i]);
    } else if (a === "--wasm-sim-dir" && argv[i + 1]) {
      opts.wasmSimDir = path.resolve(argv[++i]);
    } else if (a === "--worlds-dir" && argv[i + 1]) {
      opts.worldsDir = path.resolve(argv[++i]);
    } else if (a === "--asset-root" && argv[i + 1]) {
      opts.assetRoots.push(path.resolve(argv[++i]));
    } else if (a === "--no-optimize") {
      opts.optimize = false;
    }
  }

  if (!opts.pkgDir && fs.existsSync(path.join(EXT_ROOT, "bevy_renderer/pkg"))) {
    opts.pkgDir = path.join(EXT_ROOT, "bevy_renderer/pkg");
  }
  if (
    !opts.filamentPkgDir &&
    fs.existsSync(path.join(EXT_ROOT, "filament_renderer/wasm_dist"))
  ) {
    opts.filamentPkgDir = path.join(EXT_ROOT, "filament_renderer/wasm_dist");
  }
  if (
    !opts.wasmSimDir &&
    fs.existsSync(path.join(EXT_ROOT, "wasm_build/dist"))
  ) {
    opts.wasmSimDir = path.join(EXT_ROOT, "wasm_build/dist");
  }
  if (
    !opts.worldsDir &&
    fs.existsSync(path.join(EXT_ROOT, "wasm_build/worlds"))
  ) {
    opts.worldsDir = path.join(EXT_ROOT, "wasm_build/worlds");
  }

  const candidateRoots = [
    ...opts.assetRoots,
    path.join(EXT_ROOT, "warehouse_case_study/study/upgraded_models"),
    path.join(EXT_ROOT, "warehouse_case_study/study"),
    path.join(EXT_ROOT, "examples/robotics_render_comparison/assets"),
    path.join(EXT_ROOT, "examples/robotics_render_comparison"),
    path.join(EXT_ROOT, "examples/gltf_showcase/assets"),
    opts.worldsDir,
    EXT_ROOT,
    path.resolve(EXT_ROOT, "../../../install/share/gz"),
    path.join(os.homedir(), ".gz/fuel"),
    ...(process.env.GZ_SIM_RESOURCE_PATH || "").split(path.delimiter),
  ];

  const seen = new Set();
  const canonicalRoots = [];
  for (const r of candidateRoots) {
    if (!r) continue;
    try {
      const real = fs.realpathSync(r);
      if (fs.statSync(real).isDirectory() && !seen.has(real)) {
        seen.add(real);
        canonicalRoots.push(real);
      }
    } catch {
      // Skip optional missing directories.
    }
  }
  opts.canonicalAssetRoots = canonicalRoots;
  return opts;
}

function fmtMB(bytes) {
  return `${(bytes / (1024 * 1024)).toFixed(2)} MB`;
}

function ensureDir(dir) {
  fs.mkdirSync(dir, { recursive: true });
}

function copyFileEnsured(src, dest) {
  ensureDir(path.dirname(dest));
  fs.copyFileSync(src, dest);
}

function copyMatchingFiles(srcDir, destDir, predicate = () => true) {
  if (!srcDir || !fs.existsSync(srcDir)) {
    throw new Error(`Required source directory not found: ${srcDir}`);
  }
  ensureDir(destDir);
  let count = 0;
  for (const ent of fs.readdirSync(srcDir, { withFileTypes: true })) {
    const src = path.join(srcDir, ent.name);
    const dest = path.join(destDir, ent.name);
    if (ent.isFile() && predicate(ent.name)) {
      fs.copyFileSync(src, dest);
      count++;
    }
  }
  return count;
}

function safeResolveUnder(rootDir, relPath) {
  if (!rootDir) return null;
  if (relPath.includes("\0") || relPath.includes("..")) return null;
  const canonicalRoot = fs.realpathSync(rootDir);
  const candidate = path.resolve(canonicalRoot, relPath.replace(/^\/+/, ""));
  try {
    const real = fs.realpathSync(candidate);
    if (real !== canonicalRoot && !real.startsWith(canonicalRoot + path.sep)) {
      return null;
    }
    return real;
  } catch {
    return null;
  }
}

function resolveAssetOnDisk(uri, roots) {
  let raw = (uri || "").trim();
  if (!raw || raw.includes("..") || raw.includes("\0")) return null;
  if (raw.startsWith("file://")) raw = raw.slice(7);

  if (path.isAbsolute(raw)) {
    try {
      const real = fs.realpathSync(raw);
      for (const root of roots) {
        if (real.startsWith(root + path.sep)) {
          return {
            fullPath: real,
            relPath: path.relative(root, real).split(path.sep).join("/"),
          };
        }
      }
    } catch {
      // Fall through to relative/basename lookup.
    }
  }

  const stripped = raw.replace(/^(model|package):\/\//, "").replace(/^\/+/, "");
  for (const root of roots) {
    const found = safeResolveUnder(root, stripped);
    if (found && fs.statSync(found).isFile()) {
      return {
        fullPath: found,
        relPath: path.relative(root, found).split(path.sep).join("/"),
      };
    }
  }

  const normStripped = stripped.split(path.sep).join("/");
  const targetBase = path.basename(stripped);
  function walk(dir, depth, matchSuffix) {
    if (depth > 6) return null;
    let entries;
    try {
      entries = fs.readdirSync(dir, { withFileTypes: true });
    } catch {
      return null;
    }
    for (const ent of entries) {
      if (
        ent.name === "target" ||
        ent.name === "node_modules" ||
        ent.name === ".git" ||
        ent.name === "study_bak"
      ) {
        continue;
      }
      const full = path.join(dir, ent.name);
      if (ent.isFile()) {
        if (matchSuffix) {
          const normFull = full.split(path.sep).join("/");
          if (normFull.endsWith("/" + normStripped)) return full;
        } else if (ent.name === targetBase) {
          return full;
        }
      } else if (ent.isDirectory()) {
        const sub = walk(full, depth + 1, matchSuffix);
        if (sub) return sub;
      }
    }
    return null;
  }

  for (const matchSuffix of [true, false]) {
    if (matchSuffix && !normStripped.includes("/")) continue;
    for (const root of roots) {
      const hit = walk(root, 0, matchSuffix);
      if (hit) {
        const real = fs.realpathSync(hit);
        if (real.startsWith(root + path.sep)) {
          return {
            fullPath: real,
            relPath: path.relative(root, real).split(path.sep).join("/"),
          };
        }
      }
    }
  }
  return null;
}

/**
 * Extract all asset URIs referenced by SDF XML tags and manifest.json.
 */
function discoverReferencedUris(worldsDir) {
  const uris = new Set(EXTRA_ASSET_URIS);
  const tagRegex =
    /<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)>([^<]+)<\//gi;

  for (const ent of fs.readdirSync(worldsDir, { withFileTypes: true })) {
    if (!ent.isFile()) continue;
    const full = path.join(worldsDir, ent.name);
    const text = fs.readFileSync(full, "utf8");
    if (ent.name.endsWith(".sdf") || ent.name.endsWith(".xml")) {
      let m;
      while ((m = tagRegex.exec(text)) !== null) {
        const val = m[1].trim();
        if (val && !val.startsWith("http://") && !val.startsWith("https://")) {
          uris.add(val);
        }
      }
    } else if (ent.name === "manifest.json") {
      const resolveRegex = /\/assets\/resolve\?uri=([^"&'\s]+)/g;
      let m;
      while ((m = resolveRegex.exec(text)) !== null) {
        try {
          uris.add(decodeURIComponent(m[1]).trim());
        } catch {
          uris.add(m[1].trim());
        }
      }
    }
  }
  return Array.from(uris).sort();
}

function inspectImageWithSips(filePath) {
  const out = cp.execFileSync(
    SIPS_BIN,
    ["-g", "pixelWidth", "-g", "pixelHeight", "-g", "hasAlpha", filePath],
    { encoding: "utf8" },
  );
  const width = Number(out.match(/pixelWidth:\s*(\d+)/)?.[1] || 0);
  const height = Number(out.match(/pixelHeight:\s*(\d+)/)?.[1] || 0);
  const hasAlpha = /hasAlpha:\s*yes/i.test(out);
  return { width, height, hasAlpha };
}

function validateGlbBuffer(buf, label) {
  if (buf.length < 28) {
    throw new Error(`${label}: GLB truncated (${buf.length} bytes)`);
  }
  const magic = buf.readUInt32LE(0);
  const version = buf.readUInt32LE(4);
  const totalLen = buf.readUInt32LE(8);
  if (magic !== GLB_MAGIC || version !== 2 || totalLen !== buf.length) {
    throw new Error(
      `${label}: invalid GLB header magic=0x${magic.toString(16)} version=${version} declared=${totalLen} actual=${buf.length}`,
    );
  }
  const jsonLen = buf.readUInt32LE(12);
  const jsonType = buf.readUInt32LE(16);
  if (jsonType !== GLB_CHUNK_JSON || jsonLen % 4 !== 0) {
    throw new Error(`${label}: invalid JSON chunk header`);
  }
  const json = JSON.parse(buf.subarray(20, 20 + jsonLen).toString("utf8"));

  const binHdrOff = 20 + jsonLen;
  const binLen = buf.readUInt32LE(binHdrOff);
  const binType = buf.readUInt32LE(binHdrOff + 4);
  const binDataOff = binHdrOff + 8;
  if (
    binType !== GLB_CHUNK_BIN ||
    binLen % 4 !== 0 ||
    binDataOff + binLen !== buf.length
  ) {
    throw new Error(`${label}: invalid BIN chunk header/length`);
  }
  if ((json.buffers?.[0]?.byteLength ?? -1) !== binLen) {
    throw new Error(`${label}: buffers[0].byteLength mismatch`);
  }

  const bvs = json.bufferViews || [];
  for (let i = 0; i < bvs.length; i++) {
    const bv = bvs[i];
    const off = bv.byteOffset || 0;
    const len = bv.byteLength || 0;
    if (off % 4 !== 0) {
      throw new Error(`${label}: bufferView[${i}] byteOffset ${off} not 4-byte aligned`);
    }
    if (off < 0 || len < 0 || off + len > binLen) {
      throw new Error(`${label}: bufferView[${i}] out of bounds (${off}+${len} > ${binLen})`);
    }
  }

  for (let i = 0; i < (json.images || []).length; i++) {
    const img = json.images[i];
    if (img.bufferView == null) continue;
    const bv = bvs[img.bufferView];
    const start = binDataOff + (bv.byteOffset || 0);
    if (img.mimeType === "image/png") {
      if (
        buf[start] !== 0x89 ||
        buf[start + 1] !== 0x50 ||
        buf[start + 2] !== 0x4e ||
        buf[start + 3] !== 0x47
      ) {
        throw new Error(`${label}: image[${i}] missing PNG magic bytes`);
      }
    } else if (img.mimeType === "image/jpeg") {
      if (buf[start] !== 0xff || buf[start + 1] !== 0xd8 || buf[start + 2] !== 0xff) {
        throw new Error(`${label}: image[${i}] missing JPEG magic bytes`);
      }
    }
  }
}

/**
 * Optimizes embedded textures inside a GLB file IN PLACE (called ONLY on
 * copied files inside `netlify-site/assets/`). Never touches geometry buffers
 * or vertex attributes; preserves lossless PNG normal maps and alpha-masked
 * textures; repacks BIN cleanly with 4-byte alignment and validates the output.
 */
function optimizeGlbInPlace(glbPath) {
  const beforeBytes = fs.statSync(glbPath).size;
  const baseName = path.basename(glbPath);

  // simple_warehouse.glb already ships 70x 1024px JPEGs + 18.9 MB geometry;
  // downscaling its embedded textures to 512px brings it comfortably under 25 MB.
  const isWarehouse = baseName === "simple_warehouse.glb";
  const maxDim = isWarehouse ? 512 : 1024;
  const jpegQuality = isWarehouse ? 82 : 86;

  const buf = fs.readFileSync(glbPath);
  const magic = buf.readUInt32LE(0);
  const version = buf.readUInt32LE(4);
  if (magic !== GLB_MAGIC || version !== 2) {
    throw new Error(`${baseName}: unsupported GLB header`);
  }

  const jsonLen = buf.readUInt32LE(12);
  const jsonType = buf.readUInt32LE(16);
  if (jsonType !== GLB_CHUNK_JSON) {
    throw new Error(`${baseName}: missing JSON chunk`);
  }
  const json = JSON.parse(buf.subarray(20, 20 + jsonLen).toString("utf8"));

  const binHdrOff = 20 + jsonLen;
  if (binHdrOff + 8 > buf.length || buf.readUInt32LE(binHdrOff + 4) !== GLB_CHUNK_BIN) {
    return { beforeBytes, afterBytes: beforeBytes, imagesOptimized: 0 };
  }
  const binLen = buf.readUInt32LE(binHdrOff);
  const binChunk = buf.subarray(binHdrOff + 8, binHdrOff + 8 + binLen);

  // Identify normal maps & alpha-masked/blended baseColor maps across materials.
  const normalImgIdx = new Set();
  const alphaImgIdx = new Set();
  const textures = json.textures || [];
  for (const mat of json.materials || []) {
    if (mat.normalTexture != null) {
      const src = textures[mat.normalTexture.index]?.source;
      if (src != null) normalImgIdx.add(src);
    }
    if (
      (mat.alphaMode === "MASK" || mat.alphaMode === "BLEND") &&
      mat.pbrMetallicRoughness?.baseColorTexture != null
    ) {
      const src = textures[mat.pbrMetallicRoughness.baseColorTexture.index]?.source;
      if (src != null) alphaImgIdx.add(src);
    }
  }

  // Ensure no accessor shares a bufferView with an image before mutating.
  const accessorBvs = new Set();
  for (const acc of json.accessors || []) {
    if (acc.bufferView != null) accessorBvs.add(acc.bufferView);
    if (acc.sparse?.indices?.bufferView != null) accessorBvs.add(acc.sparse.indices.bufferView);
    if (acc.sparse?.values?.bufferView != null) accessorBvs.add(acc.sparse.values.bufferView);
  }

  const imageByBv = new Map();
  const seenImageBvs = new Set();
  const images = json.images || [];
  const bufferViews = json.bufferViews || [];
  for (let idx = 0; idx < images.length; idx++) {
    const img = images[idx];
    if (img.bufferView == null) continue;
    if (accessorBvs.has(img.bufferView) || seenImageBvs.has(img.bufferView)) {
      continue;
    }
    seenImageBvs.add(img.bufferView);
    imageByBv.set(img.bufferView, idx);
  }

  const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), "gzweb-glb-opt-"));
  const optimizedBuffers = new Map(); // bvIdx -> Buffer
  let imagesOptimized = 0;

  try {
    for (const [bvIdx, imgIdx] of imageByBv.entries()) {
      const img = images[imgIdx];
      const bv = bufferViews[bvIdx];
      const origOff = bv.byteOffset || 0;
      const origSlice = binChunk.subarray(origOff, origOff + bv.byteLength);

      const isOrigPng = img.mimeType === "image/png";
      const isOrigJpeg = img.mimeType === "image/jpeg";
      if (!isOrigPng && !isOrigJpeg) continue;

      const inExt = isOrigPng ? "png" : "jpg";
      const inFile = path.join(tmpDir, `in_${imgIdx}.${inExt}`);
      fs.writeFileSync(inFile, origSlice);

      const info = inspectImageWithSips(inFile);
      const needsResize = Math.max(info.width, info.height) > maxDim;
      const mustKeepPng =
        alphaImgIdx.has(imgIdx) || (normalImgIdx.has(imgIdx) && isOrigPng);

      const targetMime = mustKeepPng ? "image/png" : "image/jpeg";
      const outExt = targetMime === "image/png" ? "png" : "jpg";
      const outFile = path.join(tmpDir, `out_${imgIdx}.${outExt}`);

      const sipsArgs = [];
      if (needsResize) {
        sipsArgs.push("-Z", String(maxDim));
      }
      if (targetMime === "image/jpeg") {
        sipsArgs.push("-s", "format", "jpeg", "-s", "formatOptions", String(jpegQuality));
      } else {
        sipsArgs.push("-s", "format", "png");
      }
      sipsArgs.push(inFile, "--out", outFile);

      // Skip invoking sips if already target format and within maxDim unless re-encoding JPEG.
      if (!needsResize && targetMime === img.mimeType && targetMime === "image/png") {
        continue;
      }

      cp.execFileSync(SIPS_BIN, sipsArgs, { stdio: "ignore" });
      const candidateBuf = fs.readFileSync(outFile);
      if (candidateBuf.length < origSlice.length) {
        optimizedBuffers.set(bvIdx, candidateBuf);
        img.mimeType = targetMime;
        imagesOptimized++;
      }
    }
  } finally {
    fs.rmSync(tmpDir, { recursive: true, force: true });
  }

  if (imagesOptimized === 0) {
    return { beforeBytes, afterBytes: beforeBytes, imagesOptimized: 0 };
  }

  // Repack BIN chunk compactly with 4-byte alignment on every bufferView.
  const chunks = [];
  let offset = 0;
  for (let i = 0; i < bufferViews.length; i++) {
    const bv = bufferViews[i];
    const pad = (4 - (offset % 4)) % 4;
    if (pad > 0) {
      chunks.push(Buffer.alloc(pad, 0));
      offset += pad;
    }
    const replacement = optimizedBuffers.get(i);
    const slice = replacement
      ? replacement
      : binChunk.subarray(bv.byteOffset || 0, (bv.byteOffset || 0) + bv.byteLength);
    bv.byteOffset = offset;
    bv.byteLength = slice.length;
    chunks.push(slice);
    offset += slice.length;
  }

  const binTrailPad = (4 - (offset % 4)) % 4;
  if (binTrailPad > 0) {
    chunks.push(Buffer.alloc(binTrailPad, 0));
    offset += binTrailPad;
  }
  const newBin = Buffer.concat(chunks, offset);

  if (Array.isArray(json.buffers) && json.buffers.length > 0) {
    json.buffers[0].byteLength = newBin.length;
  }

  let jsonBuf = Buffer.from(JSON.stringify(json), "utf8");
  const jsonPad = (4 - (jsonBuf.length % 4)) % 4;
  if (jsonPad > 0) {
    jsonBuf = Buffer.concat([jsonBuf, Buffer.alloc(jsonPad, 0x20)]);
  }

  const totalLength = 12 + 8 + jsonBuf.length + 8 + newBin.length;
  const header = Buffer.alloc(12);
  header.writeUInt32LE(GLB_MAGIC, 0);
  header.writeUInt32LE(2, 4);
  header.writeUInt32LE(totalLength, 8);

  const jsonHdr = Buffer.alloc(8);
  jsonHdr.writeUInt32LE(jsonBuf.length, 0);
  jsonHdr.writeUInt32LE(GLB_CHUNK_JSON, 4);

  const binHdr = Buffer.alloc(8);
  binHdr.writeUInt32LE(newBin.length, 0);
  binHdr.writeUInt32LE(GLB_CHUNK_BIN, 4);

  const outGlb = Buffer.concat([header, jsonHdr, jsonBuf, binHdr, newBin], totalLength);
  validateGlbBuffer(outGlb, baseName);
  fs.writeFileSync(glbPath, outGlb);

  return { beforeBytes, afterBytes: outGlb.length, imagesOptimized };
}

function collectFilesRecursive(rootDir, curDir = rootDir, acc = []) {
  for (const ent of fs.readdirSync(curDir, { withFileTypes: true })) {
    const full = path.join(curDir, ent.name);
    if (ent.isDirectory()) {
      collectFilesRecursive(rootDir, full, acc);
    } else if (ent.isFile()) {
      const stat = fs.statSync(full);
      acc.push({
        relPath: path.relative(rootDir, full).split(path.sep).join("/"),
        bytes: stat.size,
      });
    }
  }
  return acc;
}

function main() {
  const opts = parseArgs(process.argv);
  const outDir = opts.outDir;

  // Guard against accidentally wiping something unexpected.
  if (outDir === WEB_ROOT || outDir === "/" || outDir.length < 8) {
    throw new Error(`Refusing unsafe output directory: ${outDir}`);
  }

  const remoteBundleSrc = path.join(WEB_ROOT, "dist/gzweb-remote.module.js");
  if (!fs.existsSync(remoteBundleSrc)) {
    throw new Error(
      `Missing ${remoteBundleSrc}. Run "npm run build" before building the Netlify site.`,
    );
  }

  console.log(`Building static Netlify site into ${outDir} ...`);
  fs.rmSync(outDir, { recursive: true, force: true });
  ensureDir(outDir);

  // 1. Copy demo/, dist/gzweb-remote.module.js, Wasm bundles, and worlds/.
  copyMatchingFiles(
    path.join(WEB_ROOT, "demo"),
    path.join(outDir, "demo"),
    (name) => /\.(html|css|js|svg|png)$/i.test(name),
  );
  const demoAssetsSrc = path.join(WEB_ROOT, "demo/assets");
  if (fs.existsSync(demoAssetsSrc)) {
    copyMatchingFiles(
      demoAssetsSrc,
      path.join(outDir, "demo/assets"),
      (name) => /\.(svg|png|ico|webp)$/i.test(name),
    );
  }
  copyFileEnsured(
    remoteBundleSrc,
    path.join(outDir, "dist/gzweb-remote.module.js"),
  );
  const meshConverterSrc = path.join(
    WEB_ROOT,
    "dist/gzweb-mesh-converter.module.js",
  );
  if (fs.existsSync(meshConverterSrc)) {
    copyFileEnsured(
      meshConverterSrc,
      path.join(outDir, "dist/gzweb-mesh-converter.module.js"),
    );
  }
  copyMatchingFiles(
    opts.pkgDir,
    path.join(outDir, "pkg"),
    (name) => name.endsWith(".js") || name.endsWith(".wasm"),
  );
  copyMatchingFiles(
    opts.filamentPkgDir,
    path.join(outDir, "filament_pkg"),
    (name) => name.endsWith(".js") || name.endsWith(".wasm"),
  );
  copyMatchingFiles(
    opts.wasmSimDir,
    path.join(outDir, "wasm_sim"),
    (name) => name.endsWith(".js") || name.endsWith(".wasm"),
  );
  copyMatchingFiles(
    opts.worldsDir,
    path.join(outDir, "worlds"),
    (name) => name.endsWith(".sdf") || name === "manifest.json",
  );

  // 2. Discover & copy ONLY referenced assets into netlify-site/assets/.
  const referencedUris = discoverReferencedUris(opts.worldsDir);
  const copiedByRel = new Map(); // canonicalRelPath -> { srcFull, destFull, uris: Set }
  const unresolved = [];

  for (const uri of referencedUris) {
    const resolved = resolveAssetOnDisk(uri, opts.canonicalAssetRoots);
    if (!resolved) {
      unresolved.push(uri);
      continue;
    }
    const cleanRel = resolved.relPath.replace(/^\/+/, "");
    const destFull = path.join(outDir, "assets", cleanRel);
    if (!copiedByRel.has(cleanRel)) {
      copyFileEnsured(resolved.fullPath, destFull);
      copiedByRel.set(cleanRel, {
        srcFull: resolved.fullPath,
        destFull,
        uris: new Set(),
      });
    }
    copiedByRel.get(cleanRel).uris.add(uri);
  }

  if (unresolved.length > 0) {
    throw new Error(
      `Failed to resolve ${unresolved.length} referenced asset URI(s):\n  - ${unresolved.join("\n  - ")}`,
    );
  }

  // 3. Optimize oversized GLBs INSIDE netlify-site/assets/ ONLY.
  const canOptimize = opts.optimize && fs.existsSync(SIPS_BIN);
  if (opts.optimize && !fs.existsSync(SIPS_BIN)) {
    console.warn(
      `Warning: ${SIPS_BIN} not found; skipping GLB texture optimization.`,
    );
  }

  const optSummary = [];
  if (canOptimize) {
    for (const [relPath, entry] of copiedByRel.entries()) {
      if (!relPath.toLowerCase().endsWith(".glb")) continue;
      const size = fs.statSync(entry.destFull).size;
      if (size < OPTIMIZE_MIN_BYTES) continue;
      const res = optimizeGlbInPlace(entry.destFull);
      optSummary.push({ relPath, ...res });
    }
  }

  // 4. Build deterministic ASSET_MAP for Edge Function & local --site-dir server.
  const assetMapEntries = new Map();
  const basenameHits = new Map(); // basename -> Set<url>

  for (const [relPath, entry] of copiedByRel.entries()) {
    const url =
      "/assets/" +
      relPath
        .split("/")
        .map(encodeURIComponent)
        .join("/");

    assetMapEntries.set(relPath, url);
    for (const rawUri of entry.uris) {
      assetMapEntries.set(rawUri, url);
      const stripped = rawUri
        .replace(/^(file|model|package):\/\//i, "")
        .replace(/^\/+/, "");
      if (stripped) {
        assetMapEntries.set(stripped, url);
      }
    }

    const base = path.basename(relPath);
    if (!basenameHits.has(base)) basenameHits.set(base, new Set());
    basenameHits.get(base).add(url);
  }

  // Add unique basenames so bare filename URIs (e.g. DamagedHelmet.glb, warehouse_probe.hdr) resolve in O(1).
  for (const [base, urls] of basenameHits.entries()) {
    if (urls.size === 1 && !assetMapEntries.has(base)) {
      assetMapEntries.set(base, Array.from(urls)[0]);
    }
  }

  const sortedMap = Object.fromEntries(
    Array.from(assetMapEntries.entries()).sort(([a], [b]) => a.localeCompare(b)),
  );

  // Write netlify/edge-functions/lib/asset-map.ts (under lib/ so Netlify doesn't treat it as an Edge Function entrypoint)
  const edgeMapPath = path.join(
    WEB_ROOT,
    "netlify/edge-functions/lib/asset-map.ts",
  );
  const tsLines = [
    "// Auto-generated by scripts/build_netlify_site.mjs — do not edit by hand.",
    "// Maps Gazebo model://, relative path, and unique basename URIs to immutable /assets/... URLs.",
    "",
    "export const ASSET_MAP: Readonly<Record<string, string>> = {",
    ...Object.entries(sortedMap).map(
      ([k, v]) => `  ${JSON.stringify(k)}: ${JSON.stringify(v)},`,
    ),
    "};",
    "",
  ];
  ensureDir(path.dirname(edgeMapPath));
  fs.writeFileSync(edgeMapPath, tsLines.join("\n"), "utf8");

  // Also write JSON copy inside netlify-site/assets/ for `serve_serverless.mjs --site-dir`.
  fs.writeFileSync(
    path.join(outDir, "assets/asset-map.json"),
    JSON.stringify(sortedMap, null, 2) + "\n",
    "utf8",
  );

  // 5. Print comprehensive site report.
  const allFiles = collectFilesRecursive(outDir);
  const totalBytes = allFiles.reduce((acc, f) => acc + f.bytes, 0);
  const assetFiles = allFiles.filter(
    (f) => f.relPath.startsWith("assets/") && f.relPath !== "assets/asset-map.json",
  );
  const totalAssetsBytes = assetFiles.reduce((acc, f) => acc + f.bytes, 0);
  const warehouseAssetsBytes = assetFiles
    .filter(
      (f) =>
        !f.relPath.endsWith("DamagedHelmet.glb") &&
        !f.relPath.endsWith("brown_photostudio_02_2k.hdr"),
    )
    .reduce((acc, f) => acc + f.bytes, 0);

  console.log("");
  console.log("=== Netlify Site Build Summary ===");
  console.log(`  Output dir:       ${outDir}`);
  console.log(`  Total files:      ${allFiles.length}`);
  console.log(`  Total site size:  ${fmtMB(totalBytes)}`);
  console.log(
    `  Referenced assets: ${assetFiles.length} files (${fmtMB(totalAssetsBytes)} total; Warehouse subset: ${fmtMB(warehouseAssetsBytes)})`,
  );
  console.log(`  Asset map keys:   ${Object.keys(sortedMap).length}`);

  if (optSummary.length > 0) {
    console.log("");
    console.log("  Optimized GLBs (inside netlify-site/assets/ only):");
    for (const o of optSummary) {
      const pct = (((o.beforeBytes - o.afterBytes) / o.beforeBytes) * 100).toFixed(1);
      console.log(
        `    - ${o.relPath}: ${fmtMB(o.beforeBytes)} -> ${fmtMB(o.afterBytes)} (-${pct}%, ${o.imagesOptimized} textures)`,
      );
    }
  }

  console.log("");
  console.log("  Top 10 largest files in netlify-site/:");
  const top = [...allFiles].sort((a, b) => b.bytes - a.bytes).slice(0, 10);
  for (const f of top) {
    const warn = f.bytes > 25 * 1024 * 1024 ? "  [>25 MB]" : "";
    console.log(`    ${fmtMB(f.bytes).padStart(9)}  ${f.relPath}${warn}`);
  }
}

main();
