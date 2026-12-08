import { BevyWasmScene } from "./BevyWasmScene";
import { BevyWasmSceneConfig } from "./types";

/**
 * Convenience adapter for the Google Filament WebGL2 Wasm renderer.
 *
 * Defaults `renderer` to `"filament"`, `wasmPkgUrl` to `"/filament_pkg"`,
 * and `wasmModuleName` to `"gz_filament_renderer.js"`, sharing the exact
 * Wire Protocol v2 SAB / interaction / `MouseDrag` / `SelectEntities`
 * implementation with `BevyWasmScene`.
 */
export class FilamentWasmScene extends BevyWasmScene {
  constructor(config: BevyWasmSceneConfig = {}) {
    super({
      ...config,
      renderer: "filament",
      wasmPkgUrl: config.wasmPkgUrl ?? "/filament_pkg",
      wasmModuleName: config.wasmModuleName ?? "gz_filament_renderer.js",
    });
  }
}
