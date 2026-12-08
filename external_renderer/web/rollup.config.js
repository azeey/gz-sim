import { nodeResolve } from "@rollup/plugin-node-resolve";
import { terser } from "rollup-plugin-terser";

export default [
  // Standalone browser ES module for Bevy WebGPU / Filament WebGL2 Wasm remote
  // & serverless Gazebo (zero external bare-specifier dependencies).
  {
    input: "tsc-out/index.js",
    plugins: [],
    output: [
      {
        format: "esm",
        name: "gzRemoteWeb",
        file: "dist/gzweb-remote.module.js",
      },
    ],
  },

  // Lazy-loaded browser ES module for Collada (.dae) / OBJ (.obj + .mtl) / STL -> GLB
  // conversion during client-side zipped SDF & Gazebo Fuel loads (zero bare specifiers).
  {
    input: "tsc-out/remote/MeshConverter.js",
    plugins: [
      nodeResolve({
        browser: true,
      }),
      terser(),
    ],
    output: [
      {
        format: "esm",
        file: "dist/gzweb-mesh-converter.module.js",
      },
    ],
  },
];
