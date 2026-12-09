import { mkdirSync, readFileSync, readdirSync, writeFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { runClang } from "@yowasp/clang";

const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const srcDir = join(root, "src");
const dist = join(root, "dist");

// yowasp 的 clang 本身是 WASM，跑在虚拟文件系统里，源码要先读进内存。
const files = Object.fromEntries(
  readdirSync(srcDir).map((name) => [name, readFileSync(join(srcDir, name), "utf8")]),
);

const args = [
  "clang++",
  "--target=wasm32-wasip1",
  "-O3",
  "-std=c++17",
  "-fno-exceptions",
  "-fno-rtti",
  // reactor：没有 main，导出 _initialize 供宿主先调用一次构造全局对象。
  "-mexec-model=reactor",
  "-Wl,--strip-all",
  "-Wall",
  "-o",
  "qem.wasm",
  ...Object.keys(files).filter((name) => name.endsWith(".cpp")),
];

const output = await runClang(args, files);
const wasm = output["qem.wasm"];
if (!(wasm instanceof Uint8Array)) {
  throw new Error("编译没有产出 qem.wasm");
}

mkdirSync(dist, { recursive: true });
writeFileSync(join(dist, "qem.wasm"), wasm);
// 把 wasm 以 base64 内联进 JS 模块，宿主不用额外配置 .wasm 的加载路径，
// file:// 下的 Electron 页面也能直接用。
writeFileSync(
  join(dist, "qem-wasm.mjs"),
  `export default ${JSON.stringify(Buffer.from(wasm).toString("base64"))};\n`,
);

console.log(`built dist/qem.wasm (${wasm.length} bytes)`);
