// 与 meshoptimizer 对比：同一目标三角形数下的耗时与几何误差。
// 误差统一用本库的 measureDistance 测量（双向 Hausdorff，单位为包围盒最长边比例），
// 不采用两个库各自报告的误差，避免口径不一致。
import { writeFileSync } from "node:fs";
import { MeshoptSimplifier } from "meshoptimizer";
import { loadQem } from "../js/index.mjs";
import { sphere, terrain, torusKnot } from "./meshes.mjs";

const RATIOS = [0.25, 0.05, 0.01];
const RUNS = 3;

const qem = await loadQem();
await MeshoptSimplifier.ready;

const meshes = [
  ["球 UV sphere", sphere(512, 512)],
  ["环面结 torus knot", torusKnot(1024, 256)],
  ["开放地形 terrain", terrain(360)],
];

function median(values) {
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[sorted.length >> 1];
}

function timed(fn) {
  fn();
  const times = [];
  let result;
  for (let i = 0; i < RUNS; i++) {
    const t0 = performance.now();
    result = fn();
    times.push(performance.now() - t0);
  }
  return { result, ms: median(times) };
}

function hausdorff(positions, original, simplified) {
  const ab = qem.measureDistance(positions, original, simplified);
  const ba = qem.measureDistance(positions, simplified, original);
  return { max: Math.max(ab.max, ba.max), mean: ab.mean };
}

const fmt = (x) => x.toExponential(2);
const rows = [];
for (const [name, { positions, indices }] of meshes) {
  const triangles = indices.length / 3;
  const progressive = timed(() => qem.buildProgressive(positions, indices));
  rows.push(`| ${name} | ${triangles} | 渐进网格构建 | | ${progressive.ms.toFixed(0)} | | |`);
  for (const ratio of RATIOS) {
    const target = Math.floor((indices.length * ratio) / 3) * 3;
    const ours = timed(() => qem.simplify(positions, indices, { targetIndexCount: target }));
    const meshopt = timed(() =>
      MeshoptSimplifier.simplify(indices, positions, 3, target, 1),
    );
    const oursError = hausdorff(positions, indices, ours.result.indices);
    const meshoptError = hausdorff(positions, indices, meshopt.result[0]);
    rows.push(
      `| ${name} | ${triangles} | ${ratio} | ` +
        `${ours.result.indices.length / 3} / ${meshopt.result[0].length / 3} | ` +
        `${ours.ms.toFixed(0)} / ${meshopt.ms.toFixed(0)} | ` +
        `${fmt(oursError.max)} / ${fmt(meshoptError.max)} | ` +
        `${fmt(oursError.mean)} / ${fmt(meshoptError.mean)} |`,
    );
  }
}

const table = [
  "| 网格 | 三角形 | 比例 | 结果三角形 qem / meshopt | 耗时 ms qem / meshopt | Hausdorff 最大 qem / meshopt | 平均距离 qem / meshopt |",
  "| --- | --- | --- | --- | --- | --- | --- |",
  ...rows,
].join("\n");

writeFileSync(new URL("./results.md", import.meta.url), `${table}\n`);
process.stdout.write(`${table}\n`);
