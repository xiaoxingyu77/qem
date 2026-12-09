// 只做类型检查（tsc --noEmit），保证 index.d.ts 与实际用法一致。
import {
  compactVertices,
  loadQem,
  ProgressiveMesh,
  type DistanceResult,
  type LevelChange,
  type ProgressiveMeshData,
  type SimplifyResult,
} from "@xiaoxingyu77/qem-wasm";

const positions = new Float32Array(9);
const indices = new Uint32Array([0, 1, 2]);

const qem = await loadQem();

const simplified: SimplifyResult = qem.simplify(positions, indices, {
  ratio: 0.5,
  targetError: 0.01,
  lockBorder: true,
});
const count: number = simplified.indices.length + simplified.error;

const mesh: ProgressiveMesh = qem.buildProgressive(positions, indices, { lockBorder: false });
const change: LevelChange = mesh.setLevel(mesh.levelForRatio(0.3));
const level: number = mesh.levelForError(1e-3) + change.drawCount + mesh.errorAt(mesh.level);

// Worker 传回的原始数据可以在主线程重建。
const data: ProgressiveMeshData = mesh.data;
const rebuilt = new ProgressiveMesh(data);
const transfer: ArrayBuffer[] = [rebuilt.indices.buffer as ArrayBuffer];

const distance: DistanceResult = qem.measureDistance(positions, indices, simplified.indices, {
  samples: 1000,
});

const compact = compactVertices(simplified.indices, positions.length / 3);
const remap: Int32Array = compact.remap;

// @ts-expect-error positions 必须是 Float32Array
qem.simplify([0, 0, 0], indices);
// @ts-expect-error 不存在的选项
qem.buildProgressive(positions, indices, { ratio: 0.5 });
// @ts-expect-error level 是只读的
mesh.level = 3;

export { count, level, transfer, distance, remap };

import { ProgressiveMesh as LightMesh, compactVertices as lightCompact } from "@xiaoxingyu77/qem-wasm/mesh";
export const light: LightMesh = rebuilt;
export const lightRemap: Int32Array = lightCompact(indices, 3).remap;
