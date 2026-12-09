/** 渐进网格的原始数据，全部是可 Transferable 的类型化数组。 */
export interface ProgressiveMeshData {
  /** 第 0 级索引（三角形已按删除顺序倒序重排），仍指向原顶点数组。 */
  indices: Uint32Array;
  /** aliveTriangles[L] = 第 L 级的存活三角形数，长度 steps + 1。 */
  aliveTriangles: Uint32Array;
  /** 第 s 步的角点改写位于 [stepOffsets[s], stepOffsets[s + 1])。 */
  stepOffsets: Uint32Array;
  editSlot: Uint32Array;
  editOld: Uint32Array;
  editNew: Uint32Array;
  /** 每一步的折叠误差，单位是包围盒最长边的比例。 */
  stepError: Float32Array;
}

export interface LevelChange {
  /** 应传给 setDrawRange 的索引个数。 */
  drawCount: number;
  /** 本次改动过的 indices 区间 [dirtyStart, dirtyEnd)，为空时 start >= end。 */
  dirtyStart: number;
  dirtyEnd: number;
}

export class ProgressiveMesh {
  /** data.indices 必须处于第 0 级；之后会被 setLevel 原地改写。 */
  constructor(data: ProgressiveMeshData);
  readonly data: ProgressiveMeshData;
  /** 当前级别的索引，可直接作为渲染索引缓冲。 */
  readonly indices: Uint32Array;
  readonly level: number;
  readonly steps: number;
  readonly maxTriangles: number;
  triangleCountAt(level: number): number;
  /** 到该级别为止的最大单步误差。 */
  errorAt(level: number): number;
  levelForRatio(ratio: number): number;
  levelForError(maxError: number): number;
  setLevel(level: number): LevelChange;
}

export function compactVertices(
  indices: Uint32Array,
  vertexCount: number,
): { remap: Int32Array; indices: Uint32Array; vertexCount: number };
