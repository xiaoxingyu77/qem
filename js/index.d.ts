import type { ProgressiveMesh } from "./mesh.mjs";

export {
  compactVertices,
  ProgressiveMesh,
  type LevelChange,
  type ProgressiveMeshData,
} from "./mesh.mjs";

export interface SimplifyOptions {
  /** 保留的三角形比例，默认 0.5。传了 targetIndexCount 时忽略。 */
  ratio?: number;
  /** 直接指定保留的索引个数（三角形数 * 3）。 */
  targetIndexCount?: number;
  /** 允许的最大误差，单位是包围盒最长边的比例，默认 1（不限制）。 */
  targetError?: number;
  /** 锁住开放边界上的顶点。 */
  lockBorder?: boolean;
}

export interface SimplifyResult {
  /** 新的三角形索引，仍指向原顶点数组。 */
  indices: Uint32Array;
  /** 实际达到的误差，单位同 targetError。 */
  error: number;
}

export interface ProgressiveOptions {
  /** 锁住开放边界上的顶点。 */
  lockBorder?: boolean;
}

export interface DistanceOptions {
  /** 在 A 上的采样点数，默认 100000。 */
  samples?: number;
}

export interface DistanceResult {
  /** 单向 Hausdorff 距离 A→B，单位是包围盒最长边的比例。 */
  max: number;
  mean: number;
}

export interface Qem {
  simplify(
    positions: Float32Array,
    indices: Uint32Array,
    options?: SimplifyOptions,
  ): SimplifyResult;
  buildProgressive(
    positions: Float32Array,
    indices: Uint32Array,
    options?: ProgressiveOptions,
  ): ProgressiveMesh;
  measureDistance(
    positions: Float32Array,
    indicesA: Uint32Array,
    indicesB: Uint32Array,
    options?: DistanceOptions,
  ): DistanceResult;
}

export function loadQem(): Promise<Qem>;
