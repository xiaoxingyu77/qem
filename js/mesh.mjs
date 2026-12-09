// 渐进网格：第 L 级 = 第 0 级依次应用前 L 步折叠的角点改写，
// 存活三角形恰好是 indices 的前 aliveTriangles[L] 个。
// setLevel 原地改写 indices，可以直接把它当作渲染用的索引缓冲。
export class ProgressiveMesh {
  constructor(data) {
    this.data = data;
    this.indices = data.indices;
    this.level = 0;
    const steps = data.stepError.length;
    // 单步误差不单调，按前缀最大值才能二分。
    this.errorUpTo = new Float32Array(steps + 1);
    for (let s = 0; s < steps; s++) {
      this.errorUpTo[s + 1] = Math.max(this.errorUpTo[s], data.stepError[s]);
    }
  }

  get steps() {
    return this.data.stepError.length;
  }

  get maxTriangles() {
    return this.data.aliveTriangles[0] ?? 0;
  }

  triangleCountAt(level) {
    return this.data.aliveTriangles[this.clamp(level)];
  }

  errorAt(level) {
    return this.errorUpTo[this.clamp(level)];
  }

  // 三角形数不超过 ratio * 原始三角形数的最小级别。
  levelForRatio(ratio) {
    const target = Math.floor(this.maxTriangles * Math.min(Math.max(ratio, 0), 1));
    const alive = this.data.aliveTriangles;
    let lo = 0;
    let hi = this.steps;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (alive[mid] <= target) hi = mid;
      else lo = mid + 1;
    }
    return lo;
  }

  // 误差不超过 maxError 的最大级别。
  levelForError(maxError) {
    let lo = 0;
    let hi = this.steps;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (this.errorUpTo[mid] <= maxError) lo = mid;
      else hi = mid - 1;
    }
    return lo;
  }

  // 返回绘制用的索引个数，以及本次改动过的 indices 区间 [dirtyStart, dirtyEnd)，
  // 区间为空时 dirtyStart >= dirtyEnd，可据此只上传这一段到 GPU。
  setLevel(level) {
    const target = this.clamp(level);
    const { stepOffsets, editSlot, editOld, editNew } = this.data;
    const indices = this.indices;
    let dirtyStart = Infinity;
    let dirtyEnd = -Infinity;
    if (target > this.level) {
      for (let e = stepOffsets[this.level]; e < stepOffsets[target]; e++) {
        const slot = editSlot[e];
        indices[slot] = editNew[e];
        if (slot < dirtyStart) dirtyStart = slot;
        if (slot >= dirtyEnd) dirtyEnd = slot + 1;
      }
    } else {
      for (let e = stepOffsets[this.level] - 1; e >= stepOffsets[target]; e--) {
        const slot = editSlot[e];
        indices[slot] = editOld[e];
        if (slot < dirtyStart) dirtyStart = slot;
        if (slot >= dirtyEnd) dirtyEnd = slot + 1;
      }
    }
    this.level = target;
    return {
      drawCount: this.data.aliveTriangles[target] * 3,
      dirtyStart: dirtyStart === Infinity ? 0 : dirtyStart,
      dirtyEnd: dirtyEnd === -Infinity ? 0 : dirtyEnd,
    };
  }

  clamp(level) {
    return Math.min(Math.max(Math.round(level), 0), this.steps);
  }
}

// 减面后很多原顶点不再被引用。返回 remap（旧索引 -> 新索引，未使用为 -1），
// 调用方用它把 position / normal / uv 等每个属性都压缩一遍。
export function compactVertices(indices, vertexCount) {
  const remap = new Int32Array(vertexCount).fill(-1);
  const out = new Uint32Array(indices.length);
  let next = 0;
  for (let i = 0; i < indices.length; i++) {
    const old = indices[i];
    if (remap[old] < 0) remap[old] = next++;
    out[i] = remap[old];
  }
  return { remap, indices: out, vertexCount: next };
}
