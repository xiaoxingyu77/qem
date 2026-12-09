import assert from "node:assert/strict";
import { test } from "node:test";
import { compactVertices, loadQem } from "../js/index.mjs";

// 平面网格：n x n 个格子，开放边界。
function grid(n) {
  const positions = [];
  const indices = [];
  for (let y = 0; y <= n; y++) {
    for (let x = 0; x <= n; x++) positions.push(x / n, y / n, 0);
  }
  for (let y = 0; y < n; y++) {
    for (let x = 0; x < n; x++) {
      const a = y * (n + 1) + x;
      const b = a + 1;
      const c = a + n + 1;
      const d = c + 1;
      indices.push(a, b, d, a, d, c);
    }
  }
  return { positions: new Float32Array(positions), indices: new Uint32Array(indices) };
}

// UV 球：经度 0 和 2π 处顶点重复（UV 接缝），极点每列各一个顶点。
function sphere(rings, segments) {
  const positions = [];
  const indices = [];
  for (let r = 0; r <= rings; r++) {
    const theta = (r / rings) * Math.PI;
    for (let s = 0; s <= segments; s++) {
      const phi = (s / segments) * Math.PI * 2;
      // 极点和接缝必须逐位相同，焊接才会把它们合成一个拓扑顶点。
      const sinT = r === 0 || r === rings ? 0 : Math.sin(theta);
      const cosP = s === segments ? 1 : Math.cos(phi);
      const sinP = s === segments ? 0 : Math.sin(phi);
      positions.push(sinT * cosP, Math.cos(theta), sinT * sinP);
    }
  }
  for (let r = 0; r < rings; r++) {
    for (let s = 0; s < segments; s++) {
      const a = r * (segments + 1) + s;
      const b = a + segments + 1;
      if (r !== 0) indices.push(a, a + 1, b);
      if (r !== rings - 1) indices.push(a + 1, b + 1, b);
    }
  }
  return { positions: new Float32Array(positions), indices: new Uint32Array(indices) };
}

function triangleNormal(positions, i0, i1, i2) {
  const p = (i) => [positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2]];
  const [a, b, c] = [p(i0), p(i1), p(i2)];
  const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
  const v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
  return {
    n: [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]],
    centroid: [(a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3, (a[2] + b[2] + c[2]) / 3],
  };
}

function outwardFacing(positions, indices) {
  for (let t = 0; t < indices.length; t += 3) {
    const { n, centroid } = triangleNormal(positions, indices[t], indices[t + 1], indices[t + 2]);
    if (n[0] * centroid[0] + n[1] * centroid[1] + n[2] * centroid[2] <= 0) return false;
  }
  return true;
}

function borderVertices(n) {
  const set = new Set();
  for (let i = 0; i <= n; i++) {
    set.add(i).add(n * (n + 1) + i).add(i * (n + 1)).add(i * (n + 1) + n);
  }
  return set;
}

const qem = await loadQem();

test("平面网格内部点几乎零误差地折掉", () => {
  const { positions, indices } = grid(20);
  const result = qem.simplify(positions, indices, { ratio: 0.1 });
  assert.ok(result.indices.length <= indices.length * 0.1 + 3);
  assert.ok(result.error < 1e-4, `error = ${result.error}`);
});

test("lockBorder 时边界顶点全部保留", () => {
  const n = 12;
  const { positions, indices } = grid(n);
  const result = qem.simplify(positions, indices, { ratio: 0.05, lockBorder: true });
  const used = new Set(result.indices);
  for (const v of borderVertices(n)) assert.ok(used.has(v), `边界顶点 ${v} 被删`);
});

test("球减到 20%：不翻面、无退化、索引有效", () => {
  const { positions, indices } = sphere(32, 64);
  assert.ok(outwardFacing(positions, indices), "原始球朝向应全部向外");
  const result = qem.simplify(positions, indices, { ratio: 0.2 });
  const vertexCount = positions.length / 3;
  assert.ok(result.indices.length <= Math.floor((indices.length * 0.2) / 3) * 3);
  assert.ok(result.indices.length > 0);
  assert.ok(result.error > 0 && result.error < 0.05, `error = ${result.error}`);
  for (let t = 0; t < result.indices.length; t += 3) {
    const [a, b, c] = result.indices.slice(t, t + 3);
    assert.ok(a < vertexCount && b < vertexCount && c < vertexCount);
    assert.ok(a !== b && b !== c && a !== c, "出现退化三角形");
  }
  assert.ok(outwardFacing(positions, result.indices), "出现翻面三角形");
});

test("targetError 限制住减面", () => {
  const { positions, indices } = sphere(32, 64);
  const result = qem.simplify(positions, indices, { ratio: 0.1, targetError: 1e-4 });
  assert.ok(result.indices.length > indices.length * 0.5, `只剩 ${result.indices.length}`);
  assert.ok(result.error <= 1e-4);
});

test("非法索引直接报错", () => {
  const positions = new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]);
  assert.throws(() => qem.simplify(positions, new Uint32Array([0, 1, 3])), RangeError);
});

function triangleKeys(indices, count = indices.length) {
  const keys = [];
  for (let t = 0; t < count; t += 3) {
    // 旋转到最小索引在前，保留绕向。
    const tri = [indices[t], indices[t + 1], indices[t + 2]];
    const m = tri.indexOf(Math.min(...tri));
    keys.push([tri[m], tri[(m + 1) % 3], tri[(m + 2) % 3]].join(","));
  }
  return keys.sort();
}

test("渐进网格任意级别与同比例 simplify 结果一致", () => {
  const { positions, indices } = sphere(32, 64);
  const mesh = qem.buildProgressive(positions, indices);
  assert.equal(mesh.maxTriangles, indices.length / 3);
  for (const ratio of [0.5, 0.2, 0.05]) {
    const level = mesh.levelForRatio(ratio);
    const { drawCount } = mesh.setLevel(level);
    const expected = qem.simplify(positions, indices, { ratio });
    assert.deepEqual(triangleKeys(mesh.indices, drawCount), triangleKeys(expected.indices));
    assert.ok(outwardFacing(positions, mesh.indices.subarray(0, drawCount)));
  }
});

test("渐进网格来回拖动后回到原状，存活数与误差单调", () => {
  const { positions, indices } = sphere(16, 32);
  const mesh = qem.buildProgressive(positions, indices);
  const level0 = mesh.indices.slice();
  for (let l = 1; l <= mesh.steps; l++) {
    assert.ok(mesh.triangleCountAt(l) <= mesh.triangleCountAt(l - 1));
    assert.ok(mesh.errorAt(l) >= mesh.errorAt(l - 1));
  }
  const { dirtyStart, dirtyEnd } = mesh.setLevel(mesh.steps);
  assert.ok(dirtyStart < dirtyEnd);
  mesh.setLevel(mesh.steps >> 1);
  mesh.setLevel(7);
  const { drawCount } = mesh.setLevel(0);
  assert.equal(drawCount, indices.length);
  assert.deepEqual(mesh.indices, level0);
  assert.deepEqual(triangleKeys(level0), triangleKeys(indices));
  assert.ok(mesh.levelForError(mesh.errorAt(100)) >= 100);
});

test("measureDistance：自身为 0，减面后随比例增大", () => {
  const { positions, indices } = sphere(32, 64);
  assert.ok(qem.measureDistance(positions, indices, indices).max < 1e-6);
  const coarse = qem.simplify(positions, indices, { ratio: 0.05 }).indices;
  const fine = qem.simplify(positions, indices, { ratio: 0.5 }).indices;
  const dCoarse = qem.measureDistance(positions, indices, coarse);
  const dFine = qem.measureDistance(positions, indices, fine);
  assert.ok(dFine.max < dCoarse.max, `${dFine.max} vs ${dCoarse.max}`);
  assert.ok(dCoarse.mean <= dCoarse.max && dCoarse.max < 0.1);
});

test("compactVertices 去掉未引用的顶点", () => {
  const { indices, remap, vertexCount } = compactVertices(new Uint32Array([5, 2, 9, 2, 9, 7]), 10);
  assert.equal(vertexCount, 4);
  assert.deepEqual([...indices], [0, 1, 2, 1, 2, 3]);
  assert.equal(remap[0], -1);
  assert.equal(remap[7], 3);
});
