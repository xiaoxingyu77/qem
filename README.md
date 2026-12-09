# @xiaoxingyu77/qem-wasm

用 C++ 写的 QEM（Quadric Error Metrics，Garland-Heckbert）边折叠减面，编译成 59 KB 的 WebAssembly，在浏览器、Web Worker、Electron、Node 里调用。

- `simplify`：一次性减到目标面数或误差上限。
- `buildProgressive`：一次折叠到底并记录每一步，得到渐进网格；之后拖动滑杆只是增量改写索引，任意级别切换都是毫秒级。
- `measureDistance`：采样 + 网格加速的 Hausdorff 距离，用来客观评估减面质量。

## 在 STEP → glb 工具里的位置

本库是 [bloghub `/lab/mesh`](https://github.com/xiaoxingyu77/blog) 减面实验室的核心：

```mermaid
flowchart LR
  STEP[STEP 文件] -->|V1| PW["解析 Worker<br/>occt-import-js"]
  STEP -->|V2| SV["Docker 解析服务<br/>Node + OCCT"]
  SV -->|"MESH 二进制协议"| MS[MeshSource]
  PW -->|Transferable| MS
  MS --> QW["QEM Worker<br/>buildProgressive"]
  QW -->|"ProgressiveMeshData<br/>Transferable"| UI["主线程<br/>three.js 预览"]
  UI -->|"setLevel → setDrawRange<br/>+ 局部上传索引"| UI
  UI -->|"按需加载"| EX["gltf-transform<br/>compact + meshopt"]
  EX --> GLB["glb（保留装配层级）"]
```

## 算法

1. 每个三角面所在平面 \(ax+by+cz+d=0\) 记为 \(p=[a,b,c,d]\)，误差矩阵 \(K=pp^\top\)，按面积加权累加到三个顶点上，得到每个顶点的 \(Q\)。
2. 开放边界上的边额外加一个垂直于三角形的平面，权重放大，防止轮廓被吃进去。
3. 顶点 \(u\) 折叠到邻居 \(v\) 的代价是 \(v^\top (Q_u+Q_v)\, v\)，除以累计权重，得到点到原表面的平均平方距离。
4. 每个顶点只在小顶堆里占一个位置，记录它代价最小的那次折叠；堆按位置索引，可以原地调整，没有过期条目。折叠 \(u \to v\) 后只需重算 \(v\) 和它的一环邻居：邻居原来的最佳目标不是 \(u\)、\(v\) 时，其他边的代价不变，只要和新的 \(n \to v\) 比较即可。
5. 折叠前检查，任何一条不满足就放弃这次折叠，换该顶点的次优目标：
   - link condition：两端点的公共邻居数等于共边三角形数，否则会产生非流形；
   - 周围三角形法线不翻转、不退化；
   - 边界点只能沿边界移动，不能被拉进内部，两个边界点之间必须是边界边；
   - UV / 法线接缝两侧的原始顶点都能找到对应的落点。
6. 面数到目标，或者下一次折叠的误差超过 `targetError`，就停止。

顶点只收到已有的端点上，不新算最优位置（meshoptimizer 默认也是这样）。这样输出的索引仍然指向原顶点数组，法线、UV、颜色等属性不用重算。输入里坐标相同的顶点会先焊接成一个拓扑顶点，所以带 UV 接缝的模型也能正常减。

每个顶点的三角形用「角点链表」串起来（角点 = 三角形 × 3 + 第几个角），折叠时把 \(u\) 的链表整段挪给 \(v\)，主循环里没有任何内存分配。

### 渐进网格

`buildProgressive` 把网格一直折叠到无法再折，记录：

- 每个三角形在第几步被删除。三角形按删除步数倒序重排后，第 \(L\) 级存活的三角形恰好是索引数组的前缀，渲染时只需 `setDrawRange(0, aliveTriangles[L] * 3)`；
- 每一步改写了哪些角点 `(slot, old, new)`，按步分组。

从第 \(a\) 级到第 \(b\) 级只需正向应用或反向撤销这之间的改写，并返回改动过的索引区间，GPU 只上传这一段。

## 对比 meshoptimizer

`npm run bench`，Node 22，同一目标三角形数。两边的误差都用本库 `measureDistance` 测量（双向 Hausdorff，单位为包围盒最长边比例），不用各自报告的误差，避免口径不一致。

| 网格 | 三角形 | 比例 | 结果三角形 qem / meshopt | 耗时 ms qem / meshopt | Hausdorff 最大 qem / meshopt | 平均距离 qem / meshopt |
| --- | --- | --- | --- | --- | --- | --- |
| 球 UV sphere | 523264 | 渐进网格构建 | | 1449 | | |
| 球 UV sphere | 523264 | 0.25 | 130816 / 130816 | 715 / 384 | 5.73e-5 / 8.53e-4 | 1.30e-5 / 5.98e-5 |
| 球 UV sphere | 523264 | 0.05 | 26162 / 26162 | 911 / 475 | 2.81e-4 / 9.34e-4 | 8.65e-5 / 1.74e-4 |
| 球 UV sphere | 523264 | 0.01 | 5232 / 5232 | 1168 / 429 | 1.40e-3 / 2.36e-3 | 4.51e-4 / 7.26e-4 |
| 环面结 torus knot | 524288 | 渐进网格构建 | | 1235 | | |
| 环面结 torus knot | 524288 | 0.25 | 131072 / 131072 | 1065 / 320 | 8.75e-5 / 4.38e-4 | 1.56e-5 / 4.12e-5 |
| 环面结 torus knot | 524288 | 0.05 | 26214 / 26214 | 1314 / 429 | 5.89e-4 / 8.90e-4 | 8.84e-5 / 1.23e-4 |
| 环面结 torus knot | 524288 | 0.01 | 5242 / 5242 | 1212 / 480 | 2.40e-3 / 3.99e-3 | 4.54e-4 / 4.67e-4 |
| 开放地形 terrain | 259200 | 渐进网格构建 | | 640 | | |
| 开放地形 terrain | 259200 | 0.25 | 64799 / 64800 | 449 / 145 | 5.41e-4 / 7.75e-4 | 5.13e-5 / 6.55e-5 |
| 开放地形 terrain | 259200 | 0.05 | 12960 / 12959 | 725 / 551 | 1.38e-3 / 1.47e-3 | 1.89e-4 / 1.91e-4 |
| 开放地形 terrain | 259200 | 0.01 | 2592 / 2592 | 621 / 184 | 5.31e-3 / 5.07e-3 | 7.16e-4 / 6.86e-4 |

结论：

- 质量：闭合曲面上最大误差普遍低 1.5～15 倍；开放地形基本持平。
- 速度：慢 2～3 倍。meshoptimizer 用了更激进的批量折叠和 SIMD 友好的数据布局，本库优先保证每一步都是当前全局最优的那次折叠。
- 渐进网格的构建时间约等于一次减到底；之后任意级别切换只需增量改写，适合滑杆实时预览。

性能优化记录：最初版本（哈希表邻接 + 带过期条目的堆）在 52 万面球上减到 10% 需要 3.9 s，改成角点链表、每顶点单堆项和邻居 O(1) 更新后约 0.9 s。

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/qem.h`、`src/qem.cpp` | 减面与渐进网格，纯 C++17，不依赖 WASM |
| `src/metrics.cpp` | Hausdorff 距离 |
| `src/mesh_util.h` | 向量、包围盒、按坐标焊接 |
| `src/wasm_api.cpp` | 导出给 JS 的 C 接口 |
| `js/index.mjs`、`js/index.d.ts` | JS 封装与类型 |
| `dist/qem.wasm`、`dist/qem-wasm.mjs` | 编译产物；后者是 base64 内联版，`js/index.mjs` 加载的是它 |
| `scripts/build.mjs` | 构建脚本 |
| `test/` | 行为测试与类型测试 |
| `bench/` | 对比 meshoptimizer 的基准 |

## 构建

需要 Node 18 及以上。

```bash
npm install
npm run build
npm test
npm run bench
```

编译器用的是 npm 上的 [`@yowasp/clang`](https://www.npmjs.com/package/@yowasp/clang)：一份编成 WASM 的 clang，自带 wasi-libc 和 libc++，不需要装 Emscripten 或 Visual Studio。第一次构建会下载约 100 MB 的工具链。构建结果是确定的，同一份源码逐字节相同。

CI（`.github/workflows/ci.yml`）在 Node 18 / 22 上构建、校验提交的 `dist` 与源码一致、跑行为测试和类型测试，并把基准结果写进 Job Summary。推送 `v*` tag 时自动发布到 npm，需要在仓库 Secrets 里配置 `NPM_TOKEN`，tag 必须与 `package.json` 的版本一致。

## 使用

```bash
npm install @xiaoxingyu77/qem-wasm
```

```js
import { loadQem } from "@xiaoxingyu77/qem-wasm";

const qem = await loadQem();
const { indices, error } = qem.simplify(positions, indices, {
  ratio: 0.25,        // 保留 25% 的三角形
  targetError: 0.01,  // 误差上限：包围盒最长边的 1%
  lockBorder: false,  // true 时开放边界上的点一个都不动
});
```

- `positions`：`Float32Array`，xyz 交错。
- `indices`：`Uint32Array`，三角形索引。
- 返回的 `indices` 指向原顶点数组。`error` 是实际误差，单位与 `targetError` 相同。

### 渐进网格 + Three.js 滑杆

```js
const mesh = qem.buildProgressive(positions, indices);  // 建议放在 Worker 里
const index = new THREE.BufferAttribute(mesh.indices, 1);
geometry.setIndex(index);

slider.oninput = () => {
  const { drawCount, dirtyStart, dirtyEnd } = mesh.setLevel(mesh.levelForRatio(slider.value));
  if (dirtyStart < dirtyEnd) {
    index.clearUpdateRanges();
    index.addUpdateRange(dirtyStart, dirtyEnd - dirtyStart);
    index.needsUpdate = true;
  }
  geometry.setDrawRange(0, drawCount);
};
```

- `levelForRatio(r)`：三角形数不超过 `r` × 原始数的最小级别。
- `levelForError(e)`：误差不超过 `e` 的最大级别。
- `mesh.data` 里全是类型化数组，可以作为 Transferable 从 Worker 传回主线程，再 `new ProgressiveMesh(data)`。

### 误差度量

```js
const { max, mean } = qem.measureDistance(positions, originalIndices, simplifiedIndices);
```

单向 A→B，双向取两次的较大值。

### 注意

- 所有接口都是同步的，约 50 万面要 0.5～1.3 秒，页面里请放进 Web Worker。
- wasm 以 base64 内联在 JS 里，Vite、webpack 不用配置 `.wasm` 加载，Electron 的 `file://` 页面也能用。
- 减面后原顶点数组里有不再被引用的顶点，导出时用 `compactVertices(indices, vertexCount)` 拿到 `remap` 压缩每个属性。
- 机械臂这类按节点驱动的模型，要对每个零件网格单独减面，保留节点层级和名字。
